/*
 * fp.c - IEEE-754 single precision in integer arithmetic: round to nearest even, flush to zero
 * (subnormal inputs read as zero, subnormal results become zero). This file is the reference of the
 * vector unit of the SLAM engine (fp_mul, fp_add) and, on the PicoRV32, the soft-float library the
 * compiler calls (__addsf3, __mulsf3, ...). The PC build uses the native float with FTZ / DAZ set,
 * which gives the same results (tb_vfu and tools check it).  SPDX-License-Identifier: MIT
 */
#include <stdint.h>
#include "fp.h"

#define SGN(x) ((x) & 0x80000000u)
#define EXP(x) (((x) >> 23) & 255)
#define MAN(x) ((x) & 0x7FFFFFu)

uint32_t fp_mul(uint32_t a, uint32_t b)
{
    uint32_t s = SGN(a ^ b);
    int ea = EXP(a), eb = EXP(b);
    if (ea == 0 || eb == 0) return s;
    if (ea == 255 || eb == 255) return s | 0x7F800000u;
    uint64_t p = (uint64_t)(MAN(a) | 0x800000u) * (MAN(b) | 0x800000u);   /* [2^46, 2^48) */
    int e = ea + eb - 127;
    uint32_t m, rem, half;
    if (p >> 47) { m = (uint32_t)(p >> 24); rem = (uint32_t)p & 0xFFFFFFu; half = 0x800000u; e++; }
    else { m = (uint32_t)(p >> 23); rem = (uint32_t)p & 0x7FFFFFu; half = 0x400000u; }
    if (rem > half || (rem == half && (m & 1))) {
        m++;
        if (m >> 24) { m >>= 1; e++; }
    }
    if (e >= 255) return s | 0x7F800000u;
    if (e <= 0) return s;
    return s | ((uint32_t)e << 23) | (m & 0x7FFFFFu);
}

uint32_t fp_add(uint32_t a, uint32_t b)
{
    int ea = EXP(a), eb = EXP(b);
    if (ea == 0) a = SGN(a);                       /* DAZ */
    if (eb == 0) b = SGN(b);
    if (ea == 0 && eb == 0) return SGN(a) & SGN(b);
    if (ea == 0) return b;
    if (eb == 0) return a;
    if (ea == 255) return a;
    if (eb == 255) return b;
    if ((a & 0x7FFFFFFFu) < (b & 0x7FFFFFFFu)) { uint32_t t = a; a = b; b = t; int u = ea; ea = eb; eb = u; }
    uint32_t ma = (MAN(a) | 0x800000u) << 3, mb = (MAN(b) | 0x800000u) << 3;   /* 27 bits */
    int d = ea - eb, e = ea;
    if (d > 26) mb = 1;
    else if (d) mb = (mb >> d) | ((mb & ((1u << d) - 1)) != 0);
    uint32_t m;
    if (!SGN(a ^ b)) {
        m = ma + mb;
        if (m >> 27) { m = (m >> 1) | (m & 1); e++; }
    } else {
        m = ma - mb;
        if (m == 0) return 0;
        while (!(m >> 26)) { m <<= 1; e--; }
    }
    uint32_t low = m & 7, mant = m >> 3;
    if (low > 4 || (low == 4 && (mant & 1))) {
        mant++;
        if (mant >> 24) { mant >>= 1; e++; }
    }
    if (e >= 255) return SGN(a) | 0x7F800000u;
    if (e <= 0) return SGN(a);
    return SGN(a) | ((uint32_t)e << 23) | (mant & 0x7FFFFFu);
}

uint32_t fp_sub(uint32_t a, uint32_t b) { return fp_add(a, b ^ 0x80000000u); }

uint32_t fp_div(uint32_t a, uint32_t b)
{
    uint32_t s = SGN(a ^ b);
    int ea = EXP(a), eb = EXP(b);
    if (eb == 0) return ea == 0 ? 0x7FC00000u : (s | 0x7F800000u);
    if (ea == 0) return s;
    if (ea == 255) return s | 0x7F800000u;
    if (eb == 255) return s;
    uint32_t ma = MAN(a) | 0x800000u, mb = MAN(b) | 0x800000u;
    int e = ea - eb + 127;
    if (ma < mb) { ma <<= 1; e--; }
    /* q = ma / mb in [1, 2): 24 bits + guard + round, long division */
    uint32_t q = 0, r = ma;
    for (int i = 0; i < 26; i++) {
        q <<= 1;
        if (r >= mb) { r -= mb; q |= 1; }
        r <<= 1;
    }
    /* q has 26 bits: 1 + 23 fraction + 2 extra */
    uint32_t mant = q >> 2, low = q & 3;
    int st = r != 0;
    if ((low & 2) && ((low & 1) || st || (mant & 1))) {
        mant++;
        if (mant >> 24) { mant >>= 1; e++; }
    }
    if (e >= 255) return s | 0x7F800000u;
    if (e <= 0) return s;
    return s | ((uint32_t)e << 23) | (mant & 0x7FFFFFu);
}

uint32_t fp_sqrt(uint32_t a)
{
    int e = EXP(a);
    if (e == 0) return SGN(a);
    if (SGN(a)) return 0x7FC00000u;
    if (e == 255) return a;
    uint32_t m = MAN(a) | 0x800000u;            /* value = m * 2^(e - 150) */
    int ex = e - 127;
    uint64_t x = (uint64_t)m << 25;              /* value = x * 2^(ex - 48) */
    if (ex & 1) { x <<= 1; ex--; }
    /* integer square root of x (49..50 bits): 25 bits */
    uint64_t r = 0, rem = 0;
    for (int i = 48; i >= 0; i -= 2) {
        rem = (rem << 2) | ((x >> i) & 3);
        uint64_t t = (r << 2) | 1;
        r <<= 1;
        if (rem >= t) { rem -= t; r |= 1; }
    }
    /* r has 25 bits: 24 mantissa + 1 guard; rem != 0 is sticky */
    uint32_t mant = (uint32_t)(r >> 1);
    if ((r & 1) && (rem != 0 || (mant & 1))) mant++;
    if (mant >> 24) { mant >>= 1; ex += 2; }
    int eo = ex / 2 + 127;
    return ((uint32_t)eo << 23) | (mant & 0x7FFFFFu);
}

uint32_t fp_from_int(int32_t v)
{
    if (v == 0) return 0;
    uint32_t s = v < 0 ? 0x80000000u : 0, u = v < 0 ? (uint32_t)(-(int64_t)v) : (uint32_t)v;
    int e = 31;
    while (!(u >> 31)) { u <<= 1; e--; }
    uint32_t mant = u >> 8, low = u & 0xFF;
    if (low > 0x80 || (low == 0x80 && (mant & 1))) {
        mant++;
        if (mant >> 24) { mant >>= 1; e++; }
    }
    return s | ((uint32_t)(e + 127) << 23) | (mant & 0x7FFFFFu);
}

int32_t fp_to_int(uint32_t a)
{
    int e = EXP(a) - 127;
    if (EXP(a) == 0 || e < 0) return 0;
    if (e > 30) return SGN(a) ? (int32_t)0x80000000 : 0x7FFFFFFF;
    uint32_t m = MAN(a) | 0x800000u;
    uint32_t v = e >= 23 ? m << (e - 23) : m >> (23 - e);
    return SGN(a) ? -(int32_t)v : (int32_t)v;
}

/* -1 a < b, 0 equal, 1 a > b, 2 unordered (NaN) */
int fp_cmp(uint32_t a, uint32_t b)
{
    if ((EXP(a) == 255 && MAN(a)) || (EXP(b) == 255 && MAN(b))) return 2;
    if (EXP(a) == 0) a = 0;
    if (EXP(b) == 0) b = 0;
    if (a == b) return 0;
    int32_t ka = SGN(a) ? -(int32_t)(a & 0x7FFFFFFFu) : (int32_t)a;
    int32_t kb = SGN(b) ? -(int32_t)(b & 0x7FFFFFFFu) : (int32_t)b;
    return ka < kb ? -1 : 1;
}

#ifndef HOST
/* ---------------- compiler-rt soft-float interface (RV32 ilp32: floats in integer registers) ---------------- */
typedef union { float f; uint32_t u; } fu_t;
static inline uint32_t U(float f) { fu_t x; x.f = f; return x.u; }
static inline float F(uint32_t u) { fu_t x; x.u = u; return x.f; }
float __addsf3(float a, float b) { return F(fp_add(U(a), U(b))); }
float __subsf3(float a, float b) { return F(fp_sub(U(a), U(b))); }
float __mulsf3(float a, float b) { return F(fp_mul(U(a), U(b))); }
float __divsf3(float a, float b) { return F(fp_div(U(a), U(b))); }
float __floatsisf(int a) { return F(fp_from_int(a)); }
float __floatunsisf(unsigned a) { return a >> 31 ? F(fp_mul(fp_from_int((int)(a >> 1)), 0x40000000u)) : F(fp_from_int((int)a)); }
int __fixsfsi(float a) { return fp_to_int(U(a)); }
unsigned __fixunssfsi(float a) { return SGN(U(a)) ? 0 : (unsigned)fp_to_int(U(a)); }
int __eqsf2(float a, float b) { return fp_cmp(U(a), U(b)) != 0; }
int __nesf2(float a, float b) { return fp_cmp(U(a), U(b)) != 0; }
int __ltsf2(float a, float b) { int c = fp_cmp(U(a), U(b)); return c == 2 ? 1 : c; }
int __lesf2(float a, float b) { int c = fp_cmp(U(a), U(b)); return c == 2 ? 1 : c; }
int __gtsf2(float a, float b) { int c = fp_cmp(U(a), U(b)); return c == 2 ? -1 : c; }
int __gesf2(float a, float b) { int c = fp_cmp(U(a), U(b)); return c == 2 ? -1 : c; }
int __unordsf2(float a, float b) { return fp_cmp(U(a), U(b)) == 2; }
#endif
