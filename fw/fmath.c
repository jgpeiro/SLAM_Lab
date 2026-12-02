/*
 * fmath.c - float functions built only from +, -, *, / and the square root, all correctly rounded on the
 * PicoRV32 (rtl/fpu.v) and on the PC (SSE with flush to zero), so both compute the same bits.
 * SPDX-License-Identifier: MIT
 */
#include "fmath.h"

typedef union { float f; uint32_t u; } fu_t;

float fsqrt(float x) { return __builtin_sqrtf(x); }      /* fsqrt.s on the FPU, sqrtss on the PC: both exact */
float fabsf_(float x) { fu_t a; a.f = x; a.u &= 0x7FFFFFFFu; return a.f; }

int iround(float x) { return x >= 0.0f ? (int)(x + 0.5f) : -(int)(0.5f - x); }

float fwrap(float a)
{
    if (!(a < 1e4f && a > -1e4f)) return 0.0f;      /* not finite or far off: no endless loop */
    while (a > PI_F) a -= 2.0f * PI_F;
    while (a <= -PI_F) a += 2.0f * PI_F;
    return a;
}

/* sin on [-pi/2, pi/2]: odd polynomial (max error ~2e-7) */
static float sin_k(float x)
{
    float x2 = x * x;
    return x * (1.0f + x2 * (-0.166666667f + x2 * (0.00833333333f + x2 * (-0.000198412698f + x2 * 2.75573e-6f))));
}

float fsin(float x)
{
    x = fwrap(x);
    if (x > 0.5f * PI_F) x = PI_F - x;
    else if (x < -0.5f * PI_F) x = -PI_F - x;
    return sin_k(x);
}

float fcos(float x) { return fsin(x + 0.5f * PI_F); }

/* atan on [0, 1]: polynomial in t = x (max error ~1e-5 rad) */
static float atan_k(float t)
{
    float t2 = t * t;
    return t * (0.99997726f + t2 * (-0.33262347f + t2 * (0.19354346f + t2 * (-0.11643287f + t2 * (0.05265332f + t2 * -0.01172120f)))));
}

float fatan2(float y, float x)
{
    float ax = fabsf_(x), ay = fabsf_(y);
    if (ax == 0.0f && ay == 0.0f) return 0.0f;
    float a = ay <= ax ? atan_k(ay / ax) : 0.5f * PI_F - atan_k(ax / ay);
    if (x < 0.0f) a = PI_F - a;
    return y < 0.0f ? -a : a;
}

/* e^x: x = k ln2 + r, |r| <= ln2/2, polynomial for e^r, k from the exponent bits */
float fexp(float x)
{
    if (x < -80.0f) return 0.0f;
    if (x > 80.0f) x = 80.0f;
    float kf = x * 1.44269504f;
    int k = iround(kf);
    float r = x - (float)k * 0.693147181f;
    float p = 1.0f + r * (1.0f + r * (0.5f + r * (0.166666667f + r * (0.0416666667f + r * (0.00833333333f + r * 0.00138888889f)))));
    fu_t a; a.f = p;
    int e = (int)((a.u >> 23) & 255) + k;
    if (e <= 0) return 0.0f;
    a.u = (a.u & 0x807FFFFFu) | ((uint32_t)e << 23);
    return a.f;
}

/* ln x for x > 0: x = m 2^e, m in [sqrt(1/2), sqrt(2)), series in s = (m - 1) / (m + 1) */
float flog(float x)
{
    if (x <= 0.0f) return -80.0f;
    fu_t a; a.f = x;
    int e = (int)((a.u >> 23) & 255) - 127;
    a.u = (a.u & 0x007FFFFFu) | 0x3F800000u;
    if (a.f > 1.41421356f) { a.f *= 0.5f; e++; }
    float s = (a.f - 1.0f) / (a.f + 1.0f), s2 = s * s;
    float l = 2.0f * s * (1.0f + s2 * (0.333333333f + s2 * (0.2f + s2 * (0.142857143f + s2 * 0.111111111f))));
    return l + (float)e * 0.693147181f;
}

uint32_t rnd_u(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return *s = x;
}

float rnd_f(uint32_t *s) { return (float)(rnd_u(s) >> 8) * (1.0f / 16777216.0f); }

float rnd_n(uint32_t *s)
{
    int32_t acc = 0;
    for (int i = 0; i < 12; i++) acc += (int32_t)(rnd_u(s) >> 16);
    return (float)(acc - 6 * 65536) * (1.0f / 65536.0f);
}
