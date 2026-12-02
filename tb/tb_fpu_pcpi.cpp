// tb_fpu_pcpi.cpp - rtl/fpu.v (PCPI floating point) against fw/fp.c and the C conversions, random operands
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include "Vfpu.h"
#include "verilated.h"
#include "fp.h"
static Vfpu *m;
static uint64_t ticks;
static void clk() { m->clk = 0; m->eval(); m->clk = 1; m->eval(); ticks++; }
static uint32_t rs = 12345;
static uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }
static uint32_t rfl()
{
    uint32_t r = rnd();
    switch (r & 7) {
    case 0: return r & 0x807FFFFF;                                    // zero / subnormal
    case 1: return (r & 0x807FFFFF) | ((120 + (rnd() & 15)) << 23);   // near 1
    case 2: return (r & 0x807FFFFF) | ((127 + (rnd() & 31)) << 23);   // integers
    default: return rnd() & 0xFF7FFFFF ? rnd() : 0x3F800000;          // anything
    }
}
static uint32_t run(uint32_t insn, uint32_t a, uint32_t b, int *cyc)
{
    m->pcpi_insn = insn; m->pcpi_rs1 = a; m->pcpi_rs2 = b; m->pcpi_valid = 1;
    int n = 0;
    for (;;) { m->eval(); if (m->pcpi_ready) break; clk(); if (++n > 100) { printf("timeout insn %08x\n", insn); exit(1); } }
    uint32_t r = m->pcpi_rd;
    clk();
    m->pcpi_valid = 0; clk();
    *cyc = n;
    return r;
}
static uint32_t enc(int f7, int f3, int rs2) { return (uint32_t)f7 << 25 | (uint32_t)rs2 << 20 | 11u << 15 | (uint32_t)f3 << 12 | 10u << 7 | 0x53; }
static int isnan_(uint32_t x) { return ((x >> 23) & 255) == 255 && (x & 0x7FFFFF); }
int main(int argc, char **argv)
{
    int N = argc > 1 ? atoi(argv[1]) : 200000;
    m = new Vfpu;
    m->resetn = 0; clk(); clk(); m->resetn = 1;
    const char *name[] = {"add", "sub", "mul", "div", "sqrt", "f2i", "f2u", "i2f", "u2f", "eq", "lt", "le", "sgnj", "sgnjn", "sgnjx", "min", "max"};
    int bad[17] = {0}, maxc[17] = {0};
    for (int i = 0; i < N; i++) {
        int op = i % 17, c;
        uint32_t a = rfl(), b = rfl(), got = 0, exp = 0;
        if (op >= 7 && op <= 8) a = rnd() >> (rnd() & 31);
        if (op == 7 && (rnd() & 1)) a = -a;
        switch (op) {
        case 0: got = run(enc(0, 0, 11), a, b, &c); exp = fp_add(a, b); break;
        case 1: got = run(enc(4, 0, 11), a, b, &c); exp = fp_sub(a, b); break;
        case 2: got = run(enc(8, 0, 11), a, b, &c); exp = fp_mul(a, b); break;
        case 3: got = run(enc(12, 0, 11), a, b, &c); exp = fp_div(a, b); break;
        case 4: a &= 0x7FFFFFFF; if (rnd() & 7) {} else a |= 0x80000000; got = run(enc(0x2C, 0, 0), a, 0, &c); exp = fp_sqrt(a); break;
        case 5: got = run(enc(0x60, 1, 0), a, 0, &c); exp = (uint32_t)fp_to_int(a); break;
        case 6: got = run(enc(0x60, 1, 1), a, 0, &c); exp = (a >> 31) ? 0 : (((a >> 23) & 255) > 158 ? 0xFFFFFFFF :
                    ((a >> 23) & 255) == 158 ? ((a & 0x7FFFFF) | 0x800000) << 8 : (uint32_t)fp_to_int(a)); break;
        case 7: got = run(enc(0x68, 0, 0), a, 0, &c); exp = fp_from_int((int32_t)a); break;
        case 8: { got = run(enc(0x68, 0, 1), a, 0, &c); float f = (float)a; memcpy(&exp, &f, 4); break; }
        case 9: got = run(enc(0x50, 2, 11), a, b, &c); exp = fp_cmp(a, b) == 0; break;
        case 10: got = run(enc(0x50, 1, 11), a, b, &c); exp = fp_cmp(a, b) == -1; break;
        case 11: got = run(enc(0x50, 0, 11), a, b, &c); { int k = fp_cmp(a, b); exp = k == -1 || k == 0; } break;
        case 12: got = run(enc(0x10, 0, 11), a, b, &c); exp = (a & 0x7FFFFFFF) | (b & 0x80000000); break;
        case 13: got = run(enc(0x10, 1, 11), a, b, &c); exp = (a & 0x7FFFFFFF) | (~b & 0x80000000); break;
        case 14: got = run(enc(0x10, 2, 11), a, b, &c); exp = a ^ (b & 0x80000000); break;
        case 15: got = run(enc(0x14, 0, 11), a, b, &c); exp = fp_cmp(a, b) == -1 ? a : b; break;
        case 16: got = run(enc(0x14, 1, 11), a, b, &c); exp = fp_cmp(a, b) == -1 ? b : a; break;
        }
        if (op <= 4 && isnan_(exp) && isnan_(got)) got = exp;
        if (op >= 15 && (isnan_(a) || isnan_(b))) got = exp;
        if (c > maxc[op]) maxc[op] = c;
        if (got != exp) { if (bad[op] < 5) printf("%s %08x %08x: got %08x expected %08x\n", name[op], a, b, got, exp); bad[op]++; }
    }
    int tot = 0;
    for (int k = 0; k < 17; k++) { printf("%-6s mismatches %d, max %d clocks\n", name[k], bad[k], maxc[k] + 2); tot += bad[k]; }
    printf("%d operations, %d mismatches\n", N, tot);
    return tot != 0;
}
