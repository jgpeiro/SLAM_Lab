/*
 * pg_accel.c - page "Accel": the SLAM engine. Its units with the jobs they ran and the clocks they took,
 * and the comparison with software: LFIELD and STATS run on the CPU through the grid window, the results
 * are compared with the engine's and the times give the speed-up.   SPDX-License-Identifier: MIT
 */
#include "ui.h"
#include "hw.h"
#include "eng.h"

static const char *const JOB_N[9] = {"", "CLEAR", "SIMSCAN", "INTEGRATE", "LFIELD", "MATCH", "", "STATS", "GAIN"};
static uint32_t hw_t[2], sw_t[2];
static int cmp_ok[2] = {-1, -1};

static uint32_t dsum(void)
{
    uint32_t s = 0;
    for (int i = 0; i < NCELL; i++) s = s * 31u + ((GRID[i] >> 5) & 7u);
    return s;
}

/* LFIELD in software: two chamfer passes in place, through the grid window */
static void sw_lfield(void)
{
    for (int pass = 0; pass < 2; pass++)
        for (int n = 0; n < NCELL; n++) {
            int i = pass ? NCELL - 1 - n : n, x = i & 127, y = i >> 7, s = pass ? 1 : -1;
            uint32_t c = GRID[i];
            int v = pass ? (int)((c >> 5) & 7) : (CELL_L(c) >= 2 ? 0 : 7);
            int xa = x + s, ya = y + s;
            if (xa >= 0 && xa < GW) v = clampi(v, 0, (int)CELL_D(GRID[i + s]) + 2);
            if (ya >= 0 && ya < GH) {
                int j = i + s * GW;
                v = clampi(v, 0, (int)CELL_D(GRID[j]) + 2);
                if (xa >= 0 && xa < GW) v = clampi(v, 0, (int)CELL_D(GRID[j + s]) + 3);
                if (x - s >= 0 && x - s < GW) v = clampi(v, 0, (int)CELL_D(GRID[j - s]) + 3);
            }
            GRID[i] = (c & 0x11Fu) | ((uint32_t)v << 5);
        }
}

static void compare(void)
{
    while (IO(IO_SLBUSY) & 1) { }
    uint32_t t0 = IO(IO_CYCLES);
    eng_run(OP_LFIELD);
    hw_t[0] = IO(IO_CYCLES) - t0;
    uint32_t h = dsum();
    t0 = IO(IO_CYCLES);
    sw_lfield();
    sw_t[0] = IO(IO_CYCLES) - t0;
    cmp_ok[0] = dsum() == h;
    t0 = IO(IO_CYCLES);
    SL_WR(SL_VPTR, 768);
    eng_run(OP_STATS);
    hw_t[1] = IO(IO_CYCLES) - t0;
    uint32_t nf = 0, no = 0, hs = 0;
    t0 = IO(IO_CYCLES);
    for (int i = 0; i < NCELL; i++) {
        int L = CELL_L(GRID[i]);
        nf += L <= -2; no += L >= 2; hs += H_LUT[L + 16];
    }
    sw_t[1] = IO(IO_CYCLES) - t0;
    cmp_ok[1] = nf == SL_RD(SL_NFREE) && no == SL_RD(SL_NOCC) && hs == SL_RD(SL_HSUM);
}

void pg_accel(void)
{
    char b[48], *p;
    card(4, 26, 258, 242);
    title(10, 28, "SLAM engine: jobs since reset");
    uint32_t tot = 0;
    for (int o = 1; o < 9; o++) tot += job_clk[o];
    int y = 48;
    for (int o = 1; o < 9; o++) {
        if (!JOB_N[o][0]) continue;
        g_text(10, y, 0, C_TEXT, 16, JOB_N[o], ALIGN_L);
        p = fmt_k(b, job_n[o]); g_text(130, y, 0, C_DIM, 16, b, ALIGN_R);
        p = fmt_k(b, job_n[o] ? job_clk[o] / job_n[o] : 0); str_cat(p, " clk");
        g_text(200, y, 0, C_CYAN, 16, b, ALIGN_R);
        hbar(206, y + 4, 50, 7, (int)(job_clk[o] / (tot / 1024u + 1u)), C_CYAN);
        y += 18;
    }
    g_text(10, y + 4, 0, C_FAINT, 16, "jobs, clocks per job, share of time", ALIGN_L);
    y += 26;
    title(10, y, "units: ray caster, field builder, matcher,");
    title(10, y + 15, "statistics; CPU: PicoRV32 + FPU, 45 MHz");
    p = str_cat(b, "engine busy "); p = fmt_k(p, eng_busy_total()); str_cat(p, " clk");
    g_text(10, y + 36, 0, C_DIM, 16, b, ALIGN_L);

    int x = 268;
    card(x, 26, 208, 190);
    title(x + 6, 28, "engine against CPU");
    for (int k = 0; k < 2; k++) {
        int yy = 50 + k * 80;
        g_text(x + 8, yy, 0, C_TEXT, 16, k ? "STATS" : "LFIELD", ALIGN_L);
        if (cmp_ok[k] < 0) { g_text(x + 8, yy + 16, 0, C_FAINT, 16, "press compare", ALIGN_L); continue; }
        g_text(x + 200, yy, 0, cmp_ok[k] ? C_GREEN : C_RED, 16, cmp_ok[k] ? "identical" : "DIFFERENT", ALIGN_R);
        p = str_cat(b, "engine "); p = fmt_f(p, (float)hw_t[k] / 45000.0f, 2); str_cat(p, " ms");
        g_text(x + 8, yy + 16, 0, C_CYAN, 16, b, ALIGN_L);
        p = str_cat(b, "CPU "); p = fmt_f(p, (float)sw_t[k] / 45000.0f, 1); str_cat(p, " ms");
        g_text(x + 8, yy + 31, 0, C_ORANGE, 16, b, ALIGN_L);
        p = str_cat(b, "speed-up x "); fmt_f(p, (float)sw_t[k] / (float)(hw_t[k] ? hw_t[k] : 1), 0);
        g_text(x + 8, yy + 46, 0, C_TEXT, 16, b, ALIGN_L);
    }
    ctl(1, x, 220, 208, 24, 0, "compare", C_GREEN);
    ctl(2, x, 248, 208, 20, 0, "? help", C_GREEN);
}

void act_accel(int k, int dir)
{
    if (k == 1) compare();
    if (k == 2) help_open(H_ENGINE);
    (void)dir;
}
