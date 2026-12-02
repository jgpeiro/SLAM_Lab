/*
 * eng.c - driver of the SLAM engine (rtl/slam.v; on the PC the C model host/slam_model.c behind the same
 * registers).   SPDX-License-Identifier: MIT
 */
#include "eng.h"
#include "fmath.h"
#include "run.h"

uint32_t eng_clk;
uint32_t job_n[9], job_clk[9];         /* jobs and their clocks, per opcode (Accel page) */
static int last_op;

typedef union { float f; uint32_t u; } fu_t;
float vf(int i) { fu_t a; a.u = VRAM[i]; return a.f; }
void vfw(int i, float v) { fu_t a; a.f = v; VRAM[i] = a.u; }

void eng_init(void)
{
    SL_WR(SL_RANGE, (64 << 4) | (64 << 16));                    /* r_max 64 cells (4 m), sigma 0.25 cell */
    SL_WR(SL_LODDS, (-2 & 31) | (3 << 8) | ((-14 & 31) << 16) | (14 << 24));
    /* w[d] = 255 exp(-d^2 / 8) for d in half cells (sigma_D = 2), w[7] = 0 */
    SL_WR(SL_WTAB0, 255 | (225 << 8) | (155 << 16) | (83 << 24));
    SL_WR(SL_WTAB1, 35 | (11 << 8) | (3 << 16) | (0 << 24));
}

uint32_t eng_cs(float t)
{
    int c = iround(fcos(t) * 16384.0f), s = iround(fsin(t) * 16384.0f);
    return ((uint32_t)c & 0xFFFF) | ((uint32_t)s << 16);
}

void eng_pose(float x, float y, float t)
{
    SL_WR(SL_POSE_X, (uint32_t)iround(x * (CELLS_F * 65536.0f)));
    SL_WR(SL_POSE_Y, (uint32_t)iround(y * (CELLS_F * 65536.0f)));
    SL_WR(SL_POSE_CS, eng_cs(t));
}

void eng_beams(int b, int first, int step) { SL_WR(SL_BEAMS, (uint32_t)b | ((uint32_t)first << 8) | ((uint32_t)step << 20)); }

void eng_start(int op) { last_op = op; SL_WR(SL_CMD, (uint32_t)op); }

void eng_wait(void)
{
    while (SL_RD(SL_STATUS) & ST_BUSY) { }
    if (last_op < 9) { job_n[last_op]++; job_clk[last_op] += SL_RD(SL_CYCLES); }
}

uint32_t eng_busy_total(void) { return SL_RD(SL_BUSYACC); }

void eng_match(float x, float y, float t, int nth, float dt, int nx, int ny, int step_q8, int store, int vptr)
{
    eng_pose(x, y, t);
    eng_beams(128, 0, 8);
    for (int k = 0; k < nth; k++) SL_WR(SL_SLICE + 4 * k, eng_cs(t + (float)(k - (nth >> 1)) * dt));
    SL_WR(SL_WIN, (uint32_t)nth | ((uint32_t)nx << 8) | ((uint32_t)ny << 16) | ((uint32_t)store << 24) | (1u << 25));
    SL_WR(SL_STEP, (uint32_t)step_q8);
    SL_WR(SL_VPTR, (uint32_t)vptr);
    eng_run(OP_MATCH);
}

void eng_best(float x, float y, float t, int nth, float dt, int nx, int ny, int step_q8, float *bx, float *by, float *bt, int *score, int *npts)
{
    uint32_t b = SL_RD(SL_BEST), s = SL_RD(SL_BEST_S);
    int k = (int)(b & 31), i = (int)((b >> 8) & 31), j = (int)((b >> 16) & 31);
    float st = (float)step_q8 * (1.0f / (256.0f * CELLS_F));
    *bx = x + (float)(i - (nx >> 1)) * st;
    *by = y + (float)(j - (ny >> 1)) * st;
    *bt = fwrap(t + (float)(k - (nth >> 1)) * dt);
    *score = (int)(s & 0xFFFF);
    *npts = (int)(s >> 16);
}

