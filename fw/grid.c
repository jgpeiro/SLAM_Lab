/*
 * grid.c - grid SLAM: odometry prediction, LFIELD, coarse correlative match (9 x 13 x 13, scores kept for
 * the covariance of Olson), fine match (5 x 5 x 5), fusion with the prediction, integration. The front end
 * is shared with graph SLAM.   SPDX-License-Identifier: MIT
 */
#include "run.h"
#include "eng.h"

#define CN 9                    /* coarse window: rotations, offsets */
#define CW 13
#define CDT 0.0261799f          /* 1.5 deg */
#define CSTEP 128               /* 0.5 cell, Q.8 */
#define FN 5
#define FDT 0.0130900f
#define FSTEP 64

int match_score, match_pts, match_ok, match_best_c;
float match_cov[9];
pose_t match_pred, match_pose;
float grid_inc[9];              /* fused covariance increment of the last step (for the graph edges) */

void grid_reset(void) { match_ok = 0; }

/* coarse window as nine one-rotation jobs; the scores go to SCR (uint16) for the moments */
static void coarse(const pose_t *x, int *bk, int *bi, int *bj)
{
    uint16_t *sc = (uint16_t *)SCR;
    int best = -1;
    for (int k = 0; k < CN; k++) {
        eng_match(x->x, x->y, x->t + (float)(k - CN / 2) * CDT, 1, 0.0f, CW, CW, CSTEP, 1, 768);
        for (int n = 0; n < CW * CW; n += 2) {
            uint32_t w = VRAM[768 + n / 2];
            sc[k * CW * CW + n] = (uint16_t)w;
            if (n + 1 < CW * CW) sc[k * CW * CW + n + 1] = (uint16_t)(w >> 16);
        }
        int s = (int)(SL_RD(SL_BEST_S) & 0xFFFF);
        if (s > best) { best = s; *bk = k; uint32_t b = SL_RD(SL_BEST); *bi = (int)((b >> 8) & 31); *bj = (int)((b >> 16) & 31); }
        match_pts = (int)(SL_RD(SL_BEST_S) >> 16);
    }
    match_best_c = best;
    /* moments of max(0, s - floor) with floor = 3/4 of the best (integer sums, offsets in steps) */
    int fl = best - best / 16;
    int32_t S0 = 0, Si = 0, Sj = 0, Sk = 0, Sii = 0, Sjj = 0, Skk = 0, Sij = 0, Sik = 0, Sjk = 0;
    for (int k = 0; k < CN; k++)
        for (int j = 0; j < CW; j++)
            for (int i = 0; i < CW; i++) {
                int w = sc[(k * CW + j) * CW + i] - fl;
                if (w <= 0) continue;
                int a = i - CW / 2, b = j - CW / 2, c = k - CN / 2;
                S0 += w; Si += w * a; Sj += w * b; Sk += w * c;
                Sii += w * a * a; Sjj += w * b * b; Skk += w * c * c; Sij += w * a * b; Sik += w * a * c; Sjk += w * b * c;
            }
    float r = 1.0f / (float)(S0 > 0 ? S0 : 1), mi = (float)Si * r, mj = (float)Sj * r, mk = (float)Sk * r;
    const float st = 1.0f / 32.0f;                    /* 0.5 cell in m */
    float cii = (float)Sii * r - mi * mi, cjj = (float)Sjj * r - mj * mj, ckk = (float)Skk * r - mk * mk;
    float cij = (float)Sij * r - mi * mj, cik = (float)Sik * r - mi * mk, cjk = (float)Sjk * r - mj * mk;
    /* plus the resolution of the fine search */
    match_cov[0] = cii * st * st + 1e-5f; match_cov[4] = cjj * st * st + 1e-5f; match_cov[8] = ckk * CDT * CDT + 1e-5f;
    match_cov[1] = match_cov[3] = cij * st * st;
    match_cov[2] = match_cov[6] = cik * st * CDT;
    match_cov[5] = match_cov[7] = cjk * st * CDT;
}

/* LFIELD, coarse and fine match around pred; the pose is the centroid of the fine plateau (the engine
   returns the first maximum, which would bias towards negative offsets); 1 if the match is usable */
int scan_match(const pose_t *pred, pose_t *m)
{
    eng_run(OP_LFIELD);
    int k, i, j;
    coarse(pred, &k, &i, &j);
    pose_t c = {pred->x + (float)((i - CW / 2) * CSTEP) * (1.0f / 4096.0f), pred->y + (float)((j - CW / 2) * CSTEP) * (1.0f / 4096.0f),
                fwrap(pred->t + (float)(k - CN / 2) * CDT)};
    eng_match(c.x, c.y, c.t, FN, FDT, FN, FN, FSTEP, 1, 768);
    match_score = (int)(SL_RD(SL_BEST_S) & 0xFFFF);
    int fl = match_score - match_score / 16, S0 = 0, Si = 0, Sj = 0, Sk = 0;
    for (int n = 0; n < FN * FN * FN; n++) {
        int w = (int)((VRAM[768 + n / 2] >> (16 * (n & 1))) & 0xFFFF) - fl;
        if (w <= 0) continue;
        S0 += w; Si += w * (n % FN - FN / 2); Sj += w * ((n / FN) % FN - FN / 2); Sk += w * (n / (FN * FN) - FN / 2);
    }
    float r = 1.0f / (float)(S0 > 0 ? S0 : 1);
    m->x = c.x + (float)Si * r * (float)FSTEP * (1.0f / 4096.0f);
    m->y = c.y + (float)Sj * r * (float)FSTEP * (1.0f / 4096.0f);
    m->t = fwrap(c.t + (float)Sk * r * FDT);
    match_pose = *m;
    return match_pts >= 12 && match_score * 10 >= match_pts * 255 * 3;
}

/* prediction, match and fusion; leaves the estimate in R.est, R.P (no integration) */
void grid_front(void)
{
    float Pold[9];
    for (int i = 0; i < 9; i++) Pold[i] = R.P[i];
    pose_t xb = R.est;
    predict(&xb, R.P);
    for (int i = 0; i < 9; i++) grid_inc[i] = PQ[i];
    match_pred = xb;
    match_ok = 0;
    R.est = xb;
    if (R.step == 0) return;
    pose_t m;
    if (!scan_match(&xb, &m)) return;                       /* poor match: odometry only */
    match_ok = 1;
    /* fusion: K = Q (Q + Sm)^-1, x = x_bar + K (m - x_bar), increment (I - K) Q */
    float A[9], Ai[9], K[9], d[3] = {m.x - xb.x, m.y - xb.y, fwrap(m.t - xb.t)};
    for (int n = 0; n < 9; n++) A[n] = PQ[n] + match_cov[n];
    if (!m3_inv(A, Ai)) return;
    m3_mul(PQ, Ai, K);
    R.est.x = xb.x + K[0] * d[0] + K[1] * d[1] + K[2] * d[2];
    R.est.y = xb.y + K[3] * d[0] + K[4] * d[1] + K[5] * d[2];
    R.est.t = fwrap(xb.t + K[6] * d[0] + K[7] * d[1] + K[8] * d[2]);
    float KQ[9];
    m3_mul(K, PQ, KQ);
    for (int n = 0; n < 9; n++) grid_inc[n] = PQ[n] - KQ[n];
    m3_sym(grid_inc);
    /* propagated covariance: G P G^T + increment */
    float T1[9];
    m3_mul(PG, Pold, T1);
    m3_mulT(T1, PG, R.P);
    m3_add(R.P, grid_inc);
    m3_sym(R.P);
}

/* re-anchoring: back on a place mapped at least 200 steps ago with a good match, the uncertainty falls back
   to what it was then (scaled, D-opt is linear in the scale) */
void reanchor(void)
{
    if (!match_ok || match_score * 2 < match_pts * 255) return;
    int ex = clampf_i(R.est.x * 32.0f, 0, 255), ey = clampf_i(R.est.y * 32.0f, 0, 255);
    int lim = R.ntr - 20, bq = 255;
    for (int t = 0; t < lim; t++) {
        int dx = R.tre[t][0] - ex, dy = R.tre[t][1] - ey;
        if (dx * dx + dy * dy <= 100 && R.trd[t] < bq) bq = R.trd[t];   /* within 0.31 m */
    }
    if (bq == 255) return;
    float f = dopt_f(bq) / (R.dopt > 1e-9f ? R.dopt : 1e-9f);
    if (f < 1.0f) for (int n = 0; n < 9; n++) R.P[n] *= f;
}

void grid_step(void)
{
    grid_front();
    dopt_update();
    reanchor();
    integrate_est();
}
