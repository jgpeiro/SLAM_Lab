/*
 * fast.c - FastSLAM 2.0: 16 particles, each a path sample with its own landmark EKFs (2 x 2). The landmark
 * filters live in VRAM (4 words: packed position, Sigma xx, xy, yy); the CPU does all the work, which is the
 * point of the comparison: this back-end gets little from the engine.   SPDX-License-Identifier: MIT
 */
#include "run.h"
#include "eng.h"

#define QR (0.03f * 0.03f)
#define QB (0.0174533f * 0.0174533f)

static pose_t px[NPART];
static float lw[NPART];
static uint8_t nl[NPART];
static int best;
int fast_neff_x10;                       /* N_eff x 10 of the last step */

static int lmw(int k, int j) { return 4 * (k * MAXLM + j); }
static void lm_rd(int k, int j, float *m)
{
    uint32_t w = VRAM[lmw(k, j)];
    m[0] = (float)(w & 0xFFFF) * (1.0f / 8000.0f);
    m[1] = (float)(w >> 16) * (1.0f / 8000.0f);
    m[2] = vf(lmw(k, j) + 1); m[3] = vf(lmw(k, j) + 2); m[4] = vf(lmw(k, j) + 3);
}
static void lm_wr(int k, int j, const float *m)
{
    uint32_t x = (uint32_t)clampf_i(m[0] * 8000.0f + 0.5f, 0, 65535), y = (uint32_t)clampf_i(m[1] * 8000.0f + 0.5f, 0, 65535);
    VRAM[lmw(k, j)] = x | (y << 16);
    vfw(lmw(k, j) + 1, m[2]); vfw(lmw(k, j) + 2, m[3]); vfw(lmw(k, j) + 3, m[4]);
}

void fast_reset(void)
{
    for (int k = 0; k < NPART; k++) { px[k] = R.est; lw[k] = 0.0f; nl[k] = 0; }
    best = 0;
    lm_n = 0;
}

int fast_part(int k, pose_t *p, float *w) { *p = px[k]; *w = lw[k]; return k == best; }

void fast_lm(int i, float *x, float *y, float *P3)
{
    float m[5];
    lm_rd(best, i, m);
    *x = m[0]; *y = m[1]; P3[0] = m[2]; P3[1] = m[3]; P3[2] = m[4];
}

/* measurement of landmark m from pose p: z, Jacobians Gx (2 x 3) and Gm (2 x 2) */
static void meas(const pose_t *p, const float *m, float *z, float *gx, float *gm)
{
    float dx = m[0] - p->x, dy = m[1] - p->y, q = dx * dx + dy * dy;
    if (q < 1e-6f) q = 1e-6f;
    float s = fsqrt(q);
    z[0] = s; z[1] = fwrap(fatan2(dy, dx) - p->t);
    gm[0] = dx / s; gm[1] = dy / s; gm[2] = -dy / q; gm[3] = dx / q;
    gx[0] = -gm[0]; gx[1] = -gm[1]; gx[2] = 0.0f; gx[3] = -gm[2]; gx[4] = -gm[3]; gx[5] = -1.0f;
}

/* Z = Gm Sigma_j Gm^T + Q (2 x 2, stored as a, b, c = [a b; b c]) */
static void zcov(const float *gm, const float *m, float *Z)
{
    float a0 = gm[0] * m[2] + gm[1] * m[3], a1 = gm[0] * m[3] + gm[1] * m[4];
    float b0 = gm[2] * m[2] + gm[3] * m[3], b1 = gm[2] * m[3] + gm[3] * m[4];
    Z[0] = a0 * gm[0] + a1 * gm[1] + QR;
    Z[1] = a0 * gm[2] + a1 * gm[3];
    Z[2] = b0 * gm[2] + b1 * gm[3] + QB;
}

/* L = Gx P Gx^T + Z */
static void lcov(const float *gx, const float *P, const float *Z, float *L)
{
    float t[6];
    for (int r = 0; r < 2; r++)
        for (int c = 0; c < 3; c++) t[3 * r + c] = gx[3 * r] * P[c] + gx[3 * r + 1] * P[3 + c] + gx[3 * r + 2] * P[6 + c];
    L[0] = t[0] * gx[0] + t[1] * gx[1] + t[2] * gx[2] + Z[0];
    L[1] = t[0] * gx[3] + t[1] * gx[4] + t[2] * gx[5] + Z[1];
    L[2] = t[3] * gx[3] + t[4] * gx[4] + t[5] * gx[5] + Z[2];
}

static float maha(const float *L, float n0, float n1, float *ldet)
{
    float d = L[0] * L[2] - L[1] * L[1];
    if (d < 1e-20f) d = 1e-20f;
    *ldet = flog(d);
    return (L[2] * n0 * n0 - 2.0f * L[1] * n0 * n1 + L[0] * n1 * n1) / d;
}

static void particle(int k)
{
    float Pt[9] = {0};
    pose_t xb = px[k];
    predict(&xb, Pt);                                  /* x_bar and the motion noise P_t */
    float Sx[9], mu[3] = {xb.x, xb.y, xb.t};
    for (int i = 0; i < 9; i++) Sx[i] = Pt[i];
    int8_t as[16];
    for (int d = 0; d < R.ndet; d++) {
        det_t *e = &R.det[d];
        float a = xb.t + e->b, wx = xb.x + e->r * fcos(a), wy = xb.y + e->r * fsin(a);
        float bd = 1e9f, bdet = 0.0f;
        int bj = -1;
        for (int j = 0; j < nl[k]; j++) {
            float m[5], z[2], gx[6], gm[4], Z[3], L[3], ld;
            lm_rd(k, j, m);
            if ((m[0] - wx) * (m[0] - wx) + (m[1] - wy) * (m[1] - wy) > 1.0f) continue;
            meas(&xb, m, z, gx, gm); zcov(gm, m, Z); lcov(gx, Pt, Z, L);
            float d2 = maha(L, e->r - z[0], fwrap(e->b - z[1]), &ld);
            if (d2 < bd) { bd = d2; bj = j; bdet = ld; }
        }
        as[d] = -2;                                    /* ignored */
        if (bj >= 0 && bd < 5.99f) {
            as[d] = (int8_t)bj;
            lw[k] += -0.5f * bd - 0.5f * bdet;
            /* proposal: Sx = (Gx^T Z^-1 Gx + Sx^-1)^-1, mu += Sx Gx^T Z^-1 (z - z(mu)) */
            float m[5], z[2], gx[6], gm[4], Z[3], Si[9], A[9];
            pose_t pm = {mu[0], mu[1], mu[2]};
            lm_rd(k, bj, m);
            meas(&pm, m, z, gx, gm); zcov(gm, m, Z);
            float dz = Z[0] * Z[2] - Z[1] * Z[1];
            float zi0 = Z[2] / dz, zi1 = -Z[1] / dz, zi2 = Z[0] / dz;
            float gz[6];                               /* Gx^T Z^-1 (3 x 2) */
            for (int c = 0; c < 3; c++) { gz[2 * c] = gx[c] * zi0 + gx[3 + c] * zi1; gz[2 * c + 1] = gx[c] * zi1 + gx[3 + c] * zi2; }
            if (!m3_inv(Sx, Si)) continue;
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++) A[3 * r + c] = Si[3 * r + c] + gz[2 * r] * gx[c] + gz[2 * r + 1] * gx[3 + c];
            if (!m3_inv(A, Sx)) { for (int i = 0; i < 9; i++) Sx[i] = Pt[i]; continue; }
            float n0 = e->r - z[0], n1 = fwrap(e->b - z[1]);
            float g0 = gz[0] * n0 + gz[1] * n1, g1 = gz[2] * n0 + gz[3] * n1, g2 = gz[4] * n0 + gz[5] * n1;
            for (int r = 0; r < 3; r++) mu[r] += Sx[3 * r] * g0 + Sx[3 * r + 1] * g1 + Sx[3 * r + 2] * g2;
            mu[2] = fwrap(mu[2]);
        } else if (bj < 0 || bd > 13.8f) {
            as[d] = -1;                                /* new landmark */
            lw[k] += -6.9f - 0.5f * flog(QR * QB * e->r * e->r + 1e-20f);
        }
    }
    float zs[3];
    m3_sym(Sx);
    m3_chol_sample(Sx, zs, &R.rng_alg);
    pose_t x = {mu[0] + zs[0], mu[1] + zs[1], fwrap(mu[2] + zs[2])};
    px[k] = x;
    /* landmark updates with the sampled pose */
    for (int d = 0; d < R.ndet; d++) {
        det_t *e = &R.det[d];
        float m[5];
        if (as[d] >= 0) {
            float z[2], gx[6], gm[4], Z[3];
            lm_rd(k, as[d], m);
            meas(&x, m, z, gx, gm); zcov(gm, m, Z);
            float dz = Z[0] * Z[2] - Z[1] * Z[1];
            float zi0 = Z[2] / dz, zi1 = -Z[1] / dz, zi2 = Z[0] / dz;
            /* K = Sigma Gm^T Z^-1 (2 x 2) */
            float s0 = m[2] * gm[0] + m[3] * gm[1], s1 = m[2] * gm[2] + m[3] * gm[3];
            float s2 = m[3] * gm[0] + m[4] * gm[1], s3 = m[3] * gm[2] + m[4] * gm[3];
            float k00 = s0 * zi0 + s1 * zi1, k01 = s0 * zi1 + s1 * zi2, k10 = s2 * zi0 + s3 * zi1, k11 = s2 * zi1 + s3 * zi2;
            float n0 = e->r - z[0], n1 = fwrap(e->b - z[1]);
            m[0] += k00 * n0 + k01 * n1;
            m[1] += k10 * n0 + k11 * n1;
            /* Sigma = (I - K Gm) Sigma */
            float a00 = 1.0f - (k00 * gm[0] + k01 * gm[2]), a01 = -(k00 * gm[1] + k01 * gm[3]);
            float a10 = -(k10 * gm[0] + k11 * gm[2]), a11 = 1.0f - (k10 * gm[1] + k11 * gm[3]);
            float sxx = a00 * m[2] + a01 * m[3], sxy = a00 * m[3] + a01 * m[4], syy = a10 * m[3] + a11 * m[4];
            m[2] = sxx; m[3] = sxy; m[4] = syy;
            lm_wr(k, as[d], m);
        } else if (as[d] == -1 && nl[k] < MAXLM) {
            float a = x.t + e->b, c = fcos(a), s = fsin(a), r = e->r;
            m[0] = x.x + r * c; m[1] = x.y + r * s;
            m[2] = c * c * QR + r * r * s * s * QB;
            m[3] = c * s * QR - r * r * s * c * QB;
            m[4] = s * s * QR + r * r * c * c * QB;
            lm_wr(k, nl[k]++, m);
        }
    }
}

static void copy_part(int d, int s)
{
    if (d == s) return;
    px[d] = px[s]; nl[d] = nl[s];
    for (int i = 0; i < 4 * MAXLM; i++) VRAM[lmw(d, 0) + i] = VRAM[lmw(s, 0) + i];
}

void fast_step(void)
{
    for (int k = 0; k < NPART; k++) particle(k);
    /* weights */
    float mx = lw[0];
    for (int k = 1; k < NPART; k++) if (lw[k] > mx) mx = lw[k];
    float w[NPART], sw = 0.0f, sw2 = 0.0f;
    best = 0;
    for (int k = 0; k < NPART; k++) {
        lw[k] -= mx;
        w[k] = fexp(lw[k]);
        sw += w[k]; sw2 += w[k] * w[k];
        if (lw[k] > lw[best]) best = k;
    }
    float neff = sw * sw / sw2;
    fast_neff_x10 = iround(neff * 10.0f);
    /* estimate: best particle; covariance: weighted spread of the particles */
    pose_t b = px[best];
    for (int i = 0; i < 9; i++) R.P[i] = 0.0f;
    for (int k = 0; k < NPART; k++) {
        float e[3] = {px[k].x - b.x, px[k].y - b.y, fwrap(px[k].t - b.t)}, a = w[k] / sw;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) R.P[3 * i + j] += a * e[i] * e[j];
    }
    R.P[0] += 1e-6f; R.P[4] += 1e-6f; R.P[8] += 1e-6f;
    R.est = b;
    lm_n = nl[best];
    if (neff < 0.5f * (float)NPART) {                  /* low-variance resampling; sorted, copied in place */
        uint8_t idx[NPART];
        float r = rnd_f(&R.rng_alg) * (sw / (float)NPART), c = w[0], st = sw / (float)NPART;
        int i = 0;
        for (int k = 0; k < NPART; k++) {
            float u = r + (float)k * st;
            while (u > c && i < NPART - 1) c += w[++i];
            idx[k] = (uint8_t)i;
        }
        for (int k = 0; k < NPART; k++) if (idx[k] > k) copy_part(k, idx[k]);
        for (int k = NPART - 1; k >= 0; k--) if (idx[k] < k) copy_part(k, idx[k]);
        int nb = 0;
        for (int k = 0; k < NPART; k++) { lw[k] = 0.0f; if (idx[k] == best) nb = k; }
        best = nb;
    }
    integrate_est();
}
