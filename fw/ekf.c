/*
 * ekf.c - EKF-SLAM with the pillar landmarks. The state is in VRAM (it does not fit the CPU RAM): the
 * covariance Sigma (n x n, leading dimension 27) at 0, the mean mu at 729. W = Sigma H^T uses only the five
 * non-zero columns of H; the O(n^2) part is the rank-2 update Sigma -= K W^T, done by the CPU with its
 * floating-point unit (the vector unit of the design document became that FPU).
 * SPDX-License-Identifier: MIT
 */
#include "run.h"
#include "eng.h"

#define LD 27
#define MU 729
#define QR (0.03f * 0.03f)
#define QB (0.0174533f * 0.0174533f)

int lm_n;
static int n;

static float S(int i, int j) { return vf(LD * i + j); }
static void Sw(int i, int j, float v) { vfw(LD * i + j, v); }

void ekf_reset(void)
{
    for (int i = 0; i < 768; i++) VRAM[i] = 0;
    for (int k = 0; k < 3; k++) Sw(k, k, 1e-6f);
    vfw(MU, R.est.x); vfw(MU + 1, R.est.y); vfw(MU + 2, R.est.t);
    n = 3; lm_n = 0;
}

void lm_get(int i, float *x, float *y, float *P3)
{
    if (R.c.back == B_FAST) { extern void fast_lm(int, float *, float *, float *); fast_lm(i, x, y, P3); return; }
    int l = 3 + 2 * i;
    *x = vf(MU + l); *y = vf(MU + l + 1);
    P3[0] = S(l, l); P3[1] = S(l, l + 1); P3[2] = S(l + 1, l + 1);
}

static void pose_to_P(void)
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) R.P[3 * i + j] = S(i, j);
    R.est.x = vf(MU); R.est.y = vf(MU + 1); R.est.t = vf(MU + 2);
}

static void predict_ekf(void)
{
    float P[9];
    pose_t x = {vf(MU), vf(MU + 1), vf(MU + 2)};
    for (int i = 0; i < 9; i++) P[i] = S(i / 3, i % 3);
    predict(&x, P);
    for (int i = 0; i < 9; i++) Sw(i / 3, i % 3, P[i]);
    vfw(MU, x.x); vfw(MU + 1, x.y); vfw(MU + 2, x.t);
    if (n > 3) {                                  /* Sigma_rm = G Sigma_rm: rows 0, 1 += G02, G12 row 2 */
        for (int c = 3; c < n; c++) {
            float r2 = S(2, c), a = S(0, c) + PG[2] * r2, b = S(1, c) + PG[5] * r2;
            Sw(0, c, a); Sw(c, 0, a); Sw(1, c, b); Sw(c, 1, b);
        }
    }
}

/* measurement model of landmark l (index into the state) from the pose in VRAM */
typedef struct { float zr, zb, dx, dy, q, sq; } meas_t;
static void model(int l, meas_t *m)
{
    m->dx = vf(MU + l) - vf(MU);
    m->dy = vf(MU + l + 1) - vf(MU + 1);
    m->q = m->dx * m->dx + m->dy * m->dy;
    if (m->q < 1e-6f) m->q = 1e-6f;
    m->sq = fsqrt(m->q);
    m->zr = m->sq;
    m->zb = fwrap(fatan2(m->dy, m->dx) - vf(MU + 2));
}

/* H rows of landmark l: 5 non-zero columns (0, 1, 2, l, l + 1) */
static void hrows(const meas_t *m, float *h)
{
    h[0] = -m->dx / m->sq; h[1] = -m->dy / m->sq; h[2] = 0.0f; h[3] = m->dx / m->sq; h[4] = m->dy / m->sq;
    h[5] = m->dy / m->q;  h[6] = -m->dx / m->q;  h[7] = -1.0f; h[8] = -m->dy / m->q; h[9] = m->dx / m->q;
}

/* innovation covariance S = H Sigma H^T + Q (5 x 5 block of Sigma) */
static void innov(int l, const float *h, float *Sm)
{
    int ix[5] = {0, 1, 2, l, l + 1};
    float T[10];
    for (int r = 0; r < 2; r++)
        for (int k = 0; k < 5; k++) {
            float a = 0.0f;
            for (int j = 0; j < 5; j++) a += h[5 * r + j] * S(ix[j], ix[k]);
            T[5 * r + k] = a;
        }
    for (int r = 0; r < 2; r++)
        for (int c = 0; c < 2; c++) {
            float a = 0.0f;
            for (int k = 0; k < 5; k++) a += T[5 * r + k] * h[5 * c + k];
            Sm[2 * r + c] = a;
        }
    Sm[0] += QR; Sm[3] += QB;
}

static void update(int l, const meas_t *m, const float *h, const float *Sm, float nr, float nb)
{
    int ix[5] = {0, 1, 2, l, l + 1};
    float *W0 = (float *)SCR, *W1 = W0 + LD, *K0 = W0 + 2 * LD, *K1 = W0 + 3 * LD;
    for (int i = 0; i < n; i++) {                                    /* W_c = Sigma H_c^T (5 columns) */
        float a = 0.0f, b = 0.0f;
        for (int k = 0; k < 5; k++) { float v = S(i, ix[k]); a += v * h[k]; b += v * h[5 + k]; }
        W0[i] = a; W1[i] = b;
    }
    float d = Sm[0] * Sm[3] - Sm[1] * Sm[2], r = 1.0f / d;
    float i00 = Sm[3] * r, i01 = -Sm[1] * r, i11 = Sm[0] * r;
    for (int i = 0; i < n; i++) {                                    /* K = W S^-1, mu += K nu */
        K0[i] = W0[i] * i00 + W1[i] * i01;
        K1[i] = W0[i] * i01 + W1[i] * i11;
        vfw(MU + i, vf(MU + i) + K0[i] * nr + K1[i] * nb);
    }
    vfw(MU + 2, fwrap(vf(MU + 2)));
    for (int i = 0; i < n; i++)                                      /* Sigma -= K W^T, symmetric */
        for (int j = i; j < n; j++) {
            float v = S(i, j) - K0[i] * W0[j] - K1[i] * W1[j];
            Sw(i, j, v); Sw(j, i, v);
        }
    (void)m;
}

static void augment(float r, float b)
{
    int l = n;
    float a = vf(MU + 2) + b, c = fcos(a), s = fsin(a);
    vfw(MU + l, vf(MU) + r * c);
    vfw(MU + l + 1, vf(MU + 1) + r * s);
    float g0[3] = {1.0f, 0.0f, -r * s}, g1[3] = {0.0f, 1.0f, r * c};
    /* rows and columns l, l + 1 over the old columns: Sigma_l = Gr Sigma_r */
    for (int k = 0; k < n; k++) {
        float a = S(0, k) + g0[2] * S(2, k), b = S(1, k) + g1[2] * S(2, k);
        Sw(l, k, a); Sw(k, l, a); Sw(l + 1, k, b); Sw(k, l + 1, b);
    }
    /* Sigma_ll = Gr Sigma_rr Gr^T + Gz Q Gz^T */
    float P[9], A[6];
    for (int i = 0; i < 9; i++) P[i] = S(i / 3, i % 3);
    for (int i = 0; i < 3; i++) { A[i] = g0[0] * P[i] + g0[1] * P[3 + i] + g0[2] * P[6 + i]; A[3 + i] = g1[0] * P[i] + g1[1] * P[3 + i] + g1[2] * P[6 + i]; }
    float z00 = c * c * QR + r * r * s * s * QB, z01 = c * s * QR - r * r * s * c * QB, z11 = s * s * QR + r * r * c * c * QB;
    float s00 = A[0] * g0[0] + A[1] * g0[1] + A[2] * g0[2] + z00;
    float s01 = A[0] * g1[0] + A[1] * g1[1] + A[2] * g1[2] + z01;
    float s11 = A[3] * g1[0] + A[4] * g1[1] + A[5] * g1[2] + z11;
    Sw(l, l, s00); Sw(l, l + 1, s01); Sw(l + 1, l, s01); Sw(l + 1, l + 1, s11);
    n += 2; lm_n++;
}

void ekf_step(void)
{
    predict_ekf();
    for (int d = 0; d < R.ndet; d++) {
        det_t *e = &R.det[d];
        float a = vf(MU + 2) + e->b;
        float wx = vf(MU) + e->r * fcos(a), wy = vf(MU + 1) + e->r * fsin(a);
        float best = 1e9f, bSm[4] = {0}, bh[10] = {0};
        meas_t bm = {0};
        int bl = -1;
        for (int j = 0; j < lm_n; j++) {
            int l = 3 + 2 * j;
            float ex = vf(MU + l) - wx, ey = vf(MU + l + 1) - wy;
            if (ex * ex + ey * ey > 1.0f) continue;                 /* farther than 1 m: not this one */
            meas_t m; float h[10], Sm[4];
            model(l, &m); hrows(&m, h); innov(l, h, Sm);
            float nr = e->r - m.zr, nb = fwrap(e->b - m.zb);
            float dt = Sm[0] * Sm[3] - Sm[1] * Sm[2];
            float d2 = (Sm[3] * nr * nr - 2.0f * Sm[1] * nr * nb + Sm[0] * nb * nb) / dt;
            if (d2 < best) { best = d2; bl = l; bm = m; for (int k = 0; k < 4; k++) bSm[k] = Sm[k]; for (int k = 0; k < 10; k++) bh[k] = h[k]; }
        }
        if (bl >= 0 && best < 5.99f) update(bl, &bm, bh, bSm, e->r - bm.zr, fwrap(e->b - bm.zb));
        else if ((bl < 0 || best > 13.8f) && lm_n < MAXLM) augment(e->r, e->b);
    }
    pose_to_P();
    integrate_est();
}
