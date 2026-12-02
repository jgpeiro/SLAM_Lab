/*
 * graph.c - graph SLAM: the grid-SLAM front end, keyframes every 0.5 m or 15 deg (scans of 64 beams in
 * VRAM, 16 words each), loop closures by a wide MATCH (13 x 17 x 17) verified by score and the absence of
 * a second peak, Gauss-Newton with block-Jacobi preconditioned conjugate gradients, and the map rebuild
 * (CLEAR + INTEGRATE of every keyframe scan).   SPDX-License-Identifier: MIT
 */
#include "run.h"
#include "eng.h"
#ifdef DBGGRAPH
#include <stdio.h>
#endif

extern int match_ok, match_score, match_pts;
extern float grid_inc[9];
void grid_front(void);

static pose_t kp[MAXKF];
static int16_t kt[MAXKF][3];            /* truth at the keyframe (mm, mrad), for the false-closure metric */
static uint8_t kd[MAXKF];               /* D-opt at the keyframe (dopt_q) */
static uint16_t kl[MAXKF];              /* path length at the keyframe, 1/16 m */
static int nkf;
typedef struct { uint8_t a, b, loop; float z[3], om[6]; } edge_t;   /* om: xx, xy, xt, yy, yt, tt */
static edge_t E[MAXEDGE];
int graph_ne;
static float accP[9];                   /* covariance increments since the last keyframe */
static int last_try;
int graph_rebuilds;

int graph_nkf(void) { return nkf; }
void graph_kf(int i, pose_t *p) { *p = kp[i]; }
int graph_edge(int e, int *a, int *b) { *a = E[e].a; *b = E[e].b; return E[e].loop; }

void graph_reset(void)
{
    nkf = 0; graph_ne = 0; last_try = -100; graph_rebuilds = 0;
    for (int i = 0; i < 9; i++) accP[i] = 0.0f;
}

/* relative pose of b in the frame of a */
static void rel(const pose_t *a, const pose_t *b, float *z)
{
    float c = fcos(a->t), s = fsin(a->t), dx = b->x - a->x, dy = b->y - a->y;
    z[0] = c * dx + s * dy; z[1] = -s * dx + c * dy; z[2] = fwrap(b->t - a->t);
}

static void store_scan(int i)
{
    for (int w = 0; w < 16; w++) {
        uint32_t v = 0;
        for (int q = 0; q < 4; q++) {
            uint32_t s = scan_rd(2 * (4 * w + q)), r = (s & 0x7FFF) >> 6;
            if (!((s >> 16) & 1)) r = 255;
            else if (r > 254) r = 254;
            v |= r << (8 * q);
        }
        VRAM[16 * i + w] = v;
    }
}

static void add_edge(int a, int b, const float *z, const float *cov, int loop)
{
    if (graph_ne >= MAXEDGE) return;
    edge_t *e = &E[graph_ne++];
    float I[9];
    if (!m3_inv(cov, I)) return;
    e->a = (uint8_t)a; e->b = (uint8_t)b; e->loop = (uint8_t)loop;
    for (int k = 0; k < 3; k++) e->z[k] = z[k];
    e->om[0] = I[0]; e->om[1] = I[1]; e->om[2] = I[2]; e->om[3] = I[4]; e->om[4] = I[5]; e->om[5] = I[8];
}

/* ---------------------------------------------------------------- optimisation */
/* scratch: r, p, q (H p, then M^-1 r), x: 4 x 3 MAXKF floats; inverse diagonal blocks 6 MAXKF floats.
   Edge cache in VRAM 768..1023: cos, sin of (theta_a + theta_z), m (2) per edge */
#define NV (3 * MAXKF)
static float *const vr = (float *)SCR, *const vp = (float *)SCR + NV, *const vq = (float *)SCR + 2 * NV, *const vx = (float *)SCR + 3 * NV;
static float *const dinv = (float *)SCR + 4 * NV;

static void om_mul(const float *o, const float *u, float *v)
{
    v[0] = o[0] * u[0] + o[1] * u[1] + o[2] * u[2];
    v[1] = o[1] * u[0] + o[3] * u[1] + o[4] * u[2];
    v[2] = o[2] * u[0] + o[4] * u[1] + o[5] * u[2];
}

/* out = H in, matrix free: per edge u = A in_a + B in_b, v = Om u, out_a += A^T v, out_b += B^T v */
static void hmul(const float *in, float *out)
{
    for (int i = 0; i < 3 * nkf; i++) out[i] = 0.0f;
    for (int n = 0; n < graph_ne; n++) {
        edge_t *e = &E[n];
        float c = vf(768 + 4 * n), s = vf(769 + 4 * n), m0 = vf(770 + 4 * n), m1 = vf(771 + 4 * n);
        const float *pa = in + 3 * e->a, *pb = in + 3 * e->b;
        float dx = pb[0] - pa[0], dy = pb[1] - pa[1], u[3], v[3];
        u[0] = c * dx + s * dy + m0 * pa[2];
        u[1] = -s * dx + c * dy + m1 * pa[2];
        u[2] = pb[2] - pa[2];
        om_mul(e->om, u, v);
        float tx = c * v[0] - s * v[1], ty = s * v[0] + c * v[1];
        float *oa = out + 3 * e->a, *ob = out + 3 * e->b;
        oa[0] -= tx; oa[1] -= ty; oa[2] += m0 * v[0] + m1 * v[1] - v[2];
        ob[0] += tx; ob[1] += ty; ob[2] += v[2];
    }
    out[0] = out[1] = out[2] = 0.0f;                  /* pose 0 fixed */
}

static void precond(const float *in, float *out)
{
    for (int i = 0; i < nkf; i++) {
        const float *d = dinv + 6 * i, *u = in + 3 * i;
        om_mul(d, u, out + 3 * i);
    }
    out[0] = out[1] = out[2] = 0.0f;
}

static float dot(const float *a, const float *b)
{
    float s = 0.0f;
    for (int i = 0; i < 3 * nkf; i++) s += a[i] * b[i];
    return s;
}

static float optimise(void)
{
    float moved = 0.0f;
    for (int it = 0; it < 3; it++) {
        int N = 3 * nkf;
        float (*D)[6] = (float (*)[6])dinv;
        float *b = vr;                               /* b, then r = -b */
        for (int i = 0; i < N; i++) b[i] = 0.0f;
        for (int i = 0; i < nkf; i++) for (int k = 0; k < 6; k++) D[i][k] = 0.0f;
        for (int n = 0; n < graph_ne; n++) {
            edge_t *e = &E[n];
            pose_t *a = &kp[e->a], *bb = &kp[e->b];
            float ca = fcos(a->t), sa = fsin(a->t), cz = fcos(e->z[2]), sz = fsin(e->z[2]);
            float c = ca * cz - sa * sz, s = sa * cz + ca * sz;      /* R_a R_z */
            float dx = bb->x - a->x, dy = bb->y - a->y;
            /* error */
            float lx = ca * dx + sa * dy - e->z[0], ly = -sa * dx + ca * dy - e->z[1];
            float er[3] = {cz * lx + sz * ly, -sz * lx + cz * ly, fwrap(bb->t - a->t - e->z[2])};
            /* d/dtheta_a of R_z^T R_a^T (t_b - t_a) */
            float m0 = -s * dx + c * dy, m1 = -c * dx - s * dy;
            vfw(768 + 4 * n, c); vfw(769 + 4 * n, s); vfw(770 + 4 * n, m0); vfw(771 + 4 * n, m1);
            float v[3];
            om_mul(e->om, er, v);
            float tx = c * v[0] - s * v[1], ty = s * v[0] + c * v[1];
            float *ba = b + 3 * e->a, *bp = b + 3 * e->b;
            ba[0] -= tx; ba[1] -= ty; ba[2] += m0 * v[0] + m1 * v[1] - v[2];
            bp[0] += tx; bp[1] += ty; bp[2] += v[2];
            /* diagonal blocks: B^T Om B for b; A^T Om A for a (A = [-M m; 0 0 -1], B = [M 0; 0 0 1]) */
            const float *o = e->om;
            float Mt[4] = {c, -s, s, c};             /* rows of M^T (B's 2 x 2 block is M = R_z^T R_a^T) */
            float Oxy[4] = {o[0], o[1], o[1], o[3]}, T[4], Q[4];
            for (int r = 0; r < 2; r++)
                for (int q = 0; q < 2; q++) T[2 * r + q] = Mt[2 * r] * Oxy[q] + Mt[2 * r + 1] * Oxy[2 + q];
            for (int r = 0; r < 2; r++)
                for (int q = 0; q < 2; q++) Q[2 * r + q] = T[2 * r] * Mt[2 * q] + T[2 * r + 1] * Mt[2 * q + 1];
            float ot0 = Mt[0] * o[2] + Mt[1] * o[4], ot1 = Mt[2] * o[2] + Mt[3] * o[4];      /* M^T Om_xt */
            float *db = D[e->b];
            db[0] += Q[0]; db[1] += Q[1]; db[3] += Q[3]; db[2] += ot0; db[4] += ot1; db[5] += o[5];
            /* A: rows [-M | m], [0 0 -1]; A^T Om A */
            float mm[3];                             /* Om [m; -1] contribution */
            float w0 = o[0] * m0 + o[1] * m1 - o[2], w1 = o[1] * m0 + o[3] * m1 - o[4], w2 = o[2] * m0 + o[4] * m1 - o[5];
            mm[0] = -(Mt[0] * w0 + Mt[1] * w1); mm[1] = -(Mt[2] * w0 + Mt[3] * w1); mm[2] = m0 * w0 + m1 * w1 - w2;
            float *da = D[e->a];
            da[0] += Q[0]; da[1] += Q[1]; da[3] += Q[3]; da[2] += mm[0]; da[4] += mm[1]; da[5] += mm[2];
        }
        /* inverse diagonal blocks */
        for (int i = 0; i < nkf; i++) {
            float A[9] = {D[i][0], D[i][1], D[i][2], D[i][1], D[i][3], D[i][4], D[i][2], D[i][4], D[i][5]}, I[9];
            if (!m3_inv(A, I)) for (int k = 0; k < 9; k++) I[k] = 0.0f;
            float *d = dinv + 6 * i;
            d[0] = I[0]; d[1] = I[1]; d[2] = I[2]; d[3] = I[4]; d[4] = I[5]; d[5] = I[8];
        }
        /* PCG on H x = -b, x0 = 0 */
        for (int i = 0; i < N; i++) { vr[i] = -b[i]; vx[i] = 0.0f; }
        vr[0] = vr[1] = vr[2] = 0.0f;
        precond(vr, vp);
        float rz = dot(vr, vp), rz0 = rz;
        for (int k = 0; k < 25 && rz > 1e-12f * rz0 && rz > 1e-20f; k++) {
            hmul(vp, vq);
            float pq = dot(vp, vq);
            if (pq <= 0.0f) break;
            float al = rz / pq;
            for (int i = 0; i < N; i++) { vx[i] += al * vp[i]; vr[i] -= al * vq[i]; }
            precond(vr, vq);
            float rz1 = dot(vr, vq), be = rz1 / rz;
            rz = rz1;
            for (int i = 0; i < N; i++) vp[i] = vq[i] + be * vp[i];
        }
        float mx = 0.0f;
        for (int i = 1; i < nkf; i++) {
            kp[i].x += vx[3 * i]; kp[i].y += vx[3 * i + 1]; kp[i].t = fwrap(kp[i].t + vx[3 * i + 2]);
            float a = fabsf_(vx[3 * i]) + fabsf_(vx[3 * i + 1]);
            if (a > mx) mx = a;
        }
        moved += mx;
        if (mx < 1e-3f) break;
    }
    return moved;
}

static void rebuild(void)
{
    eng_run(OP_CLEAR);
    eng_beams(64, 0, 16);
    for (int i = 0; i < nkf; i++) {
        for (int w = 0; w < 16; w++) {
            uint32_t v = VRAM[16 * i + w];
            for (int q = 0; q < 4; q++) {
                uint32_t r = (v >> (8 * q)) & 255;
                scan_wr(4 * w + q, r == 255 ? (64u << 8) : ((r << 6) | (1u << 16)));
            }
        }
        eng_pose(kp[i].x, kp[i].y, kp[i].t);
        eng_run(OP_INTEGRATE);
    }
    graph_rebuilds++;
}

/* wide match around the estimate, one rotation per job; returns 1 and the pose if accepted */
static int loop_match(pose_t *m)
{
    int bs = -1, bk = 0, bi = 0, bj = 0;
    int sb[13], si[13], sj[13], s2[13];
    for (int k = 0; k < 13; k++) {
        eng_match(R.est.x, R.est.y, R.est.t + (float)(k - 6) * 0.0261799f, 1, 0.0f, 17, 17, 256, 1, 768);
        uint32_t b = SL_RD(SL_BEST);
        sb[k] = (int)(SL_RD(SL_BEST_S) & 0xFFFF); si[k] = (int)((b >> 8) & 31); sj[k] = (int)((b >> 16) & 31);
        s2[k] = 0;
        for (int n = 0; n < 289; n++) {               /* best farther than 2 steps from the slice's peak */
            int s = (int)((VRAM[768 + n / 2] >> (16 * (n & 1))) & 0xFFFF), i = n % 17, j = n / 17;
            int di = i - si[k], dj = j - sj[k];
            if ((di > 2 || di < -2 || dj > 2 || dj < -2) && s > s2[k]) s2[k] = s;
        }
        if (sb[k] > bs) { bs = sb[k]; bk = k; bi = si[k]; bj = sj[k]; }
    }
    int P = (int)(SL_RD(SL_BEST_S) >> 16), sec = 0;
    for (int k = 0; k < 13; k++) {
        int dk = k - bk, di = si[k] - bi, dj = sj[k] - bj;
        int far = dk > 2 || dk < -2 || di > 2 || di < -2 || dj > 2 || dj < -2;
        int s = far ? sb[k] : s2[k];
        if (s > sec) sec = s;
    }
#ifdef DBGGRAPH
    fprintf(stderr, "loop try step %d: best %d of %d (%.0f%%), second %d (%.0f%%) at k %d i %d j %d\n", R.step, bs, P * 255, 100.0 * bs / (P * 255), sec, 100.0 * sec / bs, bk, bi, bj);
#endif
    if (P < 16 || bs * 10 < P * 255 * 6 || sec * 100 >= bs * 85) return 0;
    m->x = R.est.x + (float)(bi - 8) * (1.0f / 16.0f);
    m->y = R.est.y + (float)(bj - 8) * (1.0f / 16.0f);
    m->t = fwrap(R.est.t + (float)(bk - 6) * 0.0261799f);
    return 1;
}

void graph_step(void)
{
    grid_front();
    m3_add(accP, grid_inc);
    dopt_update();
    int add = nkf == 0;
    if (nkf > 0 && nkf < MAXKF) {
        pose_t *l = &kp[nkf - 1];
        float dx = R.est.x - l->x, dy = R.est.y - l->y;
        add = dx * dx + dy * dy > 0.25f || fabsf_(fwrap(R.est.t - l->t)) > 0.7854f;
    }
    if (add) {
        int i = nkf++;
        kp[i] = R.est;
        kt[i][0] = (int16_t)iround(R.tru.x * 1000.0f); kt[i][1] = (int16_t)iround(R.tru.y * 1000.0f); kt[i][2] = (int16_t)iround(R.tru.t * 1000.0f);
        kd[i] = (uint8_t)dopt_q(R.dopt);
        kl[i] = (uint16_t)clampf_i(R.path * 16.0f, 0, 65535);
        store_scan(i);
        if (i > 0) {
            float z[3];
            rel(&kp[i - 1], &kp[i], z);
            add_edge(i - 1, i, z, accP, 0);
        }
        for (int k = 0; k < 9; k++) accP[k] = 0.0f;
        /* loop closure candidate: the nearest keyframe at least 10 older, within 1 m */
        int c = -1;
        float bd = 1.0f;
        for (int j = 0; j + 10 <= i && kl[i] - kl[j] > 64; j++) {             /* 10 keyframes and 4 m back */
            float dx = kp[j].x - R.est.x, dy = kp[j].y - R.est.y, d = dx * dx + dy * dy;
            if (d < bd) { bd = d; c = j; }
        }
        pose_t m;
        if (c >= 0 && i - last_try >= 3 && graph_ne < MAXEDGE) {
            last_try = i;
            eng_run(OP_LFIELD);
            if (loop_match(&m)) {
                float z[3], cov[9] = {0.0009f, 0, 0, 0, 0.0009f, 0, 0, 0, 0.0003f};
                rel(&kp[c], &m, z);
                add_edge(c, i, z, cov, 1);
                /* the truth of the closure */
                pose_t ta = {(float)kt[c][0] * 0.001f, (float)kt[c][1] * 0.001f, (float)kt[c][2] * 0.001f}, tb = R.tru;
                float zt[3];
                rel(&ta, &tb, zt);
                if ((zt[0] - z[0]) * (zt[0] - z[0]) + (zt[1] - z[1]) * (zt[1] - z[1]) > 0.04f) R.false_closures++;
                R.closures++;
#ifdef DBGGRAPH
                for (int q = 0; q < nkf; q++) fprintf(stderr, "kf %2d before %6.3f %6.3f %6.3f truth %6.3f %6.3f %6.3f\n", q, kp[q].x, kp[q].y, kp[q].t, kt[q][0] * 0.001, kt[q][1] * 0.001, kt[q][2] * 0.001);
#endif
                float moved = optimise();
#ifdef DBGGRAPH
                for (int q = 0; q < nkf; q++) fprintf(stderr, "kf %2d after  %6.3f %6.3f %6.3f\n", q, kp[q].x, kp[q].y, kp[q].t);
#endif
                R.est = kp[i];
                /* uncertainty since the closure: back to that of the old keyframe */
                float f = dopt_f(kd[c]) / (R.dopt > 1e-9f ? R.dopt : 1e-9f);
                if (f < 1.0f) for (int k = 0; k < 9; k++) R.P[k] *= f;
                if (moved > 0.02f) { rebuild(); return; }      /* the map is only redrawn if the poses moved */
            }
        }
    }
    integrate_est();
}
