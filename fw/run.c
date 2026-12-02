/*
 * run.c - one SLAM run: start, step (planner, drive, simulate, sense, back-end, metrics), stop rules,
 * the odometry prediction shared by the back-ends, CRC of the run.   SPDX-License-Identifier: MIT
 */
#include "run.h"
#include "eng.h"

run_t R;
uint32_t SCR[SCR_WORDS];
float PG[9], PQ[9];                     /* Jacobian G and motion noise V M V^T of the last prediction */

static void odo_reset(void) { }
static void odo_step(void);
static void oracle_step(void);
static void (*const RESET[NBACK])(void) = {ekf_reset, fast_reset, grid_reset, graph_reset, odo_reset, odo_reset};
static void (*const STEP[NBACK])(void) = {ekf_step, fast_step, grid_step, graph_step, odo_step, oracle_step};

static const float ALPHA_F[4] = {0.05f, 0.03f, 0.05f, 0.01f};
static const float NOISE_F[3] = {0.5f, 1.0f, 2.0f};

/* x = x (+) u with the last odometry; P = G P G^T + V M V^T (M from the noise model the filter assumes) */
void predict(pose_t *x, float *P)
{
    float r1 = R.ux, t = R.uy, r2 = R.ut, k = NOISE_F[R.c.noise];
    float a = x->t + r1, c = fcos(a), s = fsin(a);
    float s1 = k * (ALPHA_F[0] * fabsf_(r1) + ALPHA_F[1] * fabsf_(t)) + 1e-4f;
    float s2 = k * (ALPHA_F[2] * fabsf_(t) + ALPHA_F[3] * (fabsf_(r1) + fabsf_(r2))) + 1e-4f;
    float s3 = k * (ALPHA_F[0] * fabsf_(r2) + ALPHA_F[1] * fabsf_(t)) + 1e-4f;
    float V[9] = {-t * s, c, 0.0f, t * c, s, 0.0f, 1.0f, 0.0f, 1.0f};
    float VM[9], T1[9];
    for (int i = 0; i < 9; i += 3) { VM[i] = V[i] * s1 * s1; VM[i + 1] = V[i + 1] * s2 * s2; VM[i + 2] = V[i + 2] * s3 * s3; }
    m3_mulT(VM, V, PQ);
    PQ[0] += 1e-6f; PQ[4] += 1e-6f; PQ[8] += 1e-6f;          /* lateral slip: keeps P_t invertible */
    PG[0] = 1.0f; PG[1] = 0.0f; PG[2] = -t * s;
    PG[3] = 0.0f; PG[4] = 1.0f; PG[5] = t * c;
    PG[6] = 0.0f; PG[7] = 0.0f; PG[8] = 1.0f;
    m3_mul(PG, P, T1);
    m3_mulT(T1, PG, P);
    m3_add(P, PQ);
    *x = pose_add(*x, r1, t, r2);
}

void integrate_est(void)
{
    eng_pose(R.est.x, R.est.y, R.est.t);
    eng_beams(128, 0, 8);
    eng_run(OP_INTEGRATE);
}

static void odo_step(void)
{
    predict(&R.est, R.P);
    integrate_est();
}

static void oracle_step(void)
{
    R.est = R.tru;
    for (int i = 0; i < 9; i++) R.P[i] = (i & 3) ? 0.0f : 1e-6f;
    integrate_est();
}

float cov_dopt(const float *P)
{
    float d = m3_det(P) * (0.12f * 0.12f);
    if (d <= 1e-30f) return 0.0f;
    return fexp(flog(d) * (1.0f / 3.0f));
}

void dopt_update(void) { R.dopt = cov_dopt(R.P); }

int dopt_q(float d) { return d <= 1e-6f ? 0 : clampf_i(flog(d * 1e6f) * (12.0f / 0.693147f) + 0.5f, 0, 255); }
float dopt_f(int q) { return 1e-6f * fexp((float)q * (0.693147f / 12.0f)); }

static uint32_t crc_word(uint32_t crc, uint32_t w)
{
    crc = ~crc;
    for (int i = 0; i < 32; i++) {
        crc ^= w & 1; w >>= 1;
        crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1)));
    }
    return ~crc;
}

static uint32_t fbits(float f) { union { float f; uint32_t u; } a; a.f = f; return a.u; }

void run_start(const rcfg_t *c)
{
    uint8_t *p = (uint8_t *)&R;
    for (unsigned i = 0; i < sizeof R; i++) p[i] = 0;
    R.c = *c;
    uint32_t s = c->seed * 2654435761u + 0x9E3779B9u;
    R.rng_sim = s ? s : 1;
    R.rng_alg = (s ^ 0x5bd1e995u) ? (s ^ 0x5bd1e995u) : 7;
    R.seed_scan = (s ^ 0x12345678u) | 1;
    eng_init();
    sim_load_world(c->world);
    sim_reset();
    for (int i = 0; i < 9; i++) R.P[i] = (i & 3) ? 0.0f : 1e-6f;
    R.step90 = -1;
    RESET[c->back]();
    plan_reset();
}

void run_metrics(void)
{
    SL_WR(SL_VPTR, 768);
    eng_run(OP_STATS);
    R.nfree = SL_RD(SL_NFREE); R.nunk = SL_RD(SL_NUNK); R.nocc = SL_RD(SL_NOCC); R.hsum = SL_RD(SL_HSUM);
    R.nfront = SL_RD(SL_NFRONT); R.tp = SL_RD(SL_TP); R.fp = SL_RD(SL_FP); R.fn = SL_RD(SL_FN);
    uint32_t tn = R.nfree - R.fn, known = R.nfree + R.nocc;
    R.coverage = (int)(tn * 1000u / (uint32_t)R.nreach);
    R.accuracy = known ? (int)((R.tp + tn) * 1000u / known) : 1000;
}

int run_step(void)
{
    if (R.reason) return 0;
    uint32_t e0 = eng_busy_total(), c0 = CPU_CLOCKS();
    float v = 0.0f, w = 0.0f;
    if (R.step) drive(&v, &w);
    else R.ux = R.uy = R.ut = 0.0f;
    if (R.step) sim_move(v, w);
    sim_sense();
    STEP[R.c.back]();
    dopt_update();
    run_metrics();
    /* errors against the truth */
    float ex = R.tru.x - R.est.x, ey = R.tru.y - R.est.y, et = fwrap(R.tru.t - R.est.t);
    R.se_xy += ex * ex + ey * ey;
    R.se_t += et * et;
    float Pi[9];
    if (m3_inv(R.P, Pi)) {
        float e[3] = {ex, ey, et}, n = 0.0f;
        for (int i = 0; i < 3; i++) n += e[i] * (Pi[3 * i] * e[0] + Pi[3 * i + 1] * e[1] + Pi[3 * i + 2] * e[2]);
        R.nees_n++;
        if (n >= 0.216f && n <= 9.348f) R.nees_in++;
    }
    if (R.step % 10 == 0 && R.ntr < NTRACE) {
        R.trx[R.ntr][0] = (uint8_t)clampf_i(R.tru.x * 32.0f, 0, 255); R.trx[R.ntr][1] = (uint8_t)clampf_i(R.tru.y * 32.0f, 0, 255);
        R.tre[R.ntr][0] = (uint8_t)clampf_i(R.est.x * 32.0f, 0, 255); R.tre[R.ntr][1] = (uint8_t)clampf_i(R.est.y * 32.0f, 0, 255);
        R.trd[R.ntr] = (uint8_t)dopt_q(R.dopt);
        R.ntr++;
    }
    R.crc = crc_word(crc_word(crc_word(R.crc, fbits(R.est.x)), fbits(R.est.y)), fbits(R.est.t));
    R.step++;
    if (R.step == 250) R.cov_at[0] = R.coverage;
    if (R.step == 500) R.cov_at[1] = R.coverage;
    if (R.step == 1000) R.cov_at[2] = R.coverage;
    if (R.step90 < 0 && R.coverage >= 900) R.step90 = R.step;
    /* stop rules and the planner */
    if (R.step % 100 == 0) {
        if (R.step >= 200 && !plan_mode && R.hsum_old - R.hsum < R.hsum_old / 100) R.reason = R_DONE_ENT;
        R.hsum_old = R.hsum;
    }
    if (R.step >= R.c.steps) R.reason = R_DONE_BUDGET;
    if (!R.reason && (R.step % 5 == 0 || !path_n) && !plan_step()) R.reason = R_DONE_FRONT;
    R.eng_clk += eng_busy_total() - e0;
    R.cpu_clk += CPU_CLOCKS() - c0;
    return !R.reason;
}

/* CRC of the final map (log-odds of every cell) after the pose CRC */
uint32_t run_crc(void)
{
    uint32_t c = R.crc;
    for (int i = 0; i < NCELL; i += 4) {
        uint32_t w = 0;
        for (int k = 0; k < 4; k++) w |= (GRID[i + k] & 31u) << (8 * k);
        c = crc_word(c, w);
    }
    return c;
}
