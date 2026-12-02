/*
 * run.h - the SLAM run: configuration, truth, estimate, metrics; shared by the simulation, the back-ends,
 * the planner and the pages.   SPDX-License-Identifier: MIT
 *
 * Units: metres and radians in float for the algorithms; the engine works in cells of 1/16 m.
 */
#pragma once
#include <stdint.h>
#include "fmath.h"
#include "slam.h"

#define CELLS_F 16.0f                   /* cells per metre */
#define DT 0.2f                         /* simulated time per step, s */
#define MAXLM 12                        /* landmarks (EKF, per particle in FastSLAM) */
#define NPART 16                        /* FastSLAM particles */
#define MAXKF 40                        /* graph SLAM keyframes */
#define MAXEDGE 48
#define NTRACE 150                      /* trajectory points kept (every 10th step) */

typedef struct { float x, y, t; } pose_t;

enum { W_ROOMS, W_LOOP, W_PILLARS, W_CORRIDOR, NWORLD };
enum { B_EKF, B_FAST, B_GRID, B_GRAPH, B_ODO, B_ORACLE, NBACK };
enum { P_NEAR, P_GAIN, P_UNC, NPOL };
enum { R_RUN, R_DONE_FRONT, R_DONE_ENT, R_DONE_BUDGET, R_DONE_STUCK };   /* stop reasons */

typedef struct { uint8_t world, back, pol, noise; uint16_t steps; uint32_t seed; } rcfg_t;

typedef struct { float r, b; uint8_t id; } det_t;   /* pillar detection: range, bearing (robot frame); true id (metrics only) */

typedef struct {
    rcfg_t c;
    pose_t tru, est, odo;               /* truth, estimate, dead reckoning */
    float P[9];                         /* pose covariance of the estimate (x, y, theta), row major */
    float dopt;                         /* D-opt of P (theta scaled by the robot radius), m^2 */
    float ux, uy, ut;                   /* last odometry (delta_r1, delta_t, delta_r2) */
    uint32_t rng_sim, rng_alg;          /* xorshift states: simulation, algorithms */
    uint32_t seed_scan;                 /* SIMSCAN noise seed */
    int step, reason, collisions, closures, false_closures, nreach;
    float path, se_xy, se_t;            /* path length, sums of squared errors */
    int nees_in, nees_n;                /* NEES inside the 95 % band */
    int cov_at[3], step90;              /* coverage (per mille) at 250, 500, 1000 steps; step at 90 % */
    int coverage, accuracy;             /* per mille */
    uint32_t hsum, hsum_old;            /* map entropy (Q.7 bits), entropy 100 steps ago */
    uint32_t nfree, nocc, nunk, tp, fp, fn, nfront;
    uint32_t eng_clk, cpu_clk;          /* clocks spent in steps */
    uint32_t crc;
    int ndet; det_t det[12];
    uint16_t ntr; uint8_t trx[NTRACE][2], tre[NTRACE][2];   /* traces in half cells: truth, estimate */
    uint8_t trd[NTRACE];                /* D-opt at the trace points (dopt_q) */
} run_t;

extern run_t R;

/* sim.c */
void sim_load_world(int w);             /* truth bits into the grid, D = 7, L = 0; count reachable cells */
void sim_reset(void);                   /* robot at the start pose */
void sim_move(float v, float w);        /* truth motion with collision stop, noisy odometry into R.ux .. */
void sim_sense(void);                   /* SIMSCAN at the truth; pillar detections */
pose_t pose_add(pose_t p, float r1, float t, float r2);
int  world_pillars(int w, const int16_t **p);
int  occ_truth(int cx, int cy);

/* run.c */
void run_start(const rcfg_t *c);
int  run_step(void);                    /* one step; returns 0 when the run has finished */
void run_metrics(void);                 /* STATS: counts, coverage, accuracy */
void dopt_update(void);
float cov_dopt(const float *P);

/* back-ends: ekf.c, fast.c, grid.c, graph.c */
void ekf_reset(void);   void ekf_step(void);
void fast_reset(void);  void fast_step(void);
void grid_reset(void);  void grid_step(void);
void graph_reset(void); void graph_step(void);
extern int lm_n;                        /* landmarks of the estimate (EKF, best particle) */
void lm_get(int i, float *x, float *y, float *P3);   /* position and covariance (xx, xy, yy) */
int  graph_nkf(void);
void graph_kf(int i, pose_t *p);
int  graph_edge(int e, int *a, int *b);  /* returns 1 for a loop closure */
extern int graph_ne;
int  fast_part(int k, pose_t *p, float *w);

/* explore.c */
void plan_reset(void);
int  plan_step(void);                   /* every few steps: candidates, utilities, path; 0 = nothing left */
void drive(float *v, float *w);         /* pure pursuit on the path */
extern int plan_n, plan_goal, plan_mode, path_n;
extern uint8_t plan_cx[32], plan_cy[32];         /* candidates (coarse cells) */
extern uint16_t plan_ig[32], plan_d[32];         /* gain (bits), distance (coarse cells) */
extern uint8_t plan_kind[32];                    /* 0 frontier, 1 revisit */
extern uint8_t path_x[64], path_y[64];           /* path, coarse cells (2 x 2 map cells) */

/* small linear algebra (la.c) */
void m3_mul(const float *a, const float *b, float *c);        /* c = a b */
void m3_mulT(const float *a, const float *b, float *c);       /* c = a b^T */
int  m3_inv(const float *a, float *b);                        /* 0 if singular */
void m3_add(float *a, const float *b);
float m3_det(const float *a);
void m3_sym(float *a);
void m3_chol_sample(const float *P, float *z, uint32_t *rng); /* z ~ N(0, P) */

/* run.c helpers */
#define SCR_WORDS 768                   /* scratch shared by the planner, the matcher moments, the graph solver, pages */
extern uint32_t SCR[SCR_WORDS];
int dopt_q(float d);                    /* 12 log2(d / 1e-6), 0..255 */
float dopt_f(int q);
extern float PG[9], PQ[9];
void predict(pose_t *x, float *P);
void integrate_est(void);
uint32_t run_crc(void);
int run_ate_mm(void);                   /* log.c */
int run_eth_mrad(void);
static inline int clampf_i(float v, int lo, int hi) { int i = (int)v; return i < lo ? lo : i > hi ? hi : i; }
#ifdef HOST
uint32_t host_cycles(void);
#define CPU_CLOCKS() host_cycles()
#else
#include "hw.h"
#define CPU_CLOCKS() IO(IO_CYCLES)
#endif
