/*
 * slam_cli.c - runs SLAM runs on the PC with the C model of the engine: the same firmware code as the
 * board (fw/run.c and the back-ends), without the user interface.
 * usage: slam_cli <world> <slam> <policy> <seed> <noise> <steps> [map.ppm]   (prints the CSV line)
 *        slam_cli bench <steps> <seeds> [worlds]                               (the whole matrix)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <xmmintrin.h>
#include "../fw/run.h"
#include "../fw/hw.h"
#include "slam_model.h"

uint32_t host_dl[2][1024], host_gd[2][1024];
uint16_t host_pal[32];
volatile uint32_t host_io[16];
static int quiet;
void host_uart(int c) { if (!quiet) putchar(c); }
uint32_t host_cycles(void) { return 0; }
void log_header(void);
void log_run(void);
int run_ate_mm(void);
extern int graph_rebuilds, fast_neff_x10;

static void dump_map(const char *fn)
{
    FILE *f = fopen(fn, "wb");
    fprintf(f, "P6 %d %d 255\n", GW * 4, GH * 4);
    for (int y = GH * 4 - 1; y >= 0; y--)
        for (int x = 0; x < GW * 4; x++) {
            uint16_t c = host_grid[(y / 4) * GW + x / 4];
            int L = CELL_L(c), T = CELL_T(c);
            int g = L <= -2 ? 255 : L >= 2 ? 0 : 140;
            unsigned char p[3] = {(unsigned char)g, (unsigned char)g, (unsigned char)g};
            if (T && L < 2) { p[0] = 230; p[1] = 120; p[2] = 120; }
            if (T && L >= 2) { p[0] = 40; p[1] = 40; p[2] = 160; }
            fwrite(p, 1, 3, f);
        }
    fclose(f);
}

static void dump_traj(const char *fn)
{
    FILE *f = fopen(fn, "w");
    for (int i = 0; i < R.ntr; i++) fprintf(f, "%d %d %d %d %d\n", R.trx[i][0], R.trx[i][1], R.tre[i][0], R.tre[i][1], R.trd[i]);
    fclose(f);
}

int main(int argc, char **argv)
{
    _mm_setcsr(_mm_getcsr() | 0x8040);           /* flush to zero, denormals are zero: as fw/fp.c */
    slam_model_reset();
    if (argc > 1 && !strcmp(argv[1], "bench")) {
        int steps = atoi(argv[2]), seeds = atoi(argv[3]);
        int wmask = argc > 4 ? atoi(argv[4]) : 15;
        log_header();
        for (int w = 0; w < 4; w++) {
            if (!((wmask >> w) & 1)) continue;
            for (int b = 0; b < 4; b++)
                for (int p = 0; p < 3; p++)
                    for (int s = 1; s <= seeds; s++) {
                        rcfg_t c = {(uint8_t)w, (uint8_t)b, (uint8_t)p, 1, (uint16_t)steps, (uint32_t)s};
                        run_start(&c);
                        while (run_step()) { }
                        log_run();
                        fflush(stdout);
                    }
        }
        return 0;
    }
    if (getenv("MT")) {                          /* matcher test: oracle map, perturbed prediction */
        int w = atoi(getenv("MT"));
        rcfg_t c = {(uint8_t)w, B_ORACLE, P_GAIN, 1, 400, 3};
        extern int scan_match(const pose_t *, pose_t *); extern float match_cov[9];
        run_start(&c);
        double se[3] = {0}, sc[3] = {0}, me[3] = {0}; int n = 0, nin = 0;
        uint32_t rs = 99;
        while (run_step()) {
            if (R.step < 20) continue;
            pose_t p = {R.tru.x + 0.03f * rnd_n(&rs), R.tru.y + 0.03f * rnd_n(&rs), R.tru.t + 0.026f * rnd_n(&rs)}, m;
            if (!scan_match(&p, &m)) continue;
            float e[3] = {m.x - R.tru.x, m.y - R.tru.y, fwrap(m.t - R.tru.t)}, Ci[9];
            for (int k = 0; k < 3; k++) { se[k] += e[k] * e[k]; sc[k] += match_cov[4 * k]; me[k] += e[k]; }
            m3_inv(match_cov, Ci);
            float q = 0; for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) q += e[a] * Ci[3 * a + b] * e[b];
            nin += q < 7.81f; n++;
        }
        printf("matches %d  rms err %.4f %.4f %.4f  mean err %.4f %.4f %.4f  claimed sd %.4f %.4f %.4f  inside 95%%: %.2f\n", n,
               sqrt(se[0] / n), sqrt(se[1] / n), sqrt(se[2] / n), me[0] / n, me[1] / n, me[2] / n, sqrt(sc[0] / n), sqrt(sc[1] / n), sqrt(sc[2] / n), (double)nin / n);
        return 0;
    }
    if (argc < 7) { fprintf(stderr, "usage: slam_cli world slam policy seed noise steps [map.ppm]\n"); return 1; }
    rcfg_t c = {(uint8_t)atoi(argv[1]), (uint8_t)atoi(argv[2]), (uint8_t)atoi(argv[3]), (uint8_t)atoi(argv[5]),
                (uint16_t)atoi(argv[6]), (uint32_t)atoi(argv[4])};
    run_start(&c);
    if (getenv("NSTEP")) {                       /* the pose CRC after n steps (for tb_soc, TC-10) */
        int n = atoi(getenv("NSTEP"));
        while (R.step < n && run_step()) { }
        printf("RUN step %d crc %08x\n", R.step, R.crc);
        return 0;
    }
    int verbose = getenv("V") != NULL, v2 = verbose && atoi(getenv("V")) == 2;
    extern int match_score, match_pts, match_ok; extern pose_t match_pose, match_pred; extern float match_cov[9];
    while (run_step()) {
        if (v2 && R.step % 5 == 0)
            fprintf(stderr, "%4d err %6.3f %6.3f %6.3f | pred err %6.3f %6.3f %6.3f | match err %6.3f %6.3f %6.3f ok %d s %d/%d cov %.4f %.4f %.4f\n", R.step,
                    R.est.x - R.tru.x, R.est.y - R.tru.y, fwrap(R.est.t - R.tru.t), match_pred.x - R.tru.x, match_pred.y - R.tru.y,
                    fwrap(match_pred.t - R.tru.t), match_pose.x - R.tru.x, match_pose.y - R.tru.y, fwrap(match_pose.t - R.tru.t),
                    match_ok, match_score, match_pts * 255, fsqrt(match_cov[0]), fsqrt(match_cov[4]), fsqrt(match_cov[8]));
        if (verbose && R.step % (v2 ? 1000000 : atoi(getenv("V")) >= 3 ? 5 : 50) == 0)
            fprintf(stderr, "step %4d tru %.2f %.2f %.2f est %.2f %.2f %.2f cov %3d dopt %.2e lm %d closures %d front %u plan %d mode %d\n",
                    R.step, R.tru.x, R.tru.y, R.tru.t, R.est.x, R.est.y, R.est.t, R.coverage, R.dopt, lm_n, R.closures, R.nfront, plan_n, plan_mode);
    }
    log_header();
    log_run();
    fprintf(stderr, "steps %d reason %d ATE %d mm coverage %d accuracy %d path %.1f m collisions %d closures %d/%d lm %d rebuilds %d engine clk/step %u\n",
            R.step, R.reason, run_ate_mm(), R.coverage, R.accuracy, R.path, R.collisions, R.closures, R.false_closures, R.c.back == B_GRAPH ? graph_nkf() : lm_n,
            graph_rebuilds, R.step ? R.eng_clk / R.step : 0);
    if (argc > 7) { dump_map(argv[7]); dump_traj("traj.txt"); }
    return 0;
}
