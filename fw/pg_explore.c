/*
 * pg_explore.c - page "Explore": the map with the robot, its estimate and uncertainty, landmarks or
 * particles or keyframes, frontier candidates and the path; the run settings; run control (bg_work).
 * SPDX-License-Identifier: MIT
 */
#include "ui.h"
#include "hw.h"

rcfg_t UC = {W_ROOMS, B_GRID, P_GAIN, 1, 1500, 1};
int run_on, speed = 2, layer, show = 0x1F;
uint32_t steps_per_s;
const char *const BACK_NAME[NBACK] = {"EKF", "FastSLAM 2.0", "Grid", "Graph", "Odometry", "Oracle"};
const char *const POL_NAME[NPOL] = {"P1 nearest", "P2 gain", "P3 uncert."};
const char *const WNAME[NWORLD] = {"Rooms", "Loop", "Pillars", "Corridor"};
static const char *const SPEED_N[4] = {"1x", "5x", "20x", "max"};
static const uint8_t SPEED_R[4] = {1, 5, 20, 255};     /* twelfths of a step per frame (1x: real time) */
static const char *const LAYER_N[4] = {"occupancy", "error", "distance", "entropy"};
static const char *const SHOW_N[4] = {"all", "estimate", "truth", "map only"};
static const uint8_t SHOW_M[4] = {0x1F, 0x1E, 0x01, 0x00};
static int show_i, credit, nsteps, last_closures, flash;
extern int fast_neff_x10;
void log_run(void);

void run_restart(void)
{
    while (IO(IO_SLBUSY) & 1) { }
    run_start(&UC);
    run_step();                                    /* the first scan */
    last_closures = 0;
}

int bg_work(void)
{
    if (bench_on) return bench_task();
    if (!run_on) return 0;
    if (credit < 12) return 0;
    credit -= 12;
    if (!run_step()) {
        run_on = 0;
        if (keys_sw & 4) log_run();                /* SW2: UART log */
        if (keys_sw & 1) {                         /* SW0: demo tour, P2 through worlds and back-ends */
            UC.pol = P_GAIN;
            if (++UC.back > B_GRAPH) { UC.back = B_EKF; UC.world = (uint8_t)wrapi(UC.world + 1, NWORLD); }
            run_restart();
            run_on = 1;
        }
    }
    nsteps++;
    return 1;
}

/* once per frame (ui.c): step credit, steps per second, LEDs */
void run_tick(void)
{
    static uint32_t f0;
    if (run_on) credit += SPEED_R[speed];
    if (credit > 12 * 64) credit = 12 * 64;
    if (T - (int)f0 >= 58) { steps_per_s = (uint32_t)nsteps * 58u / (uint32_t)(T - (int)f0); nsteps = 0; f0 = (uint32_t)T; }
    if (R.closures != last_closures) { last_closures = R.closures; flash = 60; show_toast("Loop closure"); }
    if (flash > 0) flash--;
    IO(IO_LED) = (uint32_t)(((T >> 5) & 1) | ((IO(IO_SLBUSY) & 1) << 1) | ((R.reason != 0) << 2) | ((flash > 0) << 3));
}

static void stat(int x, int y, const char *k, const char *v, uint16_t c)
{
    g_text(x, y, 0, C_DIM, 16, k, ALIGN_L);
    g_text(x + 82, y, 0, c, 16, v, ALIGN_R);
}

void pg_explore(void)
{
    char b[32], *p;

    /* ---- map ---- */
    map_palette(layer);
    IO(IO_MAPCTL) = (uint32_t)layer | ((show & 16) ? 8u : 0u) | (((keys_sw & 2) || (show == 1)) ? 16u : 0u);
    g_rect(2, 24, 260, 196, 4, C_DARK, 16);
    map_window(4, 26, 2, 0, GH - 1, GW, GH);
    if (show & 1) { mtrace(R.trx, R.ntr, C_ORANGE, 10); mrobot(&R.tru, C_ORANGE, 9); }
    if (show & 2) {
        mtrace(R.tre, R.ntr, C_CYAN, 14);
        if (R.c.back == B_FAST && (show & 8))
            for (int k = 0; k < NPART; k++) { pose_t q; float w; fast_part(k, &q, &w); mdot(q.x, q.y, 3, C_YELLOW, 12); }
        if (R.c.back == B_GRAPH)
            for (int i = 0; i < graph_nkf(); i++) { pose_t q; graph_kf(i, &q); mdot(q.x, q.y, 3, C_PURPLE, 14); }
        if ((R.c.back == B_EKF || R.c.back == B_FAST))
            for (int i = 0; i < lm_n; i++) {
                float x, y, P3[3];
                lm_get(i, &x, &y, P3);
                mdot(x, y, 4, C_PINK, 16);
                if (show & 4) mellipse(x, y, P3[0], P3[2], C_PINK, 12);
            }
        if (show & 4) mellipse(R.est.x, R.est.y, R.P[0], R.P[4], C_YELLOW, 14);
        if (show & 16) {
            int16_t xs[65], ys[65];
            xs[0] = (int16_t)msx(R.est.x); ys[0] = (int16_t)msy(R.est.y);
            for (int i = 0; i < path_n; i++) {
                xs[i + 1] = (int16_t)(mv_x * 16 + (4 * path_x[i] + 2 - 2 * mv_cx0) * 8 * mv_s);
                ys[i + 1] = (int16_t)(mv_y * 16 + (2 * (mv_top + 1) - 4 * path_y[i] - 2) * 8 * mv_s);
            }
            if (path_n) poly(xs, ys, path_n + 1, 8, C_GREEN, 12);
            for (int i = 0; i < plan_n; i++) {
                float x = ((float)plan_cx[i] + 0.5f) * 0.125f, y = ((float)plan_cy[i] + 0.5f) * 0.125f;
                mring(x, y, i == plan_goal ? 9 : 5, 2, plan_kind[i] ? C_PURPLE : C_GREEN, i == plan_goal ? 16 : 10);
            }
        }
        mrobot(&R.est, C_CYAN, 16);
    }

    /* ---- numbers under the map ---- */
    int y = 224;
    fmt_int(b, R.step);                         stat(4, y, "step", b, C_TEXT);
    p = fmt_int(b, run_ate_mm()); str_cat(p, " mm"); stat(92, y, "ATE", b, C_CYAN);
    p = fmt_fix(b, R.coverage, 1); str_cat(p, "%"); stat(180, y, "cover", b, C_GREEN);
    y += 15;
    p = fmt_fix(b, R.accuracy, 1); str_cat(p, "%"); stat(4, y, "acc", b, C_TEXT);
    p = fmt_k(b, R.hsum >> 7); str_cat(p, " b"); stat(92, y, "H", b, C_TEXT);
    p = fmt_f(b, R.dopt * 1e6f, 0); str_cat(p, "u"); stat(180, y, "D-opt", b, plan_mode ? C_PURPLE : C_TEXT);
    y += 15;
    p = fmt_f(b, R.path, 1); str_cat(p, " m"); stat(4, y, "path", b, C_TEXT);
    if (R.c.back == B_GRAPH) { fmt_int(b, R.closures); stat(92, y, "loops", b, flash ? C_PURPLE : C_TEXT); }
    else if (R.c.back == B_FAST) { fmt_fix(b, fast_neff_x10, 1); stat(92, y, "N eff", b, C_TEXT); }
    else { fmt_int(b, lm_n); stat(92, y, "landm", b, C_TEXT); }
    p = fmt_f(b, R.step ? (float)R.eng_clk / (float)R.step / 45000.0f : 0.0f, 2); str_cat(p, " ms");
    stat(180, y, "eng", b, C_TEXT);

    /* ---- controls ---- */
    int cx = 268, cw = 208, h = 20, yy = 26;
    ctl(1, cx, yy, cw, h, "SLAM", BACK_NAME[UC.back], C_CYAN); yy += 23;
    ctl(2, cx, yy, cw, h, "POLICY", POL_NAME[UC.pol], C_CYAN); yy += 23;
    ctl(3, cx, yy, cw, h, "WORLD", WNAME[UC.world], C_CYAN); yy += 23;
    static const char *const NN[3] = {"low", "default", "high"};
    ctl(4, cx, yy, cw, h, "ODOMETRY NOISE", NN[UC.noise], C_TEXT); yy += 23;
    fmt_int(b, (int)UC.seed); ctl(5, cx, yy, cw, h, "SEED", b, C_TEXT); yy += 23;
    ctl(6, cx, yy, cw, h, "SPEED", SPEED_N[speed], C_TEXT); yy += 23;
    ctl(7, cx, yy, cw, h, "LAYER", LAYER_N[layer], C_TEXT); yy += 23;
    ctl(8, cx, yy, cw, h, "SHOW", SHOW_N[show_i], C_TEXT); yy += 26;
    ctl(9, cx, yy, 100, 24, 0, run_on ? "pause" : R.reason ? "finished" : "run", run_on ? C_ORANGE : C_GREEN);
    ctl(10, cx + 108, yy, 100, 24, 0, "reset", C_TEXT); yy += 30;
    static const char *const WHY[5] = {"", "explored", "no progress", "step budget", "stuck"};
    if (R.reason) { p = str_cat(b, "done: "); str_cat(p, WHY[R.reason]); g_text(cx + 104, yy, 0, C_GREEN, 16, b, ALIGN_C); }
    else g_text(cx + 104, yy, 0, C_FAINT, 16, plan_mode ? "loop-closing mode" : "Key2/Key3 change, Key1 next", ALIGN_C);
}

void act_explore(int k, int dir)
{
    switch (k) {
    case 1: UC.back = (uint8_t)wrapi(UC.back + dir, NBACK); run_restart(); break;
    case 2: UC.pol = (uint8_t)wrapi(UC.pol + dir, NPOL); run_restart(); break;
    case 3: UC.world = (uint8_t)wrapi(UC.world + dir, NWORLD); run_restart(); break;
    case 4: UC.noise = (uint8_t)clampi(UC.noise + dir, 0, 2); run_restart(); break;
    case 5: UC.seed = (uint32_t)clampi((int)UC.seed + dir, 1, 999); run_restart(); break;
    case 6: speed = clampi(speed + dir, 0, 3); break;
    case 7: layer = wrapi(layer + dir, 4); break;
    case 8: show_i = wrapi(show_i + dir, 4); show = SHOW_M[show_i]; break;
    case 9: if (R.reason) run_restart(); run_on = !run_on; break;
    case 10: run_on = 0; run_restart(); break;
    }
}
