/*
 * pg_state.c - page "State": what the back-end keeps. EKF: the landmarks with their uncertainty and the
 * correlation with the pose; FastSLAM: the particles and their weights; graph SLAM: the pose graph; all: the D-opt of the pose covariance over the run.   SPDX-License-Identifier: MIT
 */
#include "ui.h"
#include "eng.h"

extern int fast_neff_x10, graph_rebuilds;


void pg_state(void)
{
    char b[40], *p;
    /* D-opt over the run */
    card(4, 26, 258, 110);
    title(10, 28, "D-opt of the pose covariance (log scale)");
    plot_frame(10, 46, 246, 84, 0);
    if (R.ntr > 1) plot_line(12, 48, 242, 80, R.trd, R.ntr, 200, C_PURPLE);
    g_text(250, 48, 0, C_FAINT, 16, "1e-2", ALIGN_R);
    g_text(250, 114, 0, C_FAINT, 16, "1e-6", ALIGN_R);

    /* pose */
    card(4, 140, 258, 128);
    title(10, 142, "pose estimate and error");
    int y = 160;
    p = str_cat(b, "x "); p = fmt_f(p, R.est.x, 3); p = str_cat(p, "  y "); p = fmt_f(p, R.est.y, 3);
    p = str_cat(p, "  th "); fmt_f(p, R.est.t * 57.3f, 1);
    g_text(10, y, 0, C_TEXT, 16, b, ALIGN_L); y += 15;
    p = str_cat(b, "sd "); p = fmt_f(p, fsqrt(R.P[0]) * 1000.0f, 0); p = str_cat(p, " / "); p = fmt_f(p, fsqrt(R.P[4]) * 1000.0f, 0);
    p = str_cat(p, " mm, "); p = fmt_f(p, fsqrt(R.P[8]) * 57.3f, 2); str_cat(p, " deg");
    g_text(10, y, 0, C_YELLOW, 16, b, ALIGN_L); y += 15;
    p = str_cat(b, "error "); p = fmt_f(p, fsqrt(fsq(R.est.x - R.tru.x) + fsq(R.est.y - R.tru.y)) * 1000.0f, 0);
    p = str_cat(p, " mm, "); p = fmt_f(p, fabsf_(fwrap(R.est.t - R.tru.t)) * 57.3f, 2); str_cat(p, " deg");
    g_text(10, y, 0, C_ORANGE, 16, b, ALIGN_L); y += 15;
    p = str_cat(b, "NEES inside 95 %: "); p = fmt_int(p, R.nees_n ? R.nees_in * 100 / R.nees_n : 0); str_cat(p, " %");
    g_text(10, y, 0, C_TEXT, 16, b, ALIGN_L); y += 15;
    p = str_cat(b, BACK_NAME[R.c.back]); p = str_cat(p, " on "); str_cat(p, WNAME[R.c.world]);
    g_text(10, y, 0, C_DIM, 16, b, ALIGN_L);

    /* back-end */
    int x = 268;
    card(x, 26, 208, 218);
    if (R.c.back == B_EKF || R.c.back == B_FAST) {
        title(x + 6, 28, R.c.back == B_EKF ? "landmarks (EKF state)" : "particles (FastSLAM 2.0)");
        if (R.c.back == B_FAST) {
            float w[NPART], mx = -1e30f;
            for (int k = 0; k < NPART; k++) { pose_t q; fast_part(k, &q, &w[k]); if (w[k] > mx) mx = w[k]; }
            for (int k = 0; k < NPART; k++) {
                int h = clampi(iround(fexp(w[k] - mx) * 60.0f), 1, 60);
                g_rect(x + 8 + k * 12, 108 - h, 9, h, 2, C_YELLOW, 14);
            }
            p = str_cat(b, "N eff "); fmt_fix(p, fast_neff_x10, 1);
            g_text(x + 8, 112, 0, C_TEXT, 16, b, ALIGN_L);
        }
        int y0 = R.c.back == B_FAST ? 132 : 48;
        for (int i = 0; i < lm_n && y0 + 15 * (i / 2) < 236; i++) {
            float lx, ly, P3[3];
            lm_get(i, &lx, &ly, P3);
            p = fmt_f(b, lx, 2); p = str_cat(p, ","); p = fmt_f(p, ly, 2); p = str_cat(p, " ");
            fmt_f(p, fsqrt(P3[0] + P3[2]) * 1000.0f, 0);
            g_text(x + 8 + (i & 1) * 100, y0 + 15 * (i / 2), 0, C_PINK, 16, b, ALIGN_L);
        }
    } else if (R.c.back == B_GRAPH) {
        title(x + 6, 28, "pose graph");
        int yy = 48;
        p = fmt_int(b, graph_nkf()); str_cat(p, " keyframes"); g_text(x + 8, yy, 0, C_PURPLE, 16, b, ALIGN_L); yy += 15;
        p = fmt_int(b, graph_ne); str_cat(p, " edges"); g_text(x + 8, yy, 0, C_TEXT, 16, b, ALIGN_L); yy += 15;
        p = fmt_int(b, R.closures); str_cat(p, " loop closures"); g_text(x + 8, yy, 0, C_RED, 16, b, ALIGN_L); yy += 15;
        p = fmt_int(b, graph_rebuilds); str_cat(p, " map rebuilds"); g_text(x + 8, yy, 0, C_TEXT, 16, b, ALIGN_L);
    } else {
        title(x + 6, 28, R.c.back == B_GRID ? "grid SLAM: one pose, one map" : "no correction");
        extern int match_score, match_pts, match_ok;
        if (R.c.back == B_GRID) {
            p = str_cat(b, "last match "); p = fmt_int(p, match_score); p = str_cat(p, " / "); fmt_int(p, match_pts * 255);
            g_text(x + 8, 48, 0, match_ok ? C_GREEN : C_RED, 16, b, ALIGN_L);
        }
    }
    ctl(1, x, 248, 208, 20, 0, "? help", C_GREEN);
}

void act_state(int k, int dir) { if (k == 1) help_open(H_BACKENDS); (void)dir; }
