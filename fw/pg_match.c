/*
 * pg_match.c - page "Match": the correlative scan matcher at work on the current map. The distance field
 * around the robot (4 px per cell), the scan at the matched pose, the score profiles of the coarse window
 * (best score along x, y and theta), the covariance of Olson and the errors against the truth.
 * SPDX-License-Identifier: MIT
 */
#include "ui.h"
#include "hw.h"
#include "eng.h"

int scan_match(const pose_t *pred, pose_t *m);
extern float match_cov[9];
extern int match_score, match_pts, match_best_c;
static int auto_on = 1, valid, ok, last_step = -1, ox0, oy0, npt;
static pose_t pm, pp;
static uint16_t prx[13], pry[13], prt[9];
static int16_t ex[64], ey[64];
static uint32_t clk;

static void do_match(void)
{
    while (IO(IO_SLBUSY) & 1) { }
    pp = R.est;
    uint32_t c0 = job_clk[OP_MATCH] + job_clk[OP_LFIELD];
    ok = scan_match(&pp, &pm);
    clk = job_clk[OP_MATCH] + job_clk[OP_LFIELD] - c0;
    const uint16_t *sc = (const uint16_t *)SCR;            /* coarse scores [k][j][i] */
    for (int i = 0; i < 13; i++) prx[i] = pry[i] = 0;
    for (int k = 0; k < 9; k++) prt[k] = 0;
    for (int k = 0; k < 9; k++)
        for (int j = 0; j < 13; j++)
            for (int i = 0; i < 13; i++) {
                uint16_t s = sc[(k * 13 + j) * 13 + i];
                if (s > prx[i]) prx[i] = s;
                if (s > pry[j]) pry[j] = s;
                if (s > prt[k]) prt[k] = s;
            }
    /* the window: 64 x 48 cells around the robot */
    ox0 = clampi(iround(pp.x * CELLS_F) - 32, 0, GW - 64);
    oy0 = clampi(iround(pp.y * CELLS_F) + 24, 47, GH - 1);
    npt = 0;
    for (int b = 0; b < 128 && npt < 64; b += 2) {
        uint32_t s = scan_rd(b);
        if (!((s >> 16) & 1)) continue;
        float r = (float)(s & 0x7FFF) * (1.0f / 4096.0f), a = pm.t + (float)b * (PI_F / 64.0f);
        ex[npt] = (int16_t)(1000.0f * (pm.x + r * fcos(a)));
        ey[npt] = (int16_t)(1000.0f * (pm.y + r * fsin(a)));
        npt++;
    }
    valid = 1;
    last_step = R.step;
}

static void profile(int x, int y, const char *t, const uint16_t *v, int n, uint16_t col)
{
    plot_frame(x, y, 96, 52, t);
    int mx = 1;
    for (int i = 0; i < n; i++) if (v[i] > mx) mx = v[i];
    int bw = 88 / n;
    for (int i = 0; i < n; i++) {
        int h = v[i] * 34 / mx;
        g_rect(x + 4 + i * bw, y + 48 - h, bw - 1, h > 1 ? h : 1, 0, i == n / 2 ? C_TEXT : col, v[i] == mx ? 16 : 11);
    }
}

void pg_match(void)
{
    char b[40], *p;
    if ((auto_on && R.step != last_step && (T & 7) == 0) || !valid) do_match();
    map_palette(2);
    IO(IO_MAPCTL) = 2;
    g_rect(2, 24, 260, 196, 4, C_DARK, 16);
    map_window(4, 26, 4, ox0, oy0, 64, 48);
    for (int i = 0; i < npt; i++) mdot((float)ex[i] * 0.001f, (float)ey[i] * 0.001f, 3, C_YELLOW, 16);
    mrobot(&pp, C_FAINT, 12);
    mrobot(&pm, C_CYAN, 16);
    mrobot(&R.tru, C_ORANGE, 10);
    g_text(8, 224, 0, C_DIM, 16, "distance field, scan at the matched pose", ALIGN_L);

    int x = 268;
    profile(x, 26, "score / x", prx, 13, C_CYAN);
    profile(x + 108, 26, "score / y", pry, 13, C_CYAN);
    profile(x, 82, "score / theta", prt, 9, C_PURPLE);
    card(x + 108, 82, 100, 52);
    p = fmt_int(b, match_score); g_text(x + 158, 86, 0, C_TEXT, 16, b, ALIGN_C);
    p = str_cat(b, "of "); p = fmt_int(p, match_pts * 255); g_text(x + 158, 101, 0, C_DIM, 16, b, ALIGN_C);
    p = fmt_int(b, match_pts); str_cat(p, " points"); g_text(x + 158, 116, 0, C_DIM, 16, b, ALIGN_C);
    int y = 140;
    p = str_cat(b, "sd ");
    p = fmt_f(p, fsqrt(match_cov[0]) * 100.0f, 1); p = str_cat(p, " / ");
    p = fmt_f(p, fsqrt(match_cov[4]) * 100.0f, 1); p = str_cat(p, " cm, ");
    p = fmt_f(p, fsqrt(match_cov[8]) * 57.3f, 2); str_cat(p, " deg");
    g_text(x, y, 0, C_TEXT, 16, b, ALIGN_L); y += 15;
    float e1 = fsqrt(fsq(pm.x - R.tru.x) + fsq(pm.y - R.tru.y)) * 100.0f, e0 = fsqrt(fsq(pp.x - R.tru.x) + fsq(pp.y - R.tru.y)) * 100.0f;
    p = str_cat(b, "error "); p = fmt_f(p, e0, 1); p = str_cat(p, " -> "); p = fmt_f(p, e1, 1); str_cat(p, " cm");
    g_text(x, y, 0, ok ? C_GREEN : C_RED, 16, b, ALIGN_L); y += 15;
    p = str_cat(b, "engine "); p = fmt_k(p, clk); p = str_cat(p, " clk = "); p = fmt_f(p, (float)clk / 45000.0f, 2); str_cat(p, " ms");
    g_text(x, y, 0, C_DIM, 16, b, ALIGN_L); y += 15;
    ctl(1, x, 220, 100, 24, 0, "match now", C_GREEN);
    ctl(2, x + 108, 220, 100, 24, "AUTO", auto_on ? "on" : "off", C_TEXT);
    ctl(3, x, 248, 208, 20, 0, "? help", C_GREEN);
}

void act_match(int k, int dir)
{
    if (k == 1) do_match();
    if (k == 2) auto_on = !auto_on;
    if (k == 3) help_open(H_MATCH);
    (void)dir;
}
