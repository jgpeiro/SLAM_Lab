/*
 * pg_help.c - help: topic texts, word wrapping, the "Help" page and the help popup
 * SPDX-License-Identifier: MIT
 */
#include "ui.h"
#include "text.h"
#include "hw.h"

const char *const HELP_TITLE[NHELP] = {"", "About", "Controls", "SLAM", "The back-ends", "Exploration",
                                       "Matching", "The engine", "The worlds", "Metrics"};


#define HELP_LINES 10
int wrap(int id, int x, int y, int w, int first, int n, int draw);

/* word wrap of text id at width w: draws the lines first..first+n-1 (or only counts them, draw = 0) */
int wrap(int id, int x, int y, int w, int first, int n, int draw)
{
    char line[84];
    titer_t it;
    int len = 0, lw = 0, sp = -1, ln = 0;
    ti_init(&it, id);
    for (;;) {
        int c = ti_next(&it);
        int brk = c == 0 || c == '\n';
        int cw = brk ? 0 : g_char_w(c);
        if (brk || lw + cw > w || len >= 82) {
            int end = brk || sp < 0 ? len : sp;
            if (draw && ln >= first && ln < first + n) {
                char keep = line[end];
                line[end] = 0;
                g_text(x, y + (ln - first) * 15, 0, C_TEXT, 16, line, ALIGN_L);
                line[end] = keep;
            }
            ln++;
            if (c == 0 || (draw && ln >= first + n)) break;
            int rest = brk || sp < 0 ? 0 : len - sp - 1;
            for (int i = 0; i < rest; i++) line[i] = line[sp + 1 + i];
            len = rest;
            lw = 0;
            for (int i = 0; i < len; i++) lw += g_char_w(line[i]);
            sp = -1;
            if (brk || (c == ' ' && len == 0)) continue;
        }
        if (c == ' ') sp = len;
        line[len++] = (char)c;
        lw += cw;
    }
    return ln;
}

int help_pages(int topic)                      /* counted once per topic */
{
    static int last = -1, np;
    if (topic != last) {
        last = topic;
        np = (wrap(T_H_ABOUT + topic - 1, 0, 0, 340, 0, 0, 0) + HELP_LINES - 1) / HELP_LINES;
    }
    return np;
}

void draw_help_popup(void)
{
    char b[24], *p;
    g_rect(53, 34, 374, 226, 10, C_CARD, 16);
    g_frame(53, 34, 374, 226, 10, 1, C_GREEN, 16);
    g_text(67, 45, 0, C_GREEN, 16, HELP_TITLE[popup], ALIGN_L);
    int np = help_pages(popup);
    p = fmt_int(b, popup_pg + 1);
    p = str_cat(p, " / ");
    fmt_int(p, np);
    g_text(413, 45, 0, C_DIM, 16, b, ALIGN_R);
    g_rect(65, 64, 350, 1, 0, C_CARD_B, 16);
    wrap(T_H_ABOUT + popup - 1, 67, 70, 340, popup_pg * HELP_LINES, HELP_LINES, 1);
    g_text(240, 240, 0, C_FAINT, 16, np > 1 ? "Key2 or turn: next page    Key1 or press: close" : "Key1 or press: close", ALIGN_C);
}

static int topic = H_ABOUT, tpg;

void pg_help(void)
{
    char b[24], *p;
    for (int t = 1; t < NHELP; t++) {
        int y = 26 + (t - 1) * 24;
        int on = t == topic;
        g_rect(4, y, 118, 21, 5, on ? C_GREEN_D : C_CARD, 16);
        g_text(10, y + 3, 0, on ? C_TEXT : C_DIM, 16, HELP_TITLE[t], ALIGN_L);
    }
    reg(1, 4, 26 + (topic - 1) * 24, 118, 21, 5);
    card(128, 26, 349, 243);
    g_text(136, 30, 0, C_GREEN, 16, HELP_TITLE[topic], ALIGN_L);
    static int np_t = -1, np;
    if (np_t != topic) { np_t = topic; np = (wrap(T_H_ABOUT + topic - 1, 0, 0, 332, 0, 0, 0) + 12) / 13; }
    if (tpg >= np) tpg = 0;
    wrap(T_H_ABOUT + topic - 1, 136, 48, 332, tpg * 13, 13, 1);
    p = str_cat(b, "page ");
    p = fmt_int(p, tpg + 1);
    p = str_cat(p, "/");
    fmt_int(p, np);
    ctl(2, 404, 248, 68, 18, 0, b, np > 1 ? C_GREEN : C_DIM);
}

void act_help(int k, int dir)
{
    if (k == 1) { topic = (topic - 1 + dir + NHELP - 1) % (NHELP - 1) + 1; tpg = 0; }
    else if (k == 2) tpg += dir > 0 ? 1 : -1, tpg = tpg < 0 ? 0 : tpg;
}
