/*
 * ui.c - SLAM Lab user interface: frame, page tabs, three keys and the rotary encoder, focus ring, widgets,
 * toast, number formatting. The pages are in pg_*.c. (Structure of Diffusion Policy Lab.)
 * SPDX-License-Identifier: MIT
 *
 *   Key1 click / hold     next control / next page
 *   Key2 click / hold     increase, next option, press a button / repeat (numbers)
 *   Key3 click / hold     decrease, previous option / repeat
 *   encoder turn          move the focus ring; in edit mode (orange ring) change the value
 *   encoder press / hold  edit or act / to the page tabs
 *   in a help popup:      Key2 or turn: next page, Key1 or press: close
 */
#include "ui.h"
#include "hw.h"

const page_t PAGES[NPAGES] = {
    {"Explore", 11, H_EXPLORE, 0x0020, 0x0600, pg_explore, act_explore},
    {"Match", 4, H_MATCH, 0x0000, 0x000A, pg_match, act_match},
    {"State", 2, H_BACKENDS, 0x0000, 0x0002, pg_state, act_state},
    {"Bench", 8, H_METRICS, 0x0000, 0x0060, pg_bench, act_bench},
    {"Accel", 3, H_ENGINE, 0x0000, 0x0006, pg_accel, act_accel},
    {"Help", 3, H_ABOUT, 0x0000, 0x0000, pg_help, act_help},
};

int T, page, fi, popup, popup_pg, enc_edit;
uint32_t keys_sw;
static int fade = 16, tab_x2;
static int ring[4], ring_t[4], ring_r, ring_set;
static char toast[44];
static int toast_t;
static int kcnt[3], klong[3], kprev;

#define LONG 30
#define REPEAT 5
#define ENC_STEPS 4                     /* quarter steps per detent */
static int enc_last = -1, enc_acc, enc_sw_prev, enc_sw_cnt, enc_sw_long;

int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
int wrapi(int v, int n) { return ((v % n) + n) % n; }
static int ease(int v, int target, int k)
{
    int d = target - v, s = d / k;
    if (!s && d) s = d > 0 ? 1 : -1;
    return v + s;
}

void show_toast(const char *s)
{
    int i = 0;
    for (; s[i] && i < 43; i++) toast[i] = s[i];
    toast[i] = 0;
    toast_t = 110;
}

void help_open(int topic) { popup = topic; popup_pg = 0; }

/* ---------------- widgets ---------------- */
void reg(int k, int x, int y, int w, int h, int r)
{
    if (k != fi || popup) return;
    ring_t[0] = (x - 3) * 16; ring_t[1] = (y - 3) * 16; ring_t[2] = (w + 6) * 16; ring_t[3] = (h + 6) * 16;
    ring_r = r + 3;
    ring_set = 1;
}

void card(int x, int y, int w, int h)
{
    g_rect(x, y, w, h, 6, C_CARD, 16);
    g_frame(x, y, w, h, 6, 1, C_CARD_B, 16);
}

void title(int x, int y, const char *s) { g_text(x, y, 0, C_DIM, 16, s, ALIGN_L); }

void ctl(int k, int x, int y, int w, int h, const char *lab, const char *val, uint16_t vcol)
{
    int f = k == fi && !popup;
    g_rect(x, y, w, h, 5, f ? C_GREEN_D : C_CARD, 16);
    g_frame(x, y, w, h, 5, 1, f ? C_GREEN : C_CARD_B, 16);
    if (lab) {
        g_text(x + 6, y + (h - 14) / 2, 0, C_DIM, 16, lab, ALIGN_L);
        g_text(x + w - 6, y + (h - 14) / 2, 0, vcol, 16, val, ALIGN_R);
    } else g_text(x + w / 2, y + (h - 14) / 2, 0, vcol, 16, val, ALIGN_C);
    reg(k, x, y, w, h, 5);
}

void hbar(int x, int y, int w, int h, int frac, uint16_t col)
{
    frac = clampi(frac, 0, 1024);
    g_rect(x, y, w, h, h / 2, C_TRACK, 16);
    int fw = (w * frac) >> 10;
    if (fw >= h) g_rect(x, y, fw, h, h / 2, col, 16);
}

void kv(int x, int y, const char *k, const char *v, uint16_t col)
{
    g_text(x, y, 0, C_DIM, 16, k, ALIGN_L);
    g_text(x + 96, y, 0, col, 16, v, ALIGN_R);
}

char *fmt_k(char *p, uint32_t v)
{
    if (v >= 1000000) { p = fmt_fix(p, (int)(v / 10000), 2); return str_cat(p, "M"); }
    if (v >= 10000) { p = fmt_fix(p, (int)(v / 100), 1); return str_cat(p, "k"); }
    return fmt_int(p, (int)v);
}

char *fmt_f(char *p, float v, int dec)
{
    float m = dec == 0 ? 1.0f : dec == 1 ? 10.0f : dec == 2 ? 100.0f : 1000.0f;
    return fmt_fix(p, iround(v * m), dec);
}

/* ---------------- top bar: title, page tabs, status ---------------- */
static const int TAB_X[NPAGES + 1] = {100, 160, 212, 260, 310, 360, 404};

static void draw_bar(void)
{
    char b[24], *p;
    g_rect(0, 0, SCR_W, 22, 0, C_BAR, 16);
    int pulse = 10 + ((isin(T * 12) * 6) >> 14);
    g_circle2(14, 22, 10, run_on || bench_on ? C_GREEN : C_FAINT, pulse);
    g_text(14, 4, 0, C_TEXT, 16, "SLAM Lab", ALIGN_L);
    tab_x2 = ease(tab_x2, 2 * TAB_X[page], 3);
    int w = TAB_X[page + 1] - TAB_X[page] - 4;
    g_rect(tab_x2 / 2 - 2, 2, w, 18, 6, C_GREEN_D, 16);
    for (int k = 0; k < NPAGES; k++)
        g_text(TAB_X[k], 4, 0, k == page ? C_TEXT : C_DIM, 16, PAGES[k].name, ALIGN_L);
    reg(0, TAB_X[page] - 2, 2, w, 18, 6);
    p = fmt_k(b, steps_per_s);
    str_cat(p, " steps/s");
    g_text(474, 4, 0, steps_per_s ? C_TEXT : C_DIM, 16, b, ALIGN_R);
}

/* ---------------- input ---------------- */
static void go_page(int p) { page = wrapi(p, NPAGES); fi = 0; fade = 0; }

static void act(int dir)
{
    if (fi == 0) { go_page(page + dir); return; }
    PAGES[page].act(fi, dir);
}

static int enc_detents(uint32_t e)
{
    int cnt = (int)(e & 0xFFFF);
    if (enc_last < 0) enc_last = cnt;
    int d = (int16_t)(cnt - enc_last), det = 0;
    enc_last = cnt;
    enc_acc += d;
    while (enc_acc >= ENC_STEPS) { det++; enc_acc -= ENC_STEPS; }
    while (enc_acc <= -ENC_STEPS) { det--; enc_acc += ENC_STEPS; }
    if (((e >> 17) & 3) == 3) {                  /* at rest in a detent: round */
        if (2 * enc_acc >= ENC_STEPS) det++;
        else if (2 * enc_acc <= -ENC_STEPS) det--;
        enc_acc = 0;
    }
    return det;
}

static void encoder(int df)
{
    uint32_t e = IO(IO_ENC);
    int det = enc_detents(e), sw = (e >> 16) & 1, click = 0, hold = 0;
    if (sw) {
        int before = enc_sw_cnt;
        enc_sw_cnt += df;
        if (before < LONG && enc_sw_cnt >= LONG) { enc_sw_long = 1; hold = 1; }
    } else if (enc_sw_prev) {
        if (!enc_sw_long) click = 1;
        enc_sw_cnt = 0; enc_sw_long = 0;
    }
    enc_sw_prev = sw;
    if (popup) {
        int n = help_pages(popup);
        popup_pg = wrapi(popup_pg + det, n);
        if (click || hold) popup = 0;
        enc_edit = 0;
        return;
    }
    if (hold) { fi = 0; enc_edit = 1; show_toast("Turn to choose a page, press to use it"); return; }
    if (click) {
        if (enc_edit) enc_edit = 0;
        else if ((PAGES[page].press >> fi) & 1) PAGES[page].act(fi, +1);
        else enc_edit = 1;
    }
    if (!det) return;
    int n = det > 0 ? det : -det, dir = det > 0 ? 1 : -1;
    if (!enc_edit) { fi = wrapi(fi + det, PAGES[page].nitems); return; }
    int pg = page;
    for (int i = 0; i < n && i < 40; i++) {
        act(dir);
        if (page != pg || popup) { if (page != pg) fi = 0; break; }
    }
}

static void input(int btn, int df)
{
    if (btn) enc_edit = 0;
    if (popup) {
        if (!(btn & 1) && (kprev & 1)) popup = 0;
        if (!(btn & 2) && (kprev & 2)) popup_pg = (popup_pg + 1) % help_pages(popup);
        kprev = btn;
        for (int k = 0; k < 3; k++) kcnt[k] = klong[k] = 0;
        if (popup) encoder(df);
        return;
    }
    for (int k = 0; k < 3; k++) {
        int on = (btn >> k) & 1, was = (kprev >> k) & 1;
        if (on) {
            int before = kcnt[k];
            kcnt[k] += df;
            if (before < LONG && kcnt[k] >= LONG) {
                klong[k] = 1;
                if (k == 0) go_page(page + 1);
                else act(k == 1 ? 1 : -1);
            } else if (klong[k] && k && ((PAGES[page].repeat >> fi) & 1) && (kcnt[k] - LONG) / REPEAT != (before - LONG) / REPEAT)
                act(k == 1 ? 1 : -1);
        } else if (was) {
            if (!klong[k]) {
                if (k == 0) fi = (fi + 1) % PAGES[page].nitems;
                else act(k == 1 ? 1 : -1);
            }
            kcnt[k] = 0; klong[k] = 0;
        }
    }
    kprev = btn;
    encoder(df);
}

void ui_init(void)
{
    ring[0] = 96 * 16; ring[1] = 0; ring[2] = 60 * 16; ring[3] = 24 * 16;
    tab_x2 = 2 * TAB_X[0];
    run_restart();
    help_open(H_ABOUT);
}

void ui_frame(int bank, int btn, int df)
{
    T += df;
    input(btn, df);
    run_tick();
    if (fade < 16) fade += 2 * df;
    if (fade > 16) fade = 16;
    if (toast_t > 0) toast_t -= df;
    g_begin(bank);
    IO(IO_BG) = C_BG;
    IO(IO_MAP0) = 0;                             /* the pages that show the map set the window */
    ring_set = 0;
    draw_bar();
    g_opa = popup ? 0 : fade;
    PAGES[page].draw();
    g_opa = 16;
    if (popup) draw_help_popup();
    if (ring_set)
        for (int k = 0; k < 4; k++) ring[k] = ease(ring[k], ring_t[k], 3);
    if (!popup) {
        int pulse = 12 + ((isin(T * 14) * 4) >> 14);
        g_outline2(ring[0] / 8 + ring[2] / 16, ring[1] / 8 + ring[3] / 16, ring[2] / 16, ring[3] / 16, 2 * ring_r,
                   enc_edit ? 5 : 3, enc_edit ? C_ORANGE : C_GREEN, enc_edit ? 16 : pulse);
    }
    if (toast_t > 0) {
        int in = toast_t > 95 ? (110 - toast_t) : toast_t < 15 ? toast_t : 15;
        int w = g_text_w(0, toast) + 24, y = 246 + (15 - in);
        g_rect(240 - w / 2, y, w, 20, 10, C_DARK, in);
        g_frame(240 - w / 2, y, w, 20, 10, 1, C_GREEN, in);
        g_text(240, y + 3, 0, C_TEXT, in, toast, ALIGN_C);
    }
    g_end();
}
