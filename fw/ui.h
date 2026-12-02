/* ui.h - user interface: colours, pages, widgets, map view, run control.  SPDX-License-Identifier: MIT */
#pragma once
#include <stdint.h>
#include "gfx.h"
#include "run.h"

#define C_BG      RGB(9, 14, 20)
#define C_BAR     RGB(6, 10, 15)
#define C_CARD    RGB(17, 25, 34)
#define C_CARD_B  RGB(34, 48, 62)
#define C_GRID    RGB(30, 44, 60)
#define C_TEXT    RGB(226, 234, 240)
#define C_DIM     RGB(128, 146, 162)
#define C_FAINT   RGB(70, 86, 102)
#define C_TRACK   RGB(38, 52, 66)
#define C_GREEN   RGB(74, 222, 128)
#define C_GREEN_D RGB(20, 58, 40)
#define C_CYAN    RGB(56, 214, 236)
#define C_ORANGE  RGB(251, 146, 60)
#define C_YELLOW  RGB(250, 214, 60)
#define C_RED     RGB(248, 96, 96)
#define C_BLUE    RGB(80, 150, 255)
#define C_PURPLE  RGB(186, 140, 255)
#define C_PINK    RGB(244, 114, 182)
#define C_DARK    RGB(6, 10, 14)
#define C_WHITE   RGB(255, 255, 255)

enum { P_EXPLORE, P_MATCH, P_STATE, P_BENCH, P_ACCEL, P_HELP, NPAGES };

typedef struct {
    const char *name;
    uint8_t nitems, help;
    uint16_t repeat;                    /* items that repeat while a key is held (numbers) */
    uint16_t press;                     /* items that are buttons: the encoder push acts at once */
    void (*draw)(void);
    void (*act)(int k, int dir);
} page_t;

extern const page_t PAGES[NPAGES];
extern int T, page, fi, popup, popup_pg, enc_edit;
extern uint32_t keys_sw;                /* DIP switches of this frame */

void reg(int k, int x, int y, int w, int h, int r);
void card(int x, int y, int w, int h);
void title(int x, int y, const char *s);
void ctl(int k, int x, int y, int w, int h, const char *lab, const char *val, uint16_t vcol);
void hbar(int x, int y, int w, int h, int frac, uint16_t col);
void show_toast(const char *s);
void help_open(int topic);
int  clampi(int v, int lo, int hi);
int  wrapi(int v, int n);
char *fmt_k(char *p, uint32_t v);
char *fmt_f(char *p, float v, int dec);  /* fixed point text of a float */
void kv(int x, int y, const char *k, const char *v, uint16_t col);   /* label and value, one line */

/* run control (pg_explore.c) */
extern rcfg_t UC;                       /* the run configuration of the Explore page */
extern int run_on, speed, layer, show;  /* show: bit 0 truth, 1 scan, 2 ellipses, 3 particles, 4 path */
extern const char *const BACK_NAME[NBACK], *const POL_NAME[NPOL], *const WNAME[NWORLD];
void run_restart(void);
int  bg_work(void);
void run_tick(void);                     /* runs SLAM steps while the CPU waits for the frame */
extern uint32_t steps_per_s;

/* view.c: the map and things on it */
extern int mv_x, mv_y, mv_s, mv_cx0, mv_top, mv_w, mv_h;   /* map window: screen origin, pixels per cell, cells */
void map_window(int x, int y, int s, int cx0, int top, int w, int h);
void map_palette(int layer);
int  msx(float x);                      /* world (m) -> screen, 1/16 pixel */
int  msy(float y);
int  on_map(float x, float y);
void mdot(float x, float y, int r2, uint16_t col, int opa);
void mring(float x, float y, int r2, int t2, uint16_t col, int opa);
void mellipse(float x, float y, float sxx, float syy, uint16_t col, int opa);   /* 3 sigma, axis aligned */
void mrobot(const pose_t *p, uint16_t col, int opa);
void poly(const int16_t *xs, const int16_t *ys, int n, int th, uint16_t col, int opa);
void mtrace(const uint8_t (*tr)[2], int n, uint16_t col, int opa);
void plot_frame(int x, int y, int w, int h, const char *t);
void plot_line(int x, int y, int w, int h, const uint8_t *v, int n, int vmax, uint16_t col);   /* v: 0..vmax */

/* pages */
void pg_explore(void); void act_explore(int k, int dir);
void pg_match(void);   void act_match(int k, int dir);
void pg_state(void);   void act_state(int k, int dir);
void pg_bench(void);   void act_bench(int k, int dir);
void pg_accel(void);   void act_accel(int k, int dir);
void pg_help(void);    void act_help(int k, int dir);
void draw_help_popup(void);
int  help_pages(int topic);
int  bench_task(void);
extern int bench_on;

enum { H_NONE, H_ABOUT, H_CONTROLS, H_SLAM, H_BACKENDS, H_EXPLORE, H_MATCH, H_ENGINE, H_WORLDS, H_METRICS, NHELP };
extern const char *const HELP_TITLE[NHELP];

/* engine statistics (eng.c) */
extern uint32_t job_n[9], job_clk[9];
