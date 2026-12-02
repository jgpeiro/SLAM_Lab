/*
 * view.c - the map window (MAP layer of the renderer) and what is drawn over it: robots, ellipses,
 * trajectories (polylines made of SPAN commands), small plots.   SPDX-License-Identifier: MIT
 */
#include "ui.h"
#include "hw.h"

int mv_x, mv_y, mv_s, mv_cx0, mv_top, mv_w, mv_h;

void map_window(int x, int y, int s, int cx0, int top, int w, int h)
{
    mv_x = x; mv_y = y; mv_s = s; mv_cx0 = cx0; mv_top = top; mv_w = w; mv_h = h;
    IO(IO_MAP0) = (uint32_t)x | ((uint32_t)y << 9) | ((uint32_t)s << 18) | (1u << 21);
    IO(IO_MAP1) = (uint32_t)cx0 | ((uint32_t)top << 7) | ((uint32_t)w << 14) | ((uint32_t)h << 22);
    g_map(x, y, w * s, h * s, 16);
}

/* palettes of the four layers: 0 occupancy (index (L + 16) / 4), 1 error, 2 distance (8..11), 3 entropy;
   14 frontier, 15 truth not mapped */
static const uint16_t PAL_OCC[8] = {RGB(214, 224, 232), RGB(200, 212, 222), RGB(186, 198, 210), RGB(150, 164, 178),
                                    RGB(44, 58, 72), RGB(30, 38, 48), RGB(16, 20, 28), RGB(4, 6, 10)};
static const uint16_t PAL_ERR[5] = {RGB(44, 58, 72), RGB(200, 212, 222), RGB(20, 28, 40), RGB(248, 96, 96), RGB(251, 146, 60)};
static const uint16_t PAL_DST[4] = {RGB(220, 38, 80), RGB(170, 60, 150), RGB(90, 80, 170), RGB(30, 50, 90)};
static const uint16_t PAL_ENT[5] = {RGB(250, 214, 60), RGB(200, 150, 50), RGB(120, 90, 50), RGB(50, 50, 50), RGB(20, 24, 30)};

void map_palette(int layer)
{
    for (int i = 0; i < 16; i++) {
        uint16_t c = C_BG;
        if (layer == 0 && i < 8) c = PAL_OCC[i];
        if (layer == 1 && i < 5) c = PAL_ERR[i];
        if (layer == 2 && i >= 8 && i < 12) c = PAL_DST[i - 8];
        if (layer == 3 && i < 5) c = PAL_ENT[i];
        if (i == 14) c = C_GREEN;
        if (i == 15) c = RGB(150, 60, 90);
        PAL(i, c);
    }
}

int msx(float x) { return mv_x * 16 + (int)((x * CELLS_F - (float)mv_cx0) * (float)(16 * mv_s)); }
int msy(float y) { return mv_y * 16 + (int)(((float)(mv_top + 1) - y * CELLS_F) * (float)(16 * mv_s)); }

int on_map(float x, float y)
{
    int sx = msx(x) >> 4, sy = msy(y) >> 4;
    return sx >= mv_x && sx < mv_x + mv_w * mv_s && sy >= mv_y && sy < mv_y + mv_h * mv_s;
}

void mdot(float x, float y, int r2, uint16_t col, int opa)
{
    if (on_map(x, y)) g_circle2(msx(x) >> 3, msy(y) >> 3, r2, col, opa);
}

void mring(float x, float y, int r2, int t2, uint16_t col, int opa)
{
    if (on_map(x, y)) g_outline2(msx(x) >> 3, msy(y) >> 3, r2, r2, r2, t2, col, opa);
}

void mellipse(float x, float y, float sxx, float syy, uint16_t col, int opa)
{
    if (!on_map(x, y)) return;
    int hw = clampi(iround(3.0f * fsqrt(sxx) * CELLS_F * (float)(2 * mv_s)), 2, 120);
    int hh = clampi(iround(3.0f * fsqrt(syy) * CELLS_F * (float)(2 * mv_s)), 2, 120);
    int r = hw < hh ? hw : hh;
    g_outline2(msx(x) >> 3, msy(y) >> 3, hw, hh, r, 2, col, opa);
}

void mrobot(const pose_t *p, uint16_t col, int opa)
{
    float r = 0.12f;
    mdot(p->x, p->y, iround(r * CELLS_F * (float)(2 * mv_s)), col, opa);
    mdot(p->x + r * fcos(p->t), p->y + r * fsin(p->t), 3, C_WHITE, opa);
}

/* polyline through n points (1/16 pixel) of thickness th (1/16 px, each side), clipped to the map window:
   split into runs that go one way in x; each run is one SPAN command with the covered rows of every column */
void poly(const int16_t *xs, const int16_t *ys, int n, int th, uint16_t col, int opa)
{
    int i = 0, X0 = mv_x, X1 = mv_x + mv_w * mv_s - 1, Y0 = mv_y, Y1 = mv_y + mv_h * mv_s - 1;
    while (i < n - 1) {
        int dir = 0, j = i;
        while (j < n - 1) {
            int d = xs[j + 1] - xs[j], sd = d > 0 ? 1 : d < 0 ? -1 : 0;
            if (dir && sd && sd != dir) break;
            if (sd) dir = sd;
            j++;
        }
        int xa = xs[i] < xs[j] ? xs[i] : xs[j], xb = xs[i] < xs[j] ? xs[j] : xs[i];
        int c0 = xa >> 4, c1 = xb >> 4;
        if (c0 < X0) c0 = X0;
        if (c1 > X1) c1 = X1;
        volatile uint32_t *w;
        int nc = c1 - c0 + 1, a = nc > 0 ? g_words(nc, &w) : -1;
        if (a >= 0) {
            int ns = j - i, k0 = 0;
            for (int c = c0; c <= c1; c++) {
                int t = 0x7FFF, b = -1, xl = c * 16, xr = c * 16 + 16;
                for (int s = k0; s < ns; s++) {
                    int p = dir < 0 ? j - 1 - s : i + s;
                    int x0 = xs[p], y0 = ys[p], x1 = xs[p + 1], y1 = ys[p + 1];
                    if (x0 > x1) { int q = x0; x0 = x1; x1 = q; q = y0; y0 = y1; y1 = q; }
                    if (x1 < xl) { if (s == k0) k0++; continue; }
                    if (x0 >= xr && s > k0) break;
                    int ca = xl < x0 ? x0 : xl, cb = xr > x1 ? x1 : xr, dx = x1 - x0;
                    int ya = dx ? y0 + (y1 - y0) * (ca - x0) / dx : y0;
                    int yb = dx ? y0 + (y1 - y0) * (cb - x0) / dx : y1;
                    if (ya > yb) { int q = ya; ya = yb; yb = q; }
                    if (ya < t) t = ya;
                    if (yb > b) b = yb;
                }
                if (b < 0) { t = 0; b = 0; }
                t -= th; b += th;
                if (t < Y0 * 16) t = Y0 * 16;
                if (b > (Y1 + 1) * 16) b = (Y1 + 1) * 16;
                if (b < t) b = t;
                w[c - c0] = (uint32_t)t | (uint32_t)b << 16;
            }
            g_span_at(a, c0, c1, Y0, Y1, 0, col, opa);
        }
        i = j;
    }
}

/* a trace in half cells (run_t) as breadcrumbs: at most 32 dots (polylines would need too much gdata) */
void mtrace(const uint8_t (*tr)[2], int n, uint16_t col, int opa)
{
    int step = n > 32 ? (n + 31) / 32 : 1;
    for (int i = n - 1; i >= 0; i -= step) {
        int x = mv_x * 16 + (tr[i][0] - 2 * mv_cx0) * 8 * mv_s, y = mv_y * 16 + (2 * (mv_top + 1) - tr[i][1]) * 8 * mv_s;
        if (x >= mv_x * 16 && y >= mv_y * 16 && x < (mv_x + mv_w * mv_s) * 16 && y < (mv_y + mv_h * mv_s) * 16)
            g_circle2(x >> 3, y >> 3, 3, col, opa);
    }
}

void plot_frame(int x, int y, int w, int h, const char *t)
{
    g_rect(x, y, w, h, 4, C_DARK, 16);
    g_rect(x + 2, y + h / 2, w - 4, 1, 0, C_GRID, 8);
    if (t) g_text(x + 4, y + 1, 0, C_FAINT, 16, t, ALIGN_L);
}

/* curve of n values 0..vmax across w pixels: one SPAN command (column from the previous value) */
void plot_line(int x, int y, int w, int h, const uint8_t *v, int n, int vmax, uint16_t col)
{
    if (n < 2 || vmax <= 0) return;
    volatile uint32_t *p;
    int a = g_words(w, &p);
    if (a < 0) return;
    int prev = -1;
    for (int c = 0; c < w; c++) {
        int i = c * (n - 1) / (w - 1);
        int yy = (y + h - 2) * 16 - clampi(v[i], 0, vmax) * (h - 4) * 16 / vmax;
        if (prev < 0) prev = yy;
        int t = prev < yy ? prev : yy, b = prev < yy ? yy : prev;
        p[c] = (uint32_t)(t - 8) | (uint32_t)(b + 8) << 16;
        prev = yy;
    }
    g_span_at(a, x, x + w - 1, y, y + h - 1, 0, col, 16);
}
