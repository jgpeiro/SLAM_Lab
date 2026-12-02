/*
 * raster.c - C reference of the hardware renderer (rtl/gpu.v), bit for bit, with the MAP layer
 * SPDX-License-Identifier: MIT
 */
#include <stdint.h>
#include "raster.h"
#include "../fw/gpu.h"
#include "../fw/assets.h"
#include "assets_data.h"
#include "rec.h"

static inline int clamp16(int a) { return a < 0 ? 0 : (a > 16 ? 16 : a); }

static inline uint16_t blend(uint16_t d, uint16_t s, int a)
{
    if (a <= 0) return d;
    int dr = d >> 11, dg = (d >> 5) & 63, db = d & 31;
    int sr = s >> 11, sg = (s >> 5) & 63, sb = s & 31;
    int r = (dr * (16 - a) + sr * a + 8) >> 4;
    int g = (dg * (16 - a) + sg * a + 8) >> 4;
    int b = (db * (16 - a) + sb * a + 8) >> 4;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

/* coverage of a rounded shape of radius r at squared distance d2 (half-pixel units) */
static inline int cov(int r, int d2)
{
    int diff = (r + 1) * (r + 1) - d2;
    if (diff <= 0) return 0;
    long long v = ((long long)diff * rec_tab[r]) >> 12;
    return v > 16 ? 16 : (int)v;
}

static inline int a4to16(int a) { return a + (a >> 3); }

static inline int sx7(uint32_t v) { v &= 127; return (v & 64) ? (int)v - 128 : (int)v; }

int raster_line(const uint32_t *dl, const uint32_t *gd, const map_line_t *ml, const uint16_t *pal, uint16_t bg, int y,
                uint16_t *line)
{
    int cost = 0;
    for (int x = 0; x < SCR_W; x++) line[x] = bg;
    const uint8_t *gb = (const uint8_t *)gd;
    for (int i = 0; i < DL_CMDS; i++) {
        uint32_t w0 = dl[4 * i], w1 = dl[4 * i + 1], w2 = dl[4 * i + 2], w3 = dl[4 * i + 3];
        uint64_t p = ((uint64_t)w3 << 32) | w2;
        int op = w0 >> 28;
        cost += 1;
        if (op == OP_END) break;
        int y0 = (w0 >> 19) & 511, y1 = (w0 >> 10) & 511, x0 = (w0 >> 1) & 511;
        int x1 = w1 >> 23, opa = (w1 >> 18) & 31;
        uint16_t col = w1 & 0xFFFF;
        if (y < y0 || y > y1) continue;
        cost += GPU_COST_ACTIVE;
        int py = 2 * y + 1;
        if (op == OP_SHAPE || op == OP_ARC) {
            int cx, cy, ex, ey, r, t, big = 0, sxv = 0, syv = 0, exv = 0, eyv = 0;
            cx = p & 2047; cy = (p >> 11) & 1023;
            if (op == OP_SHAPE) {
                ex = (p >> 21) & 1023; ey = (p >> 31) & 1023; r = (p >> 41) & 255; t = (p >> 49) & 255;
            } else {
                ex = ey = 0; r = (p >> 21) & 127; t = (p >> 28) & 127; big = (p >> 35) & 1;
                sxv = sx7(p >> 36); syv = sx7(p >> 43); exv = sx7(p >> 50); eyv = sx7(p >> 57);
            }
            int ady = py - cy; if (ady < 0) ady = -ady;
            int dy = ady - ey; if (dy < 0) dy = 0; if (dy > 255) dy = 255;
            int dys = py - cy;
            for (int x = x0; x <= x1; x++) {
                cost++;
                int px = 2 * x + 1;
                int adx = px - cx; if (adx < 0) adx = -adx;
                int dx = adx - ex; if (dx < 0) dx = 0; if (dx > 255) dx = 255;
                int d2 = dx * dx + dy * dy;
                int a = cov(r, d2);
                if (t) { a -= cov(r - t, d2); if (a < 0) a = 0; }
                if (op == OP_ARC) {
                    int dxs = px - cx;
                    int c1 = sxv * dys - syv * dxs;
                    int c2 = dxs * eyv - dys * exv;
                    int in = big ? (c1 >= 0 || c2 >= 0) : (c1 >= 0 && c2 >= 0);
                    if (!in) a = 0;
                }
                a = (a * opa) >> 4;
                line[x] = blend(line[x], col, a);
            }
        } else if (op == OP_TEXT) {
            int addr = p & 4095, len = (p >> 12) & 127, font = (p >> 19) & 1;
            int H = font ? FONT_L_H : FONT_S_H, row = y - y0;
            if (row >= H) continue;
            int xc = x0;
            for (int k = 0; k < len && xc <= x1; k++) {
                int g = gb[(addr + k) & 4095];
                if (font) { if (g > 12) g = 0; } else if (g > 95) g = 0;
                int w = font_w[font ? 96 + g : g];
                cost += GPU_COST_CHAR;
                for (int c = 0; c < w; c++) {
                    int x = xc + c;
                    if (x > x1) break;
                    cost++;
                    int a4 = font ? 0 : 5 * font_s_bm[(g * FONT_S_H + row) * FONT_S_STRIDE + c];   /* no large font in this design */
                    int a = (a4to16(a4) * opa) >> 4;
                    line[x] = blend(line[x], col, a);
                }
                xc += w;
            }
        } else if (op == OP_ICON) {
            int idx = p & 31, row = y - y0;
            if (row >= 24) continue;
            for (int c = 0; c < 24; c++) {
                int x = x0 + c;
                if (x > x1) break;
                cost++;
                int a = 0 * (a4to16(icon_bm[(idx * 24 + row) * 24 + c]) * opa) >> 4;   /* no icon ROM in this design */
                line[x] = blend(line[x], col, a);
            }
        } else if (op == OP_SPAN) {
            int addr = p & 1023, fill = (p >> 10) & 1;
            int top = 16 * y, bot = top + 16;
            for (int x = x0; x <= x1; x++) {
                cost++;
                uint32_t w = gd[(addr + x - x0) & 1023];
                int lo = w & 0xFFFF, hi = fill ? 16 * (y1 + 1) : (int)(w >> 16);
                int a = (hi < bot ? hi : bot) - (lo > top ? lo : top);
                a = (clamp16(a) * opa) >> 4;
                line[x] = blend(line[x], col, a);
            }
        } else if (op == OP_MAP) {
            for (int x = x0; x <= x1; x++) {
                cost++;
                int c = (x - x0) / (ml->s ? ml->s : 1);
                if (!ml->on || c >= ml->w) continue;
                line[x] = blend(line[x], pal[ml->idx[c] & 15], opa);
            }
        }
    }
    return cost;
}

static int clsw(uint16_t w) { int L = (int)(w & 31) - ((w & 16) ? 32 : 0); return L <= -2 ? 1 : L >= 2 ? 2 : 0; }

/* display index of cell column c of grid row g (fw/gpu.h); rows outside the grid read as occupied */
void map_display_row(const uint16_t *grid, uint32_t map1, uint32_t mapctl, int g, uint8_t *out)
{
    int cx0 = map1 & 127, w = (map1 >> 14) & 255, mode = mapctl & 7;
#define CW(r, c) (((r) < 0 || (r) > 95) ? (uint16_t)2 : grid[(r) * 128 + ((cx0 + (c)) & 127)])
    for (int c = 0; c < w && c < 128; c++) {
        uint16_t b = CW(g, c);
        int cc = clsw(b), ca = clsw(CW(g + 1, c)), cn = clsw(CW(g - 1, c));
        int cl = c == 0 ? 2 : clsw(CW(g, c - 1)), cr = c + 1 >= w ? 2 : clsw(CW(g, c + 1));
        int L = (int)(b & 31) - ((b & 16) ? 32 : 0), T = (b >> 8) & 1, D = (b >> 5) & 7, idx;
        if (mode == 1) idx = cc == 2 ? (T ? 2 : 3) : cc == 1 ? (T ? 4 : 1) : 0;
        else if (mode == 2) idx = 8 + (D >> 1);
        else if (mode == 3) idx = (L < 0 ? -L : L) >> 2;
        else idx = (L + 16) >> 2;
        if ((mapctl & 16) && T && cc != 2) idx = 15;
        if ((mapctl & 8) && cc == 1 && (ca == 0 || cn == 0 || cl == 0 || cr == 0)) idx = 14;
        out[c] = (uint8_t)idx;
    }
#undef CW
}

/* grid row shown on screen line y, or -1000 outside the window */
int map_row_of_line(uint32_t map0, uint32_t map1, int y)
{
    int y0 = (map0 >> 9) & 511, s = (map0 >> 18) & 7, en = (map0 >> 21) & 1, top = (map1 >> 7) & 127, h = (map1 >> 22) & 127;
    if (!en || s == 0 || y < y0 || y >= y0 + h * s) return -1000;
    return top - (y - y0) / s;
}

int raster_frame(const uint32_t *dl, const uint32_t *gd, const uint16_t *grid, uint32_t map0, uint32_t map1,
                 uint32_t mapctl, const uint16_t *pal, uint16_t bg, uint16_t *fb)
{
    int worst = 0;
    for (int y = 0; y < SCR_H; y++) {
        map_line_t ml;
        int g = map_row_of_line(map0, map1, y);
        ml.on = g > -1000; ml.s = (map0 >> 18) & 7; ml.w = (map1 >> 14) & 255;
        if (ml.on) map_display_row(grid, map1, mapctl, g, ml.idx);
        int c = raster_line(dl, gd, &ml, pal, bg, y, fb + y * SCR_W);
        if (c > worst) worst = c;
    }
    return worst;
}
