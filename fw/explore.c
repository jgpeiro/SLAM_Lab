/*
 * explore.c - active SLAM: frontier clusters and revisit places as candidates, BFS on a coarse grid
 * (64 x 48 cells of 2 x 2 map cells, traversable = all four free with clearance D >= 4), information gain
 * (GAIN job), the utilities of P1, P2, P3, the stop rule, and pure-pursuit driving.
 * SPDX-License-Identifier: MIT
 */
#include "run.h"
#include "eng.h"

#define CWD 64
#define CHT 48
#define TAU_D 4e-4f                       /* D-opt threshold of the loop-closing mode of P3 */
#define LAMBDA 1.0f                       /* travel cost, 1/m */

int plan_n, plan_goal, plan_mode, path_n;
uint8_t plan_cx[32], plan_cy[32], plan_kind[32];
uint16_t plan_ig[32], plan_d[32];         /* gain in bits, path length in cm */
uint8_t path_x[64], path_y[64];
static int path_i, cooldown, backup, ncol;
static uint8_t blk[8][3];                 /* places of safety stops (coarse x, y, steps left): not traversable */
static uint8_t gone[8][3];                /* frontier goals reached whose frontier stayed: skipped for a while */
int plan_clk;                             /* clocks of the last planning */

/* scratch: coarse map (bit 7 traversable, bit 6 frontier, bit 5 visited, bits 3..0 parent / frontier count),
   BFS queue of 256 cells in the VRAM */
static uint8_t *const cm = (uint8_t *)SCR;
#define QU(i) VRAM[768 + (i)]                     /* BFS / cluster queue: the 256 words of the VRAM scratch */
static const int8_t DX8[8] = {1, 1, 0, -1, -1, -1, 0, 1}, DY8[8] = {0, 1, 1, 1, 0, -1, -1, -1};

void plan_reset(void) { plan_n = 0; plan_goal = -1; plan_mode = 0; path_n = 0; path_i = 0; cooldown = 0; backup = 0; ncol = 0;
    for (int i = 0; i < 8; i++) blk[i][2] = gone[i][2] = 0; }

/* coarse map: traversable cells; frontier cells = mostly free cells (3 of 4) next to an unknown coarse cell
   (all 4 unknown), 8-neighbourhood. The frontier list of STATS is not used here: in open spaces it has
   thousands of cells (gaps between the beams) and lists only the first 512 in raster order. */
static void coarse_map(void)
{
    int rx = clampf_i(R.est.x * 8.0f, 0, CWD - 1), ry = clampf_i(R.est.y * 8.0f, 0, CHT - 1);
    for (int Y = 0; Y < CHT; Y++)
        for (int X = 0; X < CWD; X++) {
            int i = 2 * Y * GW + 2 * X, ok = 1, nf = 0, nu = 0;
            uint32_t c[4] = {GRID[i], GRID[i + 1], GRID[i + GW], GRID[i + GW + 1]};
            for (int k = 0; k < 4; k++) {
                int L = CELL_L(c[k]);
                if (L > -2 || CELL_D(c[k]) < 6) ok = 0;
                nf += L <= -2; nu += L > -2 && L < 2;
            }
            int near = X - rx <= 2 && rx - X <= 2 && Y - ry <= 2 && ry - Y <= 2;
            if (near && nf == 4) ok = 1;                    /* the robot may leave a tight spot */
            cm[Y * CWD + X] = (uint8_t)((ok ? 0x80 : 0) | (nf >= 3 ? 0x08 : 0) | (nu == 4 ? 0x10 : 0));
        }
    for (int Y = 0; Y < CHT; Y++)
        for (int X = 0; X < CWD; X++) {
            uint8_t *p = &cm[Y * CWD + X];
            if (!(*p & 0x08)) continue;
            for (int d = 0; d < 8; d++) {
                int x = X + DX8[d], y = Y + DY8[d];
                if (x >= 0 && y >= 0 && x < CWD && y < CHT && (cm[y * CWD + x] & 0x10)) { *p |= 0x40; break; }
            }
        }
    for (int s = 0; s < CWD * CHT; s++) cm[s] = (uint8_t)((cm[s] & 0xC0) | ((cm[s] & 0x40) ? 4 : 0));
    for (int i = 0; i < 8; i++)
        if (blk[i][2])
            for (int y = blk[i][1] - 1; y <= blk[i][1] + 1; y++)
                for (int x = blk[i][0] - 1; x <= blk[i][0] + 1; x++)
                    if (x >= 0 && y >= 0 && x < CWD && y < CHT) cm[y * CWD + x] &= 0x7F;
}

static int inb(int X, int Y) { return X >= 0 && Y >= 0 && X < CWD && Y < CHT; }

/* 8-connected clusters of frontier cells; candidates at the frontier cell nearest to the centroid, moved
   to the nearest traversable cell within 3 */
static void clusters(void)
{
    plan_n = 0;
    for (int s = 0; s < CWD * CHT && plan_n < 32; s++) {
        if ((cm[s] & 0x60) != 0x40) continue;
        int h = 0, t = 0, cnt = 0, sx = 0, sy = 0;
        cm[s] |= 0x20; QU(t++) = (uint32_t)s;
        while (h < t) {
            int c = (int)QU(h++), X = c % CWD, Y = c / CWD, k = cm[c] & 7;
            cnt += k; sx += X * k; sy += Y * k;
            for (int d = 0; d < 8; d++) {
                int x = X + DX8[d], y = Y + DY8[d];
                if (!inb(x, y) || t >= 256) continue;
                int n = y * CWD + x;
                if ((cm[n] & 0x60) == 0x40) { cm[n] |= 0x20; QU(t++) = (uint32_t)n; }
            }
        }
        if (cnt < 8) continue;
        int mx = (sx + cnt / 2) / cnt, my = (sy + cnt / 2) / cnt, bd = 1 << 30, bc = s;
        for (int i = 0; i < t; i++) {
            int c = (int)QU(i), dx = c % CWD - mx, dy = c / CWD - my;
            if (dx * dx + dy * dy < bd) { bd = dx * dx + dy * dy; bc = c; }
        }
        int gx = bc % CWD, gy = bc / CWD, found = 0;
        for (int r = 0; r <= 3 && !found; r++)
            for (int dy = -r; dy <= r && !found; dy++)
                for (int dx = -r; dx <= r && !found; dx++) {
                    if (dx != -r && dx != r && dy != -r && dy != r) continue;
                    if (inb(gx + dx, gy + dy) && (cm[(gy + dy) * CWD + gx + dx] & 0x80)) { gx += dx; gy += dy; found = 1; }
                }
        for (int g = 0; g < 8 && found; g++) {
            int dx = gx - gone[g][0], dy = gy - gone[g][1];
            if (gone[g][2] && dx <= 2 && dx >= -2 && dy <= 2 && dy >= -2) found = 0;
        }
        if (!found) continue;
        plan_cx[plan_n] = (uint8_t)gx; plan_cy[plan_n] = (uint8_t)gy; plan_kind[plan_n] = 0; plan_ig[plan_n] = (uint16_t)cnt;
        plan_n++;
    }
    for (int s = 0; s < CWD * CHT; s++) cm[s] &= 0xC0;
}

/* revisit places for the loop-closing mode: old trace points (at least 200 steps old), every 8th */
static void revisits(void)
{
    plan_n = 0;
    for (int t = 0; t + 20 < R.ntr && plan_n < 32; t += 4) {
        int X = R.tre[t][0] >> 2, Y = R.tre[t][1] >> 2;
        if (!inb(X, Y) || !(cm[Y * CWD + X] & 0x80) || R.trd[t] >= dopt_q(R.dopt)) continue;
        plan_cx[plan_n] = (uint8_t)X; plan_cy[plan_n] = (uint8_t)Y; plan_kind[plan_n] = 1; plan_ig[plan_n] = R.trd[t];
        plan_n++;
    }
}

/* BFS from the robot over traversable cells; parents in bits 3..0 (direction + 1) */
static void bfs(void)
{
    int X = clampf_i(R.est.x * 8.0f, 0, CWD - 1), Y = clampf_i(R.est.y * 8.0f, 0, CHT - 1);
    int h = 0, t = 0, s = Y * CWD + X;
    cm[s] = (uint8_t)((cm[s] & 0xC0) | 0x20 | 9);
    QU(t++) = (uint32_t)s;
    while (h != t) {
        int c = (int)QU(h); h = (h + 1) & 255;
        int cx = c % CWD, cy = c / CWD;
        for (int d = 0; d < 8; d++) {
            int x = cx + DX8[d], y = cy + DY8[d];
            if (!inb(x, y)) continue;
            int n = y * CWD + x;
            if ((cm[n] & 0xA0) != 0x80) continue;
            if (d & 1) {                             /* diagonal: both side cells traversable */
                if (!(cm[cy * CWD + x] & 0x80) || !(cm[y * CWD + cx] & 0x80)) continue;
            }
            if (((t + 1) & 255) == h) continue;      /* queue full */
            cm[n] = (uint8_t)((cm[n] & 0xC0) | 0x20 | (((d + 4) & 7) + 1));   /* direction back to the parent */
            QU(t) = (uint32_t)n; t = (t + 1) & 255;
        }
    }
}

/* path length from the robot in cm (-1 if not reached); with store, the first 64 cells of the path from the
   robot are copied to path_x/y (the parents lead from the goal back to the robot: a second walk fills them) */
static int walk(int X, int Y, int store)
{
    int c = Y * CWD + X, n = 0, len = 0;
    if (!(cm[c] & 0x20)) return -1;
    while ((cm[c] & 15) != 9 && n < 400) {
        int d = (cm[c] & 15) - 1;
        n++;
        len += (d & 1) ? 1768 : 1250;               /* 0.125 m or 0.177 m, in 1/100 mm */
        c = (c / CWD + DY8[d]) * CWD + c % CWD + DX8[d];
    }
    if (store) {
        int m = n > 64 ? 64 : n, i = n;
        c = Y * CWD + X;
        while (i > 0) {
            i--;
            if (i < m) { path_x[i] = (uint8_t)(c % CWD); path_y[i] = (uint8_t)(c / CWD); }
            int d = (cm[c] & 15) - 1;
            c = (c / CWD + DY8[d]) * CWD + c % CWD + DX8[d];
        }
        path_n = m; path_i = 0;
    }
    return len / 100;
}

int plan_step(void)
{
    uint32_t c0 = CPU_CLOCKS();
    if (R.c.back != B_GRID && R.c.back != B_GRAPH) eng_run(OP_LFIELD);   /* clearance for the coarse map */
    coarse_map();
    if (R.c.pol == P_UNC) {
        if (cooldown > 0) cooldown--;
        if (!plan_mode && R.dopt > TAU_D && !cooldown) plan_mode = 1;
        if (plan_mode && R.dopt < 0.5f * TAU_D) plan_mode = 0;
    } else plan_mode = 0;
    if (plan_mode) revisits(); else clusters();
    if (plan_mode && !plan_n) { plan_mode = 0; cooldown = 20; clusters(); }
    bfs();
    int k = 0;
    for (int i = 0; i < plan_n; i++) {
        int d = walk(plan_cx[i], plan_cy[i], 0);
        if (d < 0) continue;
        plan_cx[k] = plan_cx[i]; plan_cy[k] = plan_cy[i]; plan_kind[k] = plan_kind[i]; plan_ig[k] = plan_ig[i];
        plan_d[k++] = (uint16_t)d;
    }
    plan_n = k;
    plan_goal = -1;
    path_n = 0;
    if (!plan_n && plan_mode) { plan_mode = 0; cooldown = 20; return plan_step(); }
    if (!plan_n) { plan_clk = (int)(CPU_CLOCKS() - c0); return 0; }
    /* information gain of the frontier candidates (P2, P3) */
    if (R.c.pol != P_NEAR && !plan_mode) {
        for (int i = 0; i < plan_n; i++) VRAM[768 + i] = ((uint32_t)(2 * plan_cy[i] + 1) << 16) | (uint32_t)(2 * plan_cx[i] + 1);
        eng_beams(32, 0, 32);
        SL_WR(SL_VPTR, 768);
        SL_WR(SL_NLIST, (uint32_t)plan_n);
        eng_run(OP_GAIN);
        for (int i = 0; i < plan_n; i++) { uint32_t g = VRAM[768 + plan_n + i] >> 7; plan_ig[i] = (uint16_t)(g > 65535 ? 65535 : g); }
    }
    float bu = -1e30f;
    int any = 0;
    float Q0 = 0.0025f, Q2 = 0.0009f;
    for (int i = 0; i < plan_n; i++) {
        float d = (float)plan_d[i] * 0.01f, u;
        if (plan_mode) {                                  /* expected uncertainty reduction per metre */
            u = (R.dopt - dopt_f(plan_ig[i])) / (d + 1.0f);
            any = 1;
        } else {
            if (R.c.pol == P_NEAR) { u = -d; any = 1; }
            else {
                if (plan_ig[i] > 40) any = 1;
                u = (float)plan_ig[i] * fexp(-LAMBDA * d);
                if (R.c.pol == P_UNC) {
                    float P[9];
                    for (int n = 0; n < 9; n++) P[n] = R.P[n];
                    P[0] += d * Q0; P[4] += d * Q0; P[8] += d * Q2;
                    u = u / (1.0f + cov_dopt(P) * (1.0f / TAU_D));
                }
            }
        }
        if (u > bu) { bu = u; plan_goal = i; }
    }
    if (!any) { plan_goal = -1; plan_clk = (int)(CPU_CLOCKS() - c0); return 0; }
    walk(plan_cx[plan_goal], plan_cy[plan_goal], 1);
    if (path_n == 0) { path_x[0] = plan_cx[plan_goal]; path_y[0] = plan_cy[plan_goal]; path_n = 1; }
    plan_clk = (int)(CPU_CLOCKS() - c0);
    return 1;
}

void drive(float *v, float *w)
{
    *v = 0.0f; *w = 0.0f;
    for (int i = 0; i < 8; i++) { if (blk[i][2]) blk[i][2]--; if (gone[i][2]) gone[i][2]--; }
    if (R.collisions != ncol) {                         /* safety stop: remember the place, back off, plan again */
        ncol = R.collisions; backup = 2; path_n = 0;
        int k = 0;
        for (int i = 1; i < 8; i++) if (blk[i][2] < blk[k][2]) k = i;
        blk[k][0] = (uint8_t)clampf_i((R.est.x + 0.2f * fcos(R.est.t)) * 8.0f, 0, CWD - 1);
        blk[k][1] = (uint8_t)clampf_i((R.est.y + 0.2f * fsin(R.est.t)) * 8.0f, 0, CHT - 1);
        blk[k][2] = 200;
    }
    if (backup) { backup--; *v = -0.1f; return; }       /* after a safety stop: back off */
    if (!path_n) return;
    float x = R.est.x, y = R.est.y;
    /* skip the path points that are close; the target is the first one beyond the look-ahead */
    int i = path_i;
    float tx = 0.0f, ty = 0.0f;
    for (; i < path_n; i++) {
        tx = ((float)path_x[i] + 0.5f) * 0.125f; ty = ((float)path_y[i] + 0.5f) * 0.125f;
        float dx = tx - x, dy = ty - y;
        if (dx * dx + dy * dy > 0.09f) break;
        path_i = i;
    }
    if (i >= path_n) {                                   /* within the look-ahead of the goal */
        float dx = tx - x, dy = ty - y;
        if (dx * dx + dy * dy < 0.04f) {
            path_n = 0;
            if (plan_mode && plan_goal >= 0 && plan_kind[plan_goal]) { plan_mode = 0; cooldown = 20; }
            else if (plan_goal >= 0) {                  /* frontier goal reached: do not choose it again soon */
                int k = 0;
                for (int g = 1; g < 8; g++) if (gone[g][2] < gone[k][2]) k = g;
                gone[k][0] = plan_cx[plan_goal]; gone[k][1] = plan_cy[plan_goal]; gone[k][2] = 250;
            }
            return;
        }
    }
    float a = fwrap(fatan2(ty - y, tx - x) - R.est.t);
    if (fabsf_(a) > 0.8f) { *w = a > 0.0f ? 1.2f : -1.2f; return; }
    float vv = 0.3f - 0.2f * fabsf_(a);
    float ww = 2.0f * vv * fsin(a) / 0.3f;
    if (ww > 1.2f) ww = 1.2f;
    if (ww < -1.2f) ww = -1.2f;
    *v = vv; *w = ww;
}
