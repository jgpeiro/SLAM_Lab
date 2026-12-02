/*
 * slam_model.c - C model of the SLAM engine (rtl/slam*.v): the same results bit for bit, register by
 * register. Used by the PC build of the firmware (through sl_rd / sl_wr, host_grid, host_vram) and by
 * tb_slam as the reference. CYCLES is an estimate from the cycle formulas of the RTL units.
 * SPDX-License-Identifier: MIT
 */
#include <stdint.h>
#include <string.h>
#include "slam_model.h"
#include "../fw/slam.h"
#include "../fw/sintab.h"
#include "../fw/fp.h"

uint32_t host_vram[VRAM_WORDS];
uint16_t host_grid[NCELL];

static uint32_t R[0x88 / 4];        /* registers 0x000..0x084 */
static uint32_t SCAN[128], SLICE[32];
static uint32_t busy_acc, jobs, last_op, cycles;

#define REG(a) R[(a) >> 2]
#define INF 0x3FFFFFF

static int sx(uint32_t v, int bits) { v &= (1u << bits) - 1; return (v >> (bits - 1)) ? (int)v - (1 << bits) : (int)v; }
static int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }
static int asr(int64_t v, int s) { return (int)(v >> s); }       /* arithmetic shift (floor) */

static uint32_t rng_step(uint32_t s) { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
static int gauss_q10(uint32_t s)
{
    int sum = (int8_t)s + (int8_t)(s >> 8) + (int8_t)(s >> 16) + (int8_t)(s >> 24);
    return asr((int64_t)sum * 7094, 10);
}

static int cellL(uint16_t c) { return CELL_L(c); }
static uint16_t setL(uint16_t c, int L) { return (uint16_t)((c & 0x1E0) | ((unsigned)L & 31)); }

/* ---------------------------------------------------------------- ray casting */
typedef struct { int ix, iy, sxs, sys; int64_t tmx, tmy, tdx, tdy, t; } dda_t;

static int64_t satinf(int64_t v) { return v > INF ? INF : v; }

/* beam from (x12, y12) (Q.12 cells) in direction (dx, dy) Q1.14 */
static void dda_init(dda_t *d, int32_t x12, int32_t y12, int dx, int dy)
{
    int adx = dx < 0 ? -dx : dx, ady = dy < 0 ? -dy : dy;
    d->ix = asr(x12, 12); d->iy = asr(y12, 12);
    int fx = x12 & 4095, fy = y12 & 4095;
    d->sxs = dx > 0 ? 1 : -1; d->sys = dy > 0 ? 1 : -1;
    d->tdx = adx ? satinf((1 << 26) / adx) : INF;
    d->tdy = ady ? satinf((1 << 26) / ady) : INF;
    d->tmx = adx ? satinf(((int64_t)(dx > 0 ? 4096 - fx : fx) * d->tdx) >> 12) : INF;
    d->tmy = ady ? satinf(((int64_t)(dy > 0 ? 4096 - fy : fy) * d->tdy) >> 12) : INF;
    d->t = 0;
}

static void dda_step(dda_t *d)
{
    if (d->tmx < d->tmy) { d->t = d->tmx; d->tmx = satinf(d->tmx + d->tdx); d->ix += d->sxs; }
    else { d->t = d->tmy; d->tmy = satinf(d->tmy + d->tdy); d->iy += d->sys; }
}

static int inb(int x, int y) { return x >= 0 && x < GW && y >= 0 && y < GH; }

static void beam_dir(int ang, int c, int s, int *dx, int *dy)
{
    int ux = cos_q14(ang), uy = sin_q14(ang);
    *dx = asr((int64_t)c * ux - (int64_t)s * uy + 8192, 14);
    *dy = asr((int64_t)s * ux + (int64_t)c * uy + 8192, 14);
}

#define BEAMS_B()     ((int)(REG(SL_BEAMS) & 255))
#define BEAMS_FIRST() ((int)((REG(SL_BEAMS) >> 8) & 1023))
#define BEAMS_STEP()  ((int)((REG(SL_BEAMS) >> 20) & 255))
#define RMAX_Q4()     ((int)(REG(SL_RANGE) & 2047))
#define SIGMA_Q8()    ((int)((REG(SL_RANGE) >> 16) & 4095))
#define POSE_C()      sx(REG(SL_POSE_CS), 16)
#define POSE_S()      sx(REG(SL_POSE_CS) >> 16, 16)
#define X12()         asr((int32_t)REG(SL_POSE_X), 4)
#define Y12()         asr((int32_t)REG(SL_POSE_Y), 4)

static uint32_t cyc_beam(int cells) { return (uint32_t)cells + 33; }

static void job_simscan(void)
{
    int B = BEAMS_B(), a = BEAMS_FIRST(), rmax12 = RMAX_Q4() << 8, rmax8 = RMAX_Q4() << 4;
    uint32_t s = REG(SL_SEED);
    for (int b = 0; b < B; b++, a = (a + BEAMS_STEP()) & 1023) {
        s = rng_step(s);
        int z = gauss_q10(s), dx, dy;
        beam_dir(a, POSE_C(), POSE_S(), &dx, &dy);
        dda_t d; dda_init(&d, X12(), Y12(), dx, dy);
        int hit = 0, r = rmax8, n = 0;
        for (;;) {
            n++;
            int64_t tx = d.tmx < d.tmy ? d.tmx : d.tmy;
            if (!inb(d.ix, d.iy)) break;
            if (CELL_T(host_grid[d.iy * GW + d.ix])) {
                hit = 1;
                r = clampi((int)(d.t >> 4) + asr((int64_t)SIGMA_Q8() * z, 10), 0, 32767);
                break;
            }
            if (tx >= rmax12) break;
            dda_step(&d);
        }
        SCAN[b] = (uint32_t)r | ((uint32_t)hit << 16);
        cycles += cyc_beam(n);
    }
    REG(SL_SEED) = s;
}

static void job_integrate(void)
{
    int B = BEAMS_B(), a = BEAMS_FIRST(), rmax12 = RMAX_Q4() << 8;
    int Lf = sx(REG(SL_LODDS), 5), Lo = sx(REG(SL_LODDS) >> 8, 5), Lmin = sx(REG(SL_LODDS) >> 16, 5), Lmax = sx(REG(SL_LODDS) >> 24, 5);
    for (int b = 0; b < B; b++, a = (a + BEAMS_STEP()) & 1023) {
        int dx, dy, hit = (SCAN[b] >> 16) & 1;
        int64_t r12 = (int64_t)(SCAN[b] & 0x7FFF) << 4, lim = hit ? r12 : rmax12;
        beam_dir(a, POSE_C(), POSE_S(), &dx, &dy);
        dda_t d; dda_init(&d, X12(), Y12(), dx, dy);
        int n = 0;
        for (;;) {
            n++;
            int64_t tx = d.tmx < d.tmy ? d.tmx : d.tmy;
            if (!inb(d.ix, d.iy)) break;
            uint16_t *c = &host_grid[d.iy * GW + d.ix];
            if (hit && r12 < tx) { *c = setL(*c, clampi(cellL(*c) + Lo, Lmin, Lmax)); break; }
            *c = setL(*c, clampi(cellL(*c) + Lf, Lmin, Lmax));
            if (tx >= lim) break;
            dda_step(&d);
        }
        cycles += cyc_beam(n);
    }
}

static void job_gain(void)
{
    int N = (int)(REG(SL_NLIST) & 1023), vp = (int)(REG(SL_VPTR) & 1023);
    int B = BEAMS_B(), rmax12 = RMAX_Q4() << 8;
    for (int n = 0; n < N; n++) {
        uint32_t cw = host_vram[(vp + n) & 1023];
        int32_t x12 = (int32_t)(cw & 0xFF) * 4096 + 2048, y12 = (int32_t)((cw >> 16) & 0xFF) * 4096 + 2048;
        uint32_t acc = 0;
        int a = BEAMS_FIRST();
        for (int b = 0; b < B; b++, a = (a + BEAMS_STEP()) & 1023) {
            int dx, dy;
            beam_dir(a, 16384, 0, &dx, &dy);
            dda_t d; dda_init(&d, x12, y12, dx, dy);
            int k = 0;
            for (;;) {
                k++;
                int64_t tx = d.tmx < d.tmy ? d.tmx : d.tmy;
                if (!inb(d.ix, d.iy)) break;
                int L = cellL(host_grid[d.iy * GW + d.ix]);
                if (L >= 2) break;
                acc += H_LUT[L + 16];
                if (tx >= rmax12) break;
                dda_step(&d);
            }
            cycles += cyc_beam(k);
        }
        host_vram[(vp + N + n) & 1023] = acc;
        cycles += 4;
    }
}

/* ---------------------------------------------------------------- grid passes */
static void job_clear(void)
{
    for (int i = 0; i < NCELL; i++) host_grid[i] = (uint16_t)((host_grid[i] & 0x100) | (7 << 5));
    cycles += NCELL + 4;
}

static void job_lfield(void)
{
    static uint8_t D[NCELL];
    for (int y = 0; y < GH; y++)
        for (int x = 0; x < GW; x++) {
            int i = y * GW + x;
            int v = cellL(host_grid[i]) >= 2 ? 0 : 7;
            if (x > 0) v = clampi(v, 0, D[i - 1] + 2);
            if (y > 0) {
                v = clampi(v, 0, D[i - GW] + 2);
                if (x > 0) v = clampi(v, 0, D[i - GW - 1] + 3);
                if (x < GW - 1) v = clampi(v, 0, D[i - GW + 1] + 3);
            }
            D[i] = (uint8_t)v;
        }
    for (int y = GH - 1; y >= 0; y--)
        for (int x = GW - 1; x >= 0; x--) {
            int i = y * GW + x;
            int v = D[i];
            if (x < GW - 1) v = clampi(v, 0, D[i + 1] + 2);
            if (y < GH - 1) {
                v = clampi(v, 0, D[i + GW] + 2);
                if (x < GW - 1) v = clampi(v, 0, D[i + GW + 1] + 3);
                if (x > 0) v = clampi(v, 0, D[i + GW - 1] + 3);
            }
            D[i] = (uint8_t)v;
            host_grid[i] = (uint16_t)((host_grid[i] & 0x11F) | (v << 5));
        }
    cycles += 2 * (NCELL + 4) + 4;
}

static int cls(uint16_t c) { int L = cellL(c); return L <= -2 ? 1 : L >= 2 ? 2 : 0; }   /* 0 unknown 1 free 2 occupied */

static void job_stats(void)
{
    int vp = (int)(REG(SL_VPTR) & 1023);
    uint32_t nf = 0, nu = 0, no = 0, hs = 0, nfr = 0, tp = 0, fpz = 0, fnz = 0, lo = 0;
    for (int y = 0; y < GH; y++)
        for (int x = 0; x < GW; x++) {
            uint16_t c = host_grid[y * GW + x];
            int k = cls(c), t = CELL_T(c);
            nf += k == 1; nu += k == 0; no += k == 2;
            hs += H_LUT[cellL(c) + 16];
            tp += k == 2 && t; fpz += k == 2 && !t; fnz += k == 1 && t;
        }
    for (int y = 0; y < GH; y++)
        for (int x = 0; x < GW; x++) {
            if (cls(host_grid[y * GW + x]) != 1) continue;
            int u = (y > 0 && cls(host_grid[(y - 1) * GW + x]) == 0) || (y < GH - 1 && cls(host_grid[(y + 1) * GW + x]) == 0) ||
                    (x > 0 && cls(host_grid[y * GW + x - 1]) == 0) || (x < GW - 1 && cls(host_grid[y * GW + x + 1]) == 0);
            if (!u) continue;
            uint32_t e = ((uint32_t)y << 8) | (uint32_t)x;
            if (nfr < 512) {
                if (nfr & 1) host_vram[(vp + (nfr >> 1)) & 1023] = lo | (e << 16);
                else lo = e;
            }
            nfr++;
        }
    if (nfr & 1 && nfr <= 512) host_vram[(vp + (nfr >> 1)) & 1023] = lo;
    REG(SL_NFREE) = nf; REG(SL_NUNK) = nu; REG(SL_NOCC) = no; REG(SL_HSUM) = hs; REG(SL_NFRONT) = nfr;
    REG(SL_TP) = tp; REG(SL_FP) = fpz; REG(SL_FN) = fnz;
    cycles += (GH + 1) * (GW + 2) + 8;
}

/* ---------------------------------------------------------------- correlative matching */
static void job_match(void)
{
    static int16_t px[128], py[128];
    int B = BEAMS_B(), a = BEAMS_FIRST(), P = 0;
    int dec2 = (REG(SL_WIN) >> 25) & 1, store = (REG(SL_WIN) >> 24) & 1;
    for (int b = 0; b < B; b++, a = (a + BEAMS_STEP()) & 1023) {
        if ((dec2 && (b & 1)) || !((SCAN[b] >> 16) & 1)) continue;
        int r = (int)(SCAN[b] & 0x7FFF);
        px[P] = (int16_t)asr((int64_t)r * cos_q14(a) + 8192, 14);
        py[P] = (int16_t)asr((int64_t)r * sin_q14(a) + 8192, 14);
        P++;
    }
    cycles += (uint32_t)B + 2;
    int nth = (int)(REG(SL_WIN) & 31), nx = (int)((REG(SL_WIN) >> 8) & 31), ny = (int)((REG(SL_WIN) >> 16) & 31);
    int step = (int)(REG(SL_STEP) & 4095), vp = (int)(REG(SL_VPTR) & 1023);
    int x0 = asr((int32_t)REG(SL_POSE_X), 8), y0 = asr((int32_t)REG(SL_POSE_Y), 8);
    int w[8];
    for (int i = 0; i < 4; i++) { w[i] = (REG(SL_WTAB0) >> (8 * i)) & 255; w[4 + i] = (REG(SL_WTAB1) >> (8 * i)) & 255; }
    int best = -1, bk = 0, bi = 0, bj = 0, n = 0;
    uint32_t lo = 0;
    for (int k = 0; k < nth; k++) {
        int c = sx(SLICE[k], 16), s = sx(SLICE[k] >> 16, 16);
        static int32_t wx[128], wy[128];
        for (int p = 0; p < P; p++) {
            wx[p] = x0 + asr((int64_t)c * px[p] - (int64_t)s * py[p] + 8192, 14);
            wy[p] = y0 + asr((int64_t)s * px[p] + (int64_t)c * py[p] + 8192, 14);
        }
        cycles += (uint32_t)P + 6;
        for (int j = 0; j < ny; j++)
            for (int i = 0; i < nx; i++) {
                int ox = (i - (nx >> 1)) * step, oy = (j - (ny >> 1)) * step, sc = 0;
                for (int p = 0; p < P; p++) {
                    int gx = asr(wx[p] + ox, 8), gy = asr(wy[p] + oy, 8);
                    if (inb(gx, gy)) sc += w[CELL_D(host_grid[gy * GW + gx])];
                }
                if (sc > best) { best = sc; bk = k; bi = i; bj = j; }
                if (store) {
                    if (n & 1) host_vram[(vp + (n >> 1)) & 1023] = lo | ((uint32_t)sc << 16);
                    else lo = (uint32_t)sc;
                }
                n++;
                cycles += (uint32_t)(P > 0 ? P : 1);
            }
    }
    if (store && (n & 1)) host_vram[(vp + (n >> 1)) & 1023] = lo;
    if (best < 0) best = 0;
    REG(SL_BEST) = (uint32_t)bk | ((uint32_t)bi << 8) | ((uint32_t)bj << 16);
    REG(SL_BEST_S) = (uint32_t)best | ((uint32_t)P << 16);
}

/* ---------------------------------------------------------------- register interface */
void slam_model_reset(void)
{
    memset(R, 0, sizeof R); memset(SCAN, 0, sizeof SCAN); memset(SLICE, 0, sizeof SLICE);
    memset(host_vram, 0, sizeof host_vram);
    for (int i = 0; i < NCELL; i++) host_grid[i] = 0;
    busy_acc = jobs = last_op = cycles = 0;
}

static void run(int op)
{
    cycles = 4;
    switch (op) {
    case OP_CLEAR: job_clear(); break;
    case OP_SIMSCAN: job_simscan(); break;
    case OP_INTEGRATE: job_integrate(); break;
    case OP_LFIELD: job_lfield(); break;
    case OP_MATCH: job_match(); break;
    case OP_STATS: job_stats(); break;
    case OP_GAIN: job_gain(); break;
    default: break;
    }
    last_op = (uint32_t)op;
    jobs++;
    busy_acc += cycles;
}

uint32_t slam_model_cycles_total(void) { return busy_acc; }

uint32_t sl_rd(unsigned a)
{
    a &= 0xFFF;
    if (a >= SL_SCAN && a < SL_SCAN + 512) return SCAN[(a - SL_SCAN) >> 2];
    if (a >= SL_SLICE && a < SL_SLICE + 128) return SLICE[(a - SL_SLICE) >> 2];
    switch (a) {
    case SL_STATUS: return ST_DONE | (last_op << 8) | (jobs << 16);
    case SL_CYCLES: return cycles;
    case SL_BUSYACC: return busy_acc;
    }
    if (a < sizeof R) return R[a >> 2];
    return 0;
}

void sl_wr(unsigned a, uint32_t v)
{
    a &= 0xFFF;
    if (a >= SL_SCAN && a < SL_SCAN + 512) { SCAN[(a - SL_SCAN) >> 2] = v & 0x17FFF; return; }
    if (a >= SL_SLICE && a < SL_SLICE + 128) { SLICE[(a - SL_SLICE) >> 2] = v; return; }
    if (a == SL_CMD) { run((int)(v & 31)); return; }
    if (a == SL_BUSYACC) { busy_acc = v; return; }
    if (a == SL_STATUS || a == SL_CYCLES || a == SL_BEST || a == SL_BEST_S || (a >= SL_NFREE && a <= SL_FN)) return;
    if (a < sizeof R) R[a >> 2] = v;
}
