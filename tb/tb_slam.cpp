// tb_slam - the SLAM engine RTL (rtl/slam.v) against its C model (host/slam_model.c) on random jobs.
// Grid, VRAM, scan buffer and result registers are compared after every job. Random map fetches of
// the renderer interrupt the jobs (port A taken, units stalled) to test the stall logic.
//   usage: tb_slam [jobs] [seed] [opmask]
#include "Vslam.h"
#include "Vslam___024root.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <cmath>
#include "../host/slam_model.h"
#include "../fw/slam.h"
#define RT(n) (t->rootp->slam__DOT__##n)
static Vslam *t;
static uint32_t rs = 1;
static uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }
static int rr(int a, int b) { return a + (int)(rnd() % (unsigned)(b - a + 1)); }
static long cyc = 0, stall_clocks = 0, fetches = 0, fetch_cells = 0;
static int fetch_rate = 4;          // per mille chance per clock to start a fetch
static int pending_fetch_n = 0;

static void tick() {
  // random map fetches
  t->mf_req = 0;
  if (!t->mf_busy && fetch_rate && (int)(rnd() % 1000) < fetch_rate) {
    t->mf_req = 1; t->mf_cell = rnd() % 12288; t->mf_n = rr(1, 128);
    if (t->mf_cell + t->mf_n > 12288) t->mf_cell = 12288 - t->mf_n;
    fetches++;
  }
  if (t->mf_busy) stall_clocks++;
  t->clk = 1; t->eval(); t->clk = 0; t->eval(); cyc++;
  if (t->mf_v) fetch_cells++;
}

static uint32_t bus(int region, unsigned a, int wr, uint32_t d) {
  t->sel_r = region == 5; t->sel_v = region == 6; t->sel_g = region == 7;
  t->wr = wr; t->addr = a; t->wdata = d;
  int n = 0;
  for (;;) {
    t->eval();
    tick();
    if (t->ready) break;
    if (++n > 50000000) { printf("bus timeout at %x\n", a); exit(1); }
  }
  uint32_t q = t->rdata;
  t->sel_r = t->sel_v = t->sel_g = 0; t->wr = 0;
  tick();
  return q;
}
static void wreg(unsigned a, uint32_t v) { bus(5, a, 1, v); sl_wr(a, v); }

static uint32_t randf(int lo, int hi) {         // random float with exponent in [lo, hi], sometimes 0 / subnormal
  int k = rnd() % 40;
  if (k == 0) return 0;
  if (k == 1) return rnd() & 0x807FFFFF;          // subnormal
  return (rnd() & 0x807FFFFF) | ((uint32_t)rr(lo, hi) << 23);
}

static void put_grid(int i, uint16_t v) { RT(grid)[i] = v; host_grid[i] = v; }
static void put_vram(int i, uint32_t v) { RT(vram)[i] = v; host_vram[i] = v; }

static void random_world() {
  for (int i = 0; i < NCELL; i++) put_grid(i, (uint16_t)(((rnd() % 7) << 5) | (rnd() & 31)));
  int nw = rr(3, 25);
  for (int w = 0; w < nw; w++) {                  // truth walls: boxes and lines
    int x0 = rr(0, 127), y0 = rr(0, 95), x1 = rr(x0, x0 + rr(0, 40)), y1 = rr(y0, y0 + (rnd() % 2 ? 1 : rr(0, 30)));
    for (int y = y0; y <= y1 && y < GH; y++) for (int x = x0; x <= x1 && x < GW; x++) {
      int i = y * GW + x; put_grid(i, host_grid[i] | 0x100);
    }
  }
  if (rnd() % 2) for (int i = 0; i < NCELL; i++) if (rnd() % 3) put_grid(i, host_grid[i] & 0x100);   // mostly unknown
}

static uint32_t cs_of(double th) {
  int c = (int)lround(16384 * cos(th)), s = (int)lround(16384 * sin(th));
  return (uint32_t)(c & 0xFFFF) | ((uint32_t)(s & 0xFFFF) << 16);
}

int main(int argc, char **argv) {
  int jobs = argc > 1 ? atoi(argv[1]) : 300;
  rs = argc > 2 ? (uint32_t)atoi(argv[2]) : 7;
  uint32_t opmask = argc > 3 ? strtoul(argv[3], 0, 0) : 0x701BE;
  if (getenv("FETCH")) fetch_rate = atoi(getenv("FETCH"));
  t = new Vslam;
  t->clk = 0; t->rst_n = 0; t->sel_r = t->sel_v = t->sel_g = 0; t->mf_req = 0;
  for (int i = 0; i < 10; i++) tick();
  t->rst_n = 1;
  slam_model_reset();
  for (int i = 0; i < 1024; i++) put_vram(i, rnd());
  random_world();
  int bad_jobs = 0, count[32] = {0};
  long cyc_rtl[32] = {0}, cyc_mod[32] = {0};
  for (int jn = 0; jn < jobs; jn++) {
    int op;
    do op = rr(1, 8); while (!((opmask >> op) & 1));
    if (jn % 40 == 39) random_world();
    // ---- parameters ----
    double th = (rnd() % 6283) / 1000.0;
    wreg(SL_POSE_X, (uint32_t)(rr(-3 * 65536, 131 * 65536)));
    wreg(SL_POSE_Y, (uint32_t)(rr(-3 * 65536, 99 * 65536)));
    if (rnd() % 8 == 0) wreg(SL_POSE_X, (uint32_t)(rr(0, 127) << 16));        // exactly on cell corners
    wreg(SL_POSE_CS, rnd() % 10 == 0 ? (uint32_t)(rr(-16384, 16384) & 0xFFFF) | ((uint32_t)(rr(-16384, 16384) & 0xFFFF) << 16) : cs_of(th));
    int B = op == OP_GAIN ? rr(1, 32) : rr(1, 128);
    int bstep = rnd() % 5 == 0 ? rr(0, 255) : (rnd() % 2 ? 8 : rr(1, 64));
    wreg(SL_BEAMS, (uint32_t)B | ((uint32_t)rr(0, 1023) << 8) | ((uint32_t)bstep << 20));
    wreg(SL_RANGE, (uint32_t)rr(1, 1200) | ((uint32_t)(rnd() % 3 ? rr(0, 400) : 0) << 16));
    wreg(SL_LODDS, (uint32_t)(rr(-4, 0) & 31) | ((uint32_t)(rr(0, 6) & 31) << 8) | ((uint32_t)(rr(-16, -6) & 31) << 16) | ((uint32_t)(rr(6, 15) & 31) << 24));
    wreg(SL_SEED, rnd() | 1);
    wreg(SL_WTAB0, rnd()); wreg(SL_WTAB1, rnd());
    int nth = rr(0, 6), nx = rr(0, 11), ny = rr(0, 11);
    if (rnd() % 10 == 0) { nth = rr(1, 3); nx = 31; ny = rr(1, 3); }
    wreg(SL_WIN, (uint32_t)nth | ((uint32_t)nx << 8) | ((uint32_t)ny << 16) | ((rnd() & 1u) << 24) | ((rnd() & 1u) << 25));
    wreg(SL_STEP, (uint32_t)rr(0, 4095) >> (rnd() % 4 ? 3 : 0));
    wreg(SL_VPTR, (uint32_t)rr(0, 1023));
    for (int k = 0; k < 32; k++) { uint32_t v = cs_of(th + 0.03 * (k - 3)); bus(5, SL_SLICE + 4 * k, 1, v); sl_wr(SL_SLICE + 4 * k, v); }
    if (op == OP_INTEGRATE || op == OP_MATCH || rnd() % 4 == 0)
      for (int b = 0; b < 128; b++) {
        uint32_t v = (uint32_t)rr(0, rr(0, 1) ? 32767 : 20000) | ((rnd() % 4 ? 1u : 0u) << 16);
        bus(5, SL_SCAN + 4 * b, 1, v); sl_wr(SL_SCAN + 4 * b, v);
      }
    if (op == OP_GAIN) {
      int N = rr(0, 20);
      wreg(SL_NLIST, (uint32_t)N);
      wreg(SL_VPTR, (uint32_t)rr(0, 900));
      for (int n = 0; n < N; n++) { uint32_t v = (uint32_t)rr(0, 127) | ((uint32_t)rr(0, 95) << 16); bus(6, ((sl_rd(SL_VPTR) + n) & 1023) * 4, 1, v); host_vram[(sl_rd(SL_VPTR) + n) & 1023] = v; }
    }
    // ---- run ----
    long c0 = cyc;
    uint32_t mc0 = slam_model_cycles_total();
    bus(5, SL_CMD, 1, (uint32_t)op);
    sl_wr(SL_CMD, (uint32_t)op);
    while (bus(5, SL_STATUS, 0, 0) & ST_BUSY) ;
    cyc_rtl[op] += cyc - c0; cyc_mod[op] += slam_model_cycles_total() - mc0; count[op]++;
    // ---- compare ----
    int bad = 0, first = -1;
    for (int i = 0; i < NCELL; i++) if ((RT(grid)[i] & 0x1FF) != host_grid[i]) { if (first < 0) first = i; bad++; }
    if (bad) printf("job %d op %d: %d grid cells differ, first %d (y %d x %d): rtl %03x model %03x\n", jn, op, bad, first, first / 128, first % 128, RT(grid)[first], host_grid[first]);
    int bv = 0;
    for (int i = 0; i < 1024; i++) if (RT(vram)[i] != host_vram[i]) { if (!bv) printf("job %d op %d: vram[%d] rtl %08x model %08x\n", jn, op, i, RT(vram)[i], host_vram[i]); bv++; }
    int bs = 0;
    for (int b = 0; b < 128; b++) { uint32_t r = bus(5, SL_SCAN + 4 * b, 0, 0), m = sl_rd(SL_SCAN + 4 * b); if (r != m) { if (!bs) printf("job %d op %d: scan[%d] rtl %05x model %05x\n", jn, op, b, r, m); bs++; } }
    static const unsigned res[] = {SL_SEED, SL_BEST, SL_BEST_S, SL_NFREE, SL_NUNK, SL_NOCC, SL_HSUM, SL_NFRONT, SL_TP, SL_FP, SL_FN};
    int br = 0;
    for (unsigned a : res) {
      if ((a == SL_BEST || a == SL_BEST_S) && op != OP_MATCH) continue;
      if (a >= SL_NFREE && op != OP_STATS) continue;
      uint32_t r = bus(5, a, 0, 0), m = sl_rd(a);
      if (r != m) { printf("job %d op %d: reg %03x rtl %08x model %08x\n", jn, op, a, r, m); br++; }
    }
    if (bad || bv || bs || br) bad_jobs++;
    // keep the two in step after a difference
    if (bad) for (int i = 0; i < NCELL; i++) host_grid[i] = RT(grid)[i] & 0x1FF;
    if (bv) for (int i = 0; i < 1024; i++) host_vram[i] = RT(vram)[i];
    if (bad_jobs > 20) break;
  }
  printf("%d jobs, %d with differences; %ld clocks, %ld of them stalled by %ld map fetches (%ld cells)\n", jobs, bad_jobs, cyc,
         stall_clocks, fetches, fetch_cells);
  static const char *nm[32] = {0, "CLEAR", "SIMSCAN", "INTEGRATE", "LFIELD", "MATCH", 0, "STATS", "GAIN"};
  for (int o = 0; o < 32; o++) if (count[o])
    printf("  %-9s %4d jobs, %9.0f clocks / job (RTL, with stalls and bus), model estimate %9.0f\n", nm[o] ? nm[o] : "?",
           count[o], (double)cyc_rtl[o] / count[o], (double)cyc_mod[o] / count[o]);
  delete t;
  return bad_jobs != 0;
}
