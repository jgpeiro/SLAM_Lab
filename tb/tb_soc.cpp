// tb_soc.cpp - the whole SoC: firmware on the PicoRV32 with its FPU, SLAM engine, renderer, LCD. Presses keys from
// a script, captures the LCD frames from the pins and checks them against the C reference rendering of the bank
// the renderer latched (display list, gdata, map window, palette at the start of each line, the grid as it was
// at the latch; a frame during which the engine or the CPU wrote the grid is not compared inside the map window).
// At the end it prints the state of the SLAM run (step, pose CRC) read from the CPU RAM, for the comparison with
// the PC build (determinism, TC-10).
// usage: tb_soc <frames> <out.raw|-> <script|-> [every]
//   script lines: <frame> <keys> <frames>: Key1 = 1, Key2 = 2, Key3 = 4 (held); DIP switches = 64 .. 1024
//   env: FW=dir of ram*.hex (default rtl/fw), RADDR=address of the run state R (llvm-nm), RUNONLY=1 skip the checks
#include "Vsoc.h"
#include "Vsoc___024root.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include "raster.h"
#define S(n) (t->rootp->soc__DOT__##n)
#define G(n) (t->rootp->soc__DOT__u_gpu__DOT__##n)
#define E(n) (t->rootp->soc__DOT__u_slam__DOT__##n)
struct Press { int f, b, n; };
static uint16_t grid_s[12288], lpal[272][32], lbg[272];
static int lpal_ok[272];
static uint8_t rd8(Vsoc *t, unsigned a)
{
  unsigned w = a >> 2, l = a & 3;
  return l == 0 ? S(ram0)[w] : l == 1 ? S(ram1)[w] : l == 2 ? S(ram2)[w] : S(ram3)[w];
}
static uint32_t rd32(Vsoc *t, unsigned a) { return rd8(t, a) | rd8(t, a + 1) << 8 | rd8(t, a + 2) << 16 | (uint32_t)rd8(t, a + 3) << 24; }
int main(int argc, char **argv) {
  int frames = atoi(argv[1]);
  FILE *fo = argv[2][0] == '-' ? NULL : fopen(argv[2], "wb");
  Press ps[1024]; int np = 0;
  if (argc > 3 && argv[3][0] != '-') { FILE *fs = fopen(argv[3], "r"); while (np < 1024 && fscanf(fs, "%d %d %d", &ps[np].f, &ps[np].b, &ps[np].n) == 3) np++; fclose(fs); }
  int every = argc > 4 ? atoi(argv[4]) : 1;
  int runonly = getenv("RUNONLY") != NULL;
  Vsoc *t = new Vsoc;
  static uint32_t dl[1024], gd[1024];
  static uint16_t ref[480], got[272 * 480];
  uint32_t m0 = 0, m1 = 0, mc = 0;
  uint16_t snap_bg = 0;
  int have_snap = 0, k = 0, prev_clk = 0, lcd_frames = 0, checked = 0, bad_frames = 0, dirty = 0, map_skipped = 0;
  long lines_checked = 0, bad_lines = 0, cyc = 0, frame_start = 0, busy_sum = 0, busy_max = 0, busy_n = 0;
  unsigned last_cnt = 0, ui_frames = 0;
  int render_y = -1;
  long sp_min = 1 << 30;
  t->clk = 0; t->rst_n = 0; t->keys = 0; t->dip = 0; t->uart_rx = 1;
  t->enc_clk = 1; t->enc_dt = 1; t->enc_sw = 1;
  t->eval();
  {
    const char *dir = getenv("FW") ? getenv("FW") : "fw";
    for (int lane = 0; lane < 4; lane++) {
      char fn[256];
      snprintf(fn, sizeof fn, "%s/ram%d.hex", dir, lane);
      FILE *fh = fopen(fn, "r");
      if (!fh) { fprintf(stderr, "no %s\n", fn); return 2; }
      unsigned v; int i = 0;
      while (i < 14336 && fscanf(fh, "%x", &v) == 1) {
        if (lane == 0) S(ram0)[i] = v; else if (lane == 1) S(ram1)[i] = v; else if (lane == 2) S(ram2)[i] = v; else S(ram3)[i] = v;
        i++;
      }
      fclose(fh);
    }
  }
  for (int i = 0; i < 20; i++) { t->clk ^= 1; t->eval(); }
  t->rst_n = 1;
  long uart_bits = 0; int uart_prev = 1; long uart_t0 = -1; int uart_byte = 0;
  while (lcd_frames < frames) {
    int btn = 0;
    for (int i = 0; i < np; i++) if (lcd_frames >= ps[i].f && lcd_frames < ps[i].f + ps[i].n) btn |= ps[i].b;
    t->keys = btn & 7;
    t->dip = (btn >> 6) & 31;
    int acc = S(mem_valid) && !S(mem_ready);
    unsigned a = S(mem_addr);
    int w = S(mem_wstrb) != 0;
    int bank_write = acc && w && (a >> 28) == 3 && (a & 0xFF) == 0x08;
    t->clk = 1; t->eval(); t->clk = 0; t->eval(); cyc++;
    if (t->trap) { printf("CPU TRAP at cycle %ld, pc %08x\n", cyc, (unsigned)t->rootp->soc__DOT__u_cpu__DOT__reg_pc); break; }
    { long sp = (long)t->rootp->soc__DOT__u_cpu__DOT__cpuregs[2]; if (sp > 0x1000 && sp < sp_min) sp_min = sp; }
    if (E(pb_we)) dirty = 1;
    if (bank_write) { ui_frames++; long b = cyc - frame_start; busy_sum += b; busy_n++; if (b > busy_max) busy_max = b; }
    // UART (115200 baud = 391 clocks per bit): decode the bytes the firmware sends
    {
      int tx = t->uart_tx;
      if (uart_t0 < 0 && uart_prev && !tx) uart_t0 = cyc;
      if (uart_t0 >= 0) {
        long d = cyc - uart_t0;
        if (d % 391 == 195) {
          int bit = (int)(d / 391);
          if (bit >= 1 && bit <= 8) uart_byte |= tx << (bit - 1);
          if (bit == 9) { putchar(uart_byte); fflush(stdout); uart_byte = 0; uart_t0 = -1; uart_bits++; }
        }
      }
      uart_prev = tx;
    }
    if (G(st) == 1 && (int)G(ry) != render_y) {             // a line starts: the palette it uses
      render_y = G(ry);
      if (render_y < 272) { for (int i = 0; i < 32; i++) lpal[render_y][i] = G(pal)[i]; lbg[render_y] = S(bg); lpal_ok[render_y] = 1; }
    }
    unsigned cnt = G(frame_cnt);
    if (cnt != last_cnt) {                                    // the renderer latched a bank and the map window
      last_cnt = cnt;
      frame_start = cyc;
      if (!runonly) {
        int b = G(bank_l);
        for (int i = 0; i < 256; i++) {
          dl[4 * i] = S(dl0)[b * 256 + i]; dl[4 * i + 1] = S(dl1)[b * 256 + i];
          dl[4 * i + 2] = S(dl2)[b * 256 + i]; dl[4 * i + 3] = S(dl3)[b * 256 + i];
        }
        for (int i = 0; i < 1024; i++) gd[i] = i < 512 ? S(gd)[b * 512 + i] : 0;
        for (int i = 0; i < 12288; i++) grid_s[i] = E(grid)[i];
        m0 = G(map0_l); m1 = G(map1_l); mc = G(mapctl_l);
        snap_bg = S(bg);
        have_snap = 1;
        dirty = 0;
        for (int y = 0; y < 272; y++) lpal_ok[y] = 0;
      }
      k = 0;
    }
    if (prev_clk && !t->lcd_clk) {
      if (t->lcd_de && k < 272 * 480) {
        got[k++] = t->lcd_rgb;
        if (k == 272 * 480) {
          lcd_frames++;
          if (fo && lcd_frames % every == 0) fwrite(got, 2, 272 * 480, fo);
          if (have_snap && lcd_frames > 3 && !runonly) {
            int bad = 0;
            for (int y = 0; y < 272; y++) {
              map_line_t ml;
              int g = map_row_of_line(m0, m1, y);
              ml.on = g > -1000; ml.s = (m0 >> 18) & 7; ml.w = (m1 >> 14) & 255;
              if (ml.on && dirty) { map_skipped++; continue; }
              if (ml.on) map_display_row(grid_s, m1, mc, g, ml.idx);
              raster_line(dl, gd, &ml, lpal_ok[y] ? lpal[y] : lpal[0], lpal_ok[y] ? lbg[y] : snap_bg, y, ref);
              int d = 0;
              for (int x = 0; x < 480; x++) d += got[y * 480 + x] != ref[x];
              lines_checked++;
              if (d) { bad_lines++; bad += d; }
            }
            checked++;
            if (bad) { bad_frames++; printf("frame %d: %d pixels differ from the reference\n", lcd_frames, bad); }
          }
          if (lcd_frames % 20 == 0)
            printf("lcd frame %d, %.2f s, ui frames %u, cpu %ld clocks/frame avg, %ld max, line max %u, overruns %u, engine jobs %u\n",
                   lcd_frames, cyc / 45e6, ui_frames, busy_n ? busy_sum / busy_n : 0, busy_max, (unsigned)G(stat_max),
                   (unsigned)G(stat_over), (unsigned)E(jobs));
          have_snap = 0;
        }
      }
    }
    prev_clk = t->lcd_clk;
  }
  printf("%d LCD frames (%.2f s), %u UI frames, %d frames checked (%ld lines, %d map lines skipped), %d frames / %ld lines "
         "differ, line max %u, overruns %u, lowest sp %lx\n", lcd_frames, cyc / 45e6, ui_frames, checked, lines_checked,
         map_skipped, bad_frames, bad_lines, (unsigned)G(stat_max), (unsigned)G(stat_over), sp_min);
  if (getenv("RADDR")) {                                      // run state: R.c (12 bytes) ... see fw/run.h
    unsigned ra = (unsigned)strtoul(getenv("RADDR"), 0, 16);
    unsigned so = getenv("RSTEP") ? (unsigned)strtoul(getenv("RSTEP"), 0, 0) : 0, co = getenv("RCRC") ? (unsigned)strtoul(getenv("RCRC"), 0, 0) : 0;
    printf("RUN step %u crc %08x\n", rd32(t, ra + so), rd32(t, ra + co));
  }
  if (fo) fclose(fo);
  delete t;
  return bad_frames != 0;
}
