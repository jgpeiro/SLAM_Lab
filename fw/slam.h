/*
 * slam.h - register map of the SLAM engine (rtl/slam.v), shared by the firmware, the C model
 * (host/slam_model.c) and the testbenches.  SPDX-License-Identifier: MIT
 *
 * Regions:  0x5000_0000 registers, scan buffer, slice table      (SL_RD / SL_WR)
 *           0x6000_0000 VRAM, 1024 words                          (VRAM)
 *           0x7000_0000 grid window, one word per cell {T, D, L}  (GRID)
 *
 * Cell word (9 bits): [8] T truth wall, [7:5] D distance (half cells, 0..7), [4:0] L log-odds
 * (signed, units of 0.25 nat).  Cell index = 128 * y + x, y up, 128 x 96 cells of 1/16 m.
 *
 * Jobs (write the opcode to CMD; STATUS.busy until done):
 *   CLEAR      L = 0, D = 7 everywhere, T kept
 *   SIMSCAN    B beams from POSE through the truth bits; SCAN[b] = {hit, range Q7.8 + noise}
 *   INTEGRATE  B beams from POSE with the ranges of SCAN: L += L_free on the cells crossed,
 *              L_occ on the cell of a hit, clamped to [L_min, L_max]
 *   LFIELD     D = chamfer distance (2 / 3 per half cell, saturating at 7) of the cells with L >= 2
 *   MATCH      correlative search: SCAN endpoints (hits, every 2nd beam if WIN.dec2) rotated by
 *              SLICE[k] (absolute cos, sin) around POSE_X/Y, translated by (i - nx/2, j - ny/2) STEP;
 *              score = sum of WTAB[D]; BEST, BEST_S; all scores (16 bit, 2 per word) to VRAM[VPTR]
 *              if WIN.store; candidate n = (k ny + j) nx + i
 *   STATS      counts, entropy sum, frontier list to VRAM[VPTR] (2 cells per word, {y, x} 16 bit
 *              each, at most 512), confusion counts against T
 *   GAIN       for NLIST candidates VRAM[VPTR + n] = (cy << 16) | cx: B beams (BEAMS) from the
 *              cell centre, sum of H(L) until L >= 2 or r_max -> VRAM[VPTR + N + n] (Q.7 bits)
 * (The vector jobs VRANK1, VGEMV, VAXPY of the design document are gone: the floating-point unit moved to
 * the CPU, rtl/fpu.v, where it serves all the float code of the firmware.)
 */
#pragma once
#include <stdint.h>

#define GW 128
#define GH 96
#define NCELL (GW * GH)
#define VRAM_WORDS 1024

/* registers (byte offsets) */
#define SL_CMD     0x000
#define SL_STATUS  0x004
#define SL_CYCLES  0x008
#define SL_BUSYACC 0x00C
#define SL_POSE_X  0x010   /* Q15.16 cells */
#define SL_POSE_Y  0x014
#define SL_POSE_CS 0x018   /* [15:0] cos, [31:16] sin, Q1.14 */
#define SL_BEAMS   0x01C   /* [7:0] B 1..128, [17:8] first angle, [27:20] step (1/1024 turn) */
#define SL_RANGE   0x020   /* [10:0] r_max Q7.4 cells, [27:16] sigma Q4.8 cells */
#define SL_LODDS   0x024   /* [4:0] L_free [12:8] L_occ [20:16] L_min [28:24] L_max */
#define SL_SEED    0x028
#define SL_WTAB0   0x02C   /* w[0..3] */
#define SL_WTAB1   0x030   /* w[4..7] */
#define SL_WIN     0x034   /* [4:0] n_theta [12:8] nx [20:16] ny [24] store scores [25] every 2nd beam */
#define SL_STEP    0x038   /* [11:0] Q4.8 cells */
#define SL_VPTR    0x03C
#define SL_NLIST   0x040
#define SL_BEST    0x044   /* [4:0] k [12:8] i [20:16] j */
#define SL_BEST_S  0x048   /* [15:0] best score [31:16] points P */
#define SL_NFREE   0x050
#define SL_NUNK    0x054
#define SL_NOCC    0x058
#define SL_HSUM    0x05C   /* Q.7 bits */
#define SL_NFRONT  0x060
#define SL_TP      0x064
#define SL_FP      0x068
#define SL_FN      0x06C
#define SL_SCAN    0x200   /* 128 words: [14:0] range Q7.8 cells, [16] hit */
#define SL_SLICE   0x400   /* 32 words: [15:0] cos, [31:16] sin, Q1.14 */

enum { OP_NOP = 0, OP_CLEAR = 1, OP_SIMSCAN = 2, OP_INTEGRATE = 3, OP_LFIELD = 4, OP_MATCH = 5,
       OP_STATS = 7, OP_GAIN = 8 };

#define ST_BUSY 1u
#define ST_DONE 2u
#define ST_ERR  4u

#define CELL_T(c) (((c) >> 8) & 1)
#define CELL_D(c) (((c) >> 5) & 7)
#define CELL_L(c) ((int)((c) & 31) - (((c) & 16) ? 32 : 0))

/* entropy of the 32 values of L (index L + 16), Q1.7 bits; the engine's table */
static const uint8_t H_LUT[32] = {17, 20, 24, 29, 35, 42, 50, 58, 67, 77, 88, 98, 108, 116, 122, 127,
                                  128, 127, 122, 116, 108, 98, 88, 77, 67, 58, 50, 42, 35, 29, 24, 20};

#ifdef HOST
uint32_t sl_rd(unsigned a);
void sl_wr(unsigned a, uint32_t v);
extern uint32_t host_vram[VRAM_WORDS];
extern uint16_t host_grid[NCELL];
#define SL_RD(a) sl_rd(a)
#define SL_WR(a, v) sl_wr((a), (uint32_t)(v))
#define VRAM (host_vram)
#define GRID (host_grid)
#else
#define SL_RD(a) (*(volatile uint32_t *)(0x50000000u + (a)))
#define SL_WR(a, v) (*(volatile uint32_t *)(0x50000000u + (a)) = (uint32_t)(v))
#define VRAM ((volatile uint32_t *)0x60000000u)
#define GRID ((volatile uint32_t *)0x70000000u)
#endif
