# SLAM Lab: hardware-accelerated SLAM and active SLAM on the Tang Primer 20K, by Opus 5.5

A simulated robot with a LiDAR, odometry and a pillar detector explores four indoor worlds, builds an occupancy
grid and estimates its pose, with **four SLAM back-ends** (EKF-SLAM, FastSLAM 2.0, grid SLAM with correlative scan
matching, graph SLAM with loop closure) and **three exploration policies** from the Active-SLAM paper list
(P1 nearest frontier, P2 information gain, P3 uncertainty-aware D-optimality with active loop closing), all on one
FPGA board with the 480 x 272 RGB LCD:

* the **SLAM engine** in the FPGA (`rtl/slam*.v`): ray casting (simulated LiDAR, map integration, information
  gain), distance field, correlative scan matcher, map statistics, behind a job interface;
* the **PicoRV32** at 45 MHz with a **floating-point unit** on its co-processor port (`rtl/fpu.v`, Zfinx
  instructions), which runs the algorithms, the planner and the user interface;
* the display-list **renderer** of Diffusion Policy Lab with a new **map layer** that reads the grid directly;
* six pages: Explore, Match, State, Bench, Accel, Help.

The design is described in `docs/slamlab_design.pdf` (Detailed Design Document). This README describes what was
built, where it differs from the document, and how it was verified.

![pages](docs/slamlab_pages.png)

![demo](docs/slamlab_demo.gif)

(Screenshots from the PC build, which renders like the hardware; `tb_soc` checks that against the RTL.)

## Contents

1. [How it works](#how-it-works)
2. [Architecture](#architecture): system, SoC, SLAM engine, CPU and FPU, renderer, memories, firmware, one step
3. [Algorithms](#algorithms): mapping, scan matching, the four back-ends
4. [Active SLAM](#active-slam): frontiers, information gain, the three policies
5. [The four worlds](#the-four-worlds)
6. [User interface](#user-interface): layout, controls, the six pages
7. [Quick start](#quick-start), [Results](#results-pc-build-bit-exact-with-the-hardware), [Verification](#verification),
   [Changes against the design document](#changes-against-the-design-document), [Building](#building),
   [FPGA implementation](#fpga-implementation), [Source tree](#source-tree)

The figures below are those of the design document; where the implementation differs (the vector unit became the
CPU's FPU, memory sizes, the matcher, the planner) they were redrawn as built (`doc/figs_impl.py`).

## How it works

![concept](docs/figs/concept.png)

Every simulated 0.2 s the robot moves (differential drive, noisy odometry), the LiDAR casts 128 beams over 360°
up to 4 m, and the pillar detector reports range and bearing of the pillars in view. A **SLAM back-end** corrects
the pose with these measurements and the scan is put into the **occupancy grid** at the corrected pose. Every
fifth step (or when a goal is reached) the **active-SLAM planner** chooses where to go: it finds frontier
clusters (and, for P3, places worth revisiting), rates them, plans a path and hands it to a pure-pursuit
controller. Everything in crimson runs on the SLAM engine in the FPGA; the rest is C on the PicoRV32.

The truth (walls, pillars, the true pose) exists only in the simulation: the truth bit T of every grid cell is used
by the LiDAR job and by the metrics, never by the estimators.

## Architecture

### System on chip

![SoC](docs/figs/soc.png)

One clock domain at 45 MHz (27 MHz crystal, rPLL); the CPU bus has seven regions (address bits 31..28):

| Region | What | Size |
|---|---|---|
| `0x0000_0000` | RAM: firmware code, data, stack | 56 KB (28 block RAMs, 4 byte lanes) |
| `0x1000_0000` | display list, 2 banks | 2 x 256 commands x 128 bit |
| `0x2000_0000` | gdata (text bytes, span columns), 2 banks | 2 x 512 words |
| `0x3000_0000` | I/O: frame counter, keys and DIP, LEDs, UART, encoder, cycle counter, map window, palette | |
| `0x5000_0000` | SLAM engine registers, scan buffer (`0x200`), slice table (`0x400`) | `fw/slam.h` |
| `0x6000_0000` | engine VRAM | 1024 x 32 bit |
| `0x7000_0000` | grid window: one word per cell `{T, D, L}` | 128 x 96 cells |

* **CPU**: PicoRV32 (RV32IMC, barrel shifter, fast multiplier, divider) running the firmware from block RAM.
* **FPU** (`rtl/fpu.v`): FP32 on the co-processor interface (PCPI). The firmware is compiled for
  `rv32imc_zfinx` (floats in the integer registers), so every `+ - * / sqrt`, comparison and conversion is one
  instruction executed in 4 to 36 clocks: add 3 stages, multiply 2, divide and square root as 26 / 25-step digit
  recurrences, conversions one bit per clock. Round to nearest even, flush to zero: bit-exact with SSE on the PC.
* **SLAM engine** (`rtl/slam.v`): a job processor beside the CPU (next section).
* **Renderer** (`rtl/gpu.v`): walks the display list once per LCD line and blends shapes, arcs, text, spans and
  the **map layer** into a line buffer; the LCD (480 x 272, RGB565) runs at 9 MHz pixels.
* **UART** 115 200 baud for the CSV log; **encoder** and the three keys synchronised and debounced.

The board connections (Tang Primer 20K dock: keys, DIP switches, LEDs, LCD connector, PMOD for the encoder,
BL702 USB-UART) are in `rtl/tangprimer20k.cst` and in this figure of the design document:

![board](docs/figs/board.png)

### SLAM engine

![engine](docs/figs/engine.png)

The CPU writes the parameters (pose, beam set, ranges, log-odds steps, match window...) and an opcode to `CMD`; the
engine runs the job on its own memories while the CPU waits or does other work, and sets `DONE`. One unit is active
at a time; all of them process **one cell or one point per clock**.

| Job | Unit | What it does | Clocks per job (cycle model, Rooms run) |
|---|---|---|---:|
| `SIMSCAN` | RCU ray caster | the LiDAR: 128 beams through the truth bits (Amanatides-Woo DDA), Gaussian range noise | 8 300 |
| `INTEGRATE` | RCU | inverse sensor model: L += -2 on the cells a beam crosses, +3 at its end, clamped | 8 200 |
| `GAIN` | RCU | information gain of up to 32 candidates: 32 rays each, sum of the cell entropies until a wall | 26 000 |
| `CLEAR` | LFB field builder | L = 0, D = 7, truth kept | 12 300 |
| `LFIELD` | LFB | distance field D of the occupied cells: two chamfer passes (2 / 3 per half cell, saturating at 7) | 24 500 |
| `MATCH` | CSM matcher | correlative search: every endpoint rotated and translated per candidate, score = sum of w[D] | 10 500 (13 x 13) |
| `STATS` | GSU statistics | free / occupied / unknown counts, entropy, frontier count and list, errors against the truth | 12 600 |

The grid RAM is a simple dual-port block RAM (6 x 2048 x 9 bit). The renderer's **map fetch** has priority on the
read port: it streams two grid rows per display row; meanwhile the units stop (clock enable low) and pick up again
with the data held from the stalled clock, so a job gives the same result with or without the display.

![cell word](docs/figs/cellword.png)

The ray-casting unit, shared by the three ray jobs:

![RCU](docs/figs/rcu.png)

### Memories

![block RAM](docs/figs/bsram.png)

All 46 block RAMs are used. The CPU got 8 KB more than planned by dropping the large font and the icon ROM of the
renderer and one block of gdata; the matcher recomputes its endpoints instead of keeping them in tables.

### Firmware

![firmware](docs/figs/fw.png)

C, clang 18 with LTO (`-Oz`, `rv32imc_zfinx`), no C library: 46 KB of code and read-only data, 9 KB of data,
1.5 KB of stack. The frame loop (`main.c`) builds the display list of the next frame (about 7 ms), hands it to the
renderer, and runs SLAM steps until the next frame starts. A step (`run.c`) is: drive, simulate the motion,
`SIMSCAN` and the pillar detector, the back-end, `STATS` for the metrics, every fifth step the planner. The PC
build compiles the same C files with the C models of the engine and the renderer behind the same registers.

## Algorithms

The grid: 128 x 96 cells of 6.25 cm, 5-bit log-odds per cell (units of 0.25 nat), free for L <= -2, occupied for
L >= 2. Seven scans of the Rooms world with known poses, and the log-odds along one beam:

![mapping](docs/figs/mapping.png)

Scan matching (grid and graph SLAM) scores the scan endpoints in the **distance field** of the occupied cells,
w[D] = 255 exp(-D^2 / 8) (Olson's correlative matcher on a likelihood field):

![distance field](docs/figs/lfield.png)

A coarse search tries 9 rotations x 13 x 13 positions (1.5°, half a cell) around the odometry prediction, a fine
one 5 x 5 x 5 around the best; the scores of the coarse window give the covariance of the match, which is fused
with the prediction. The score volume of one coarse search:

![matcher scores](docs/figs/csm_scores.png)

| Back-end | State | Measurements | Engine jobs per step |
|---|---|---|---|
| EKF-SLAM | pose + up to 12 landmarks, 27 x 27 covariance in VRAM | pillars | SIMSCAN, INTEGRATE, STATS |
| FastSLAM 2.0 | 16 particles, each with up to 12 landmark EKFs (in VRAM) | pillars | SIMSCAN, INTEGRATE, STATS |
| Grid SLAM | one pose, one map; propagated covariance | scans | SIMSCAN, LFIELD, MATCH x 10, INTEGRATE, STATS |
| Graph SLAM | grid SLAM + up to 40 keyframes (64 ranges each in VRAM), up to 48 edges | scans | as grid; on a closure MATCH x 13, CLEAR, INTEGRATE per keyframe |

Graph SLAM adds a keyframe every 0.5 m (or 45°); near a keyframe that is at least 10 keyframes and 4 m of path
old, a wide match (13 x 17 x 17) proposes a loop closure, accepted without a second peak; the graph is optimised
by Gauss-Newton with block-Jacobi preconditioned conjugate gradients and the map is redrawn from the keyframes:

![graph SLAM](docs/figs/graph.png)

## Active SLAM

![planner](docs/figs/policy.png)

* **Candidates**: frontier clusters, found on the 64 x 48 planning grid of 2 x 2-cell blocks (a mostly free block
  next to an all-unknown one); P3 in its loop-closing mode uses earlier places of the trajectory instead.
* **Path cost**: one breadth-first search from the robot over the blocks that are free with 19 cm clearance (the
  distance field of the matcher inflates the obstacles), path length for every candidate.
* **Information gain** (P2, P3): the `GAIN` job casts 32 rays from each candidate through the current map and sums
  the entropy of the cells it would see.
* **Utility**: P1 nearest frontier (Yamauchi), P2 IG exp(-d) (González-Baños and Latombe; "Information Gain Is Not
  All You Need"), P3 IG exp(-d) / (1 + D-opt expected on arrival / tau), and when the D-optimality of the pose
  covariance passes tau it goes back to well-known places until it has fallen to tau / 2 (active loop closing,
  Carrillo et al., Placed et al.).
* **Stop**: nothing left to explore, entropy down by less than 1 % in 100 steps, or the step budget.

Frontier clusters and their information gain on a partial map (the nearest cluster is not the most informative):

![frontiers](docs/figs/frontier.png)

## The four worlds

![worlds](docs/figs/worlds.png)

8 x 6 m each, rasterised into the truth bits by the firmware (`fw/worlds.h`, generated by `tools/gen_worlds.py`
from the geometry of the design document). Rooms tests exploration through doors, Loop drift and loop closure,
Pillars landmark SLAM with few walls in range, Corridor the ambiguity of matching along a featureless corridor.

## User interface

The 480 x 272 screen has a **bar** at the top with the page tabs (the active one in green), a pulse that is green
while a run or a sweep is going, and the steps per second. Each page has a **work area** on the left (the map, a
plot) and a **control column** on the right. A green **focus ring** glides to the control in use; Key2 / Key3 (or
the encoder) change it. Messages pop up as a toast at the bottom (loop closure, bench finished). The help opens as
a window over the page.

| Input | Action |
|---|---|
| Key1 click / hold | next control / next page |
| Key2 click / hold | increase, next option, press a button / repeat |
| Key3 click / hold | decrease, previous option / repeat |
| encoder turn | move the focus ring; in edit mode (orange ring) change the value |
| encoder press / hold | edit, or act on a button / to the page tabs |
| SW0 | demo tour: through the worlds and the back-ends with P2 |
| SW1 | truth overlay on the map (walls the map does not have yet) |
| SW2 | UART log: one CSV line per finished run |
| SW3 | Bench draws every 16th frame only (faster sweeps) |
| LED2..LED5 | heartbeat, engine busy, run finished, loop closure |

**Explore**: the run, live. The map (MAP layer, 2 pixels per cell) with the frontier overlay (green), the true
trajectory (orange dots) and the estimated one (cyan), the robot and its 3-sigma ellipse (yellow), the landmarks
with their ellipses (EKF, FastSLAM), the particles or the keyframes, the candidates (green rings, purple for
revisit places), the goal and the path. Under the map: step, ATE, coverage, map accuracy, entropy, D-opt, path
length, landmarks / N eff / loop closures, engine time per step. Controls: SLAM, POLICY, WORLD, ODOMETRY NOISE,
SEED, SPEED (1x real time to max), LAYER (occupancy, error, distance field, entropy), SHOW, run / pause, reset.

![Explore](docs/ui/explore.png)

**Match**: the matcher at work on the current map: the distance field around the robot (4 pixels per cell), the
scan at the matched pose, the prediction (grey), the match (cyan) and the truth (orange); the best score of the
coarse window along x, y and theta; score, points, the covariance, the error before and after matching, the engine
time of the 10 jobs. Controls: match now, AUTO.

![Match](docs/ui/match.png)

**State**: what the back-end keeps: the D-opt of the pose covariance over the run (log scale), the pose with its
standard deviations and the true error, the NEES share; EKF: the landmarks with their uncertainty; FastSLAM: the
particle weights and N eff; graph SLAM: keyframes, edges, closures, map rebuilds.

![State](docs/ui/state.png)

**Bench**: the comparison. Sweeps SLAM x world or policy x world over 1 to 8 seeds with 500 to 1 500 steps, at full
speed, and shows the mean of a metric (ATE, coverage, path, steps, accuracy) as grouped bars; with UART LOG on
every run sends its CSV line.

![Bench](docs/ui/bench.png)

**Accel**: the engine: jobs since reset, clocks per job and their share of the engine time; **compare** runs
LFIELD and STATS on the engine and in software on the CPU (through the grid window), checks that the results are
identical and shows both times and the speed-up.

![Accel](docs/ui/accel.png)

**Help**: nine topics (about, controls, SLAM, the back-ends, exploration, matching, the engine, the worlds, the
metrics); the same texts open as a window from the "? help" buttons.

![Help](docs/ui/help.png)

## Quick start

| | |
|---|---|
| Program the board | `openFPGALoader -b tangprimer20k bitstream/slamlab.fs` (SRAM) or with `-f` (flash); the bitstream holds the firmware |
| Keys | Key1 next control (hold: next page), Key2 increase / press, Key3 decrease; encoder optional |
| DIP | SW0 demo tour, SW1 truth overlay, SW2 UART log (CSV, 115 200 baud), SW3 fast Bench |
| LEDs | heartbeat, engine busy, run finished, loop closure |

On the Explore page select SLAM, POLICY, WORLD and press **run**; the Bench page runs whole sweeps (back-end or
policy x world x seeds) and sends one CSV line per run over the UART.

## Results (PC build, bit-exact with the hardware)

`host/slam_cli bench 1500 8`: 4 back-ends x 3 policies x 4 worlds x 8 seeds = 384 runs, default odometry noise
(`docs/bench_pc.csv`; a run ends when nothing is left to explore, when the entropy falls by less than
1 % in 100 steps, or after 1 500 steps).

ATE (mm, mean of 8 seeds), policy P2:

| World | EKF | FastSLAM 2.0 | Grid | Graph |
|---|---:|---:|---:|---:|
| Rooms | 81 | 144 | 68 | 68 |
| Loop | 112 | 142 | 77 | 77 |
| Pillars | **22** | 40 | 40 | 40 |
| Corridor | 85 | 198 | **70** | 73 |

Coverage (P2): 93 to 97.5 % for every back-end, except EKF and FastSLAM in the Corridor (83 to 84 %: few pillars, the
pose drifts and the map with it). The odometry baseline (no correction) ends with an ATE of 5 to 30 cm depending on the path (TC-2 asks for more
than 0.3 m on Loop after 1 000 steps; the exploration of Loop ends after about 500 steps); the oracle (known poses)
reaches 97 to 99 % coverage and 98 to 99 % map accuracy (TC-1).

What the hypotheses of the document came to:

* **H1** holds: the landmark back-ends win on Pillars (EKF 22 mm) and lose in the Corridor.
* **H2** does not hold in this form: graph SLAM accepts loop closures (8 to 18 per 8 runs with P3, none false), but
  the grid front end already re-anchors on the old map within its +-19 cm window, so the closures rarely move the
  poses and graph SLAM ends up equal to grid SLAM. Larger drift (noise "high") is needed to see the difference.
* **H3** is mixed: P2 is not shorter than P1 on Rooms (25.0 m against 22.8 m), but shorter on Loop and Pillars.
* **H4**: P3 lowers the ATE of grid and graph SLAM in the Corridor (48 / 45 mm against 70 / 73 mm with P2) with a shorter path; on Loop it adds about 6 m of path and no ATE gain.
* **H6**: EKF is consistent (NEES inside the 95 % band in 85 to 99 % of the steps); FastSLAM with 16 particles is
  overconfident (12 to 36 %), as expected from particle depletion.
* **H7** holds: grid and graph SLAM need 157 000 engine clocks per step (3.5 ms), EKF and FastSLAM 38 000; in the
  RTL simulation of the whole board, grid SLAM ran at 42 steps per second with the display on, eight times real
  time (5 steps per second).

## Verification

| Test | What | Result |
|---|---|---|
| `scripts/run_tb.sh slam` | the SLAM engine (Verilator) against its C model `host/slam_model.c`: random jobs with random map-fetch stalls; grid, VRAM, scan buffer and result registers compared after every job | 0 differences in 400 + 300 + 200 jobs (seeds 11, 23, 31; 40 ‰ stalls) |
| `scripts/run_tb.sh fpu` | the CPU floating-point unit against `fw/fp.c` (round to nearest even, flush to zero) for all 17 operations | 0 mismatches in 1.7 million operations |
| `scripts/run_tb.sh gpu` | the renderer with the map layer against `host/raster.c` | 0 differing pixels on every list without line overruns |
| `scripts/run_tb.sh soc` | the whole SoC with the firmware: LCD pins against the reference rendering of every frame | 60 frames with a run in progress (final firmware): every frame identical except one line of the first frame (the background colour is set while it is shown); the 220-frame run of TC-10 below likewise apart from its start-up |
| TC-10 determinism | the pose CRC of a run on the RTL SoC against the PC build after 113 steps (grid SLAM, Rooms, seed 1) | identical (`75be6529`) |

## Changes against the design document

The document was written before the implementation; the implementation had to fit 20 736 LUTs, 46 block RAMs and
48 KB of firmware RAM. The changes:

1. **The vector unit became the CPU's FPU.** With soft float the firmware did not fit (39 KB for the algorithms
   alone). The FP32 pipelines of the vector unit (`slam_fpu.v`) now serve the PicoRV32 through PCPI as the Zfinx
   instructions (`rtl/fpu.v`, with a divider, a square root and conversions): the firmware shrank by a quarter and
   all float code runs 10 to 30 times faster. The jobs VRANK1, VGEMV and VAXPY are gone; EKF-SLAM does its
   O(n^2) update on the CPU with the covariance kept in the engine's VRAM.
2. **Matcher without endpoint tables**: the endpoints are recomputed for every candidate in a 6-stage pipeline
   (6 multipliers) instead of being kept in four 128-entry memories, which saved the block RAMs. One endpoint per
   clock as before; single lane. The SCORE job was not built; BEST_S[31:16] holds the number of points.
3. **Memories**: CPU RAM 56 KB (was 48), gdata 2 x 512 words (was 2 x 768); the large font and the icon ROM were
   dropped (page tabs are text). The map window registers (MAP0, MAP1, MAPCTL) take effect with the next BANK write
   and the renderer latches them with the bank, so the map layer never tears.
4. **Coarse covariance**: the coarse window runs as nine one-rotation jobs whose scores are kept for the moments of
   Olson (floor = best - best / 16); the fine match reports the centroid of its plateau, because the engine returns
   the first maximum and would bias the pose towards negative offsets.
5. **Planner**: frontiers are detected on the coarse planning grid (a mostly free 2 x 2 block next to an unknown
   one) rather than from the STATS list, which in open spaces holds thousands of cells between the beams and lists
   only the first 512. Traversable blocks need a clearance D >= 6 half cells (19 cm). After a safety stop the
   robot backs off and the place is blocked for 200 steps; goals reached whose frontier remains are skipped for 250
   steps. The entropy stop rule is suspended in the loop-closing mode of P3.
6. **Graph SLAM**: at most 40 keyframes (64 ranges each, 16 VRAM words), at most 48 edges; a keyframe every
   0.5 m or 45 deg (15 deg used the keyframes up turning in place); loop candidates need 10 keyframes and 4 m of
   path in between; the map is redrawn only if the optimisation moved the poses (by more than 2 cm in total).
7. **Grid SLAM uncertainty**: the propagated covariance falls back to the D-opt of an earlier visit when the robot
   matches well on a place mapped at least 200 steps before (re-anchoring), so that P3's loop-closing mode can end.
8. **Odometry** also covers backing off (negative translation); a small lateral slip (1 mm) keeps the motion
   covariance invertible for FastSLAM's proposal.
9. **Bench** stores the results of one sweep (up to 8 seeds); the PC build `slam_cli bench` runs the full matrix.

## Building

Tools: yowasp-yosys, yowasp-nextpnr-himbaechel-gowin, apycula (gowin_pack), Verilator 5, Icarus Verilog,
clang 18 + lld (riscv32), gcc, Python 3 with numpy and Pillow.

```
make -C fw                      # firmware -> rtl/fw/ram*.hex, rtl/init_ram.vh (checks 1.5 KB of stack)
scripts/run_pnr.sh build/out    # synthesis, place and route, bitstream build/out/slamlab.fs
make -C host slam_cli slam_host # PC builds: runs without the UI, the whole firmware with the renderer model
scripts/run_tb.sh slam|fpu|gpu|soc|enc
```

`host/slam_cli <world> <slam> <policy> <seed> <noise> <steps> [map.ppm]` prints the CSV line of one run;
`host/slam_host <frames> <out.raw> [script] [every]` runs the firmware with the UI (env `CFG=world,slam,policy,seed`,
`PAGE`, `RUN`, `NOPOP`); `tools/shot.py` turns the frames into PNG.

Numbering: worlds 0 Rooms, 1 Loop, 2 Pillars, 3 Corridor; SLAM 0 EKF, 1 FastSLAM 2.0, 2 grid, 3 graph,
4 odometry, 5 oracle; policies 0 P1, 1 P2, 2 P3; noise 0 low, 1 default, 2 high.

## FPGA implementation

GW2A-LV18PG256C8/I7, open-source tool chain, 45 MHz (27 MHz crystal, rPLL x 5 / 3):

| Resource | Used |
|---|---|
| LUT4 | 17 000 of 20 736 (82 %), plus 4 142 ALU and 257 RAM16SDP4 |
| block RAM | 46 of 46: CPU 28, grid 6, VRAM 2, display list 4, gdata 2, line buffers 2, small font 2 |
| DSP | 22 MULT18X18, 2 MULT36X36 |
| Fmax | 86.5 MHz after routing (45 MHz needed) |

## Source tree

```
rtl/     tangprimer20k_top.v soc.v gpu.v slam.v slam_rcu.v slam_lfb.v slam_csm.v slam_gsu.v slam_fpu.v fpu.v
         picorv32.v uart.v encoder.v tangprimer20k.cst slamlab.sdc
fw/      main.c ui.c view.c pg_*.c (pages) run.c sim.c eng.c ekf.c fast.c grid.c graph.c explore.c la.c fmath.c
         log.c gfx.c text.c (from texts.txt) slam.h hw.h gpu.h worlds.h (from tools/gen_worlds.py)
host/    slam_model.c (engine model, uses fw/fp.c) raster.c (renderer model) slam_cli.c main_host.c
tb/      tb_slam.cpp tb_fpu_pcpi.cpp tb_gpu.cpp tb_soc.cpp gpu_wrap.v tb_encoder.v
tools/   gen_worlds.py gen_tables.py gen_assets.py gen_init.py gen_text.py gen_cst.py bin2hex.py fs_header.py shot.py frames.py
doc/     sources of the design document (build_doc.py)
```
