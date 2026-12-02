"""Block diagrams, structure figures and screen mock-ups of the SLAM Lab design document (SVG)."""
from svg import *
import slamref as R


# ---------------------------------------------------------------- cover
def fig_cover():
    W, H = 820, 470
    c, f = '#FFFFFF', 'none'
    o = ''
    # dock board with the SOM
    o += rect(30, 110, 500, 300, f, c, 20, 3)
    o += rect(150, 150, 250, 120, f, c, 8, 2.5)
    for i in range(36):
        o += line(158 + i * 6.6, 270, 158 + i * 6.6, 282, c, 2)
    o += rect(230, 170, 90, 80, f, c, 6, 2.5)
    o += text(275, 184, 'GW2A-18', 12, fill=c, mono=True)
    for i, hh in enumerate((40, 26, 46, 32)):
        o += rect(244 + i * 17, 240 - hh, 11, hh - 10, 'rgba(255,255,255,0.55)', 'none', 2, 0)
    o += rect(168, 168, 46, 40, f, c, 3, 2) + text(191, 188, 'DDR3', 10, fill=c, mono=True)
    o += rect(336, 168, 46, 40, f, c, 3, 2) + text(359, 188, 'flash', 10, fill=c, mono=True)
    o += text(275, 300, 'Tang Primer 20K', 12, fill=c)
    for i in range(5):
        o += circle(70 + i * 34, 370, 9, f, c, 2)
    o += text(138, 394, 'keys', 11, fill=c)
    for i in range(5):
        o += rect(270 + i * 16, 360, 10, 20, c if i in (0, 2) else f, c, 2, 1.5)
    o += text(306, 394, 'DIP', 11, fill=c)
    o += rect(60, 150, 60, 40, f, c, 6, 2) + text(90, 170, 'USB', 11, fill=c, mono=True)
    o += rect(430, 140, 70, 24, f, c, 3, 2) + text(465, 152, 'PMOD0', 10, fill=c, mono=True)
    o += rect(440, 330, 70, 50, f, c, 4, 2) + text(475, 355, 'LCD FPC', 10, fill=c, mono=True)
    # LCD with a map, a robot and its scan
    lx, ly, lw, lh = 575, 40, 220, 150
    o += rect(lx, ly, lw, lh, f, c, 10, 3) + rect(lx + 12, ly + 12, lw - 24, lh - 24, 'rgba(255,255,255,0.10)', c, 4, 1.5)
    ix, iy = lx + 22, ly + 22
    walls = [(0, 0, 120, 0), (0, 0, 0, 100), (120, 0, 120, 100), (0, 100, 120, 100), (0, 50, 45, 50), (65, 50, 120, 50),
             (60, 0, 60, 30)]
    for a, b, cc, d in walls:
        o += line(ix + a, iy + b, ix + cc, iy + d, c, 2.4)
    rx, ry = ix + 38, iy + 72
    for k in range(28):
        a = k * 2 * math.pi / 28
        rr = 26 + 8 * math.sin(3 * a)
        o += line(rx, ry, rx + rr * math.cos(a), ry + rr * math.sin(a), 'rgba(255,255,255,0.45)', 0.8)
        o += circle(rx + rr * math.cos(a), ry + rr * math.sin(a), 1.4, c, 'none', 0)
    o += circle(rx, ry, 6, c, 'none', 0)
    o += f'<ellipse cx="{rx}" cy="{ry}" rx="14" ry="8" fill="none" stroke="{c}" stroke-width="1.2" stroke-dasharray="3 2"/>'
    o += poly([(ix + 8, iy + 92), (ix + 20, iy + 84), (rx, ry)], c, 1.6, dash='3 2')
    for (fx, fy) in ((ix + 100, iy + 70), (ix + 92, iy + 22), (ix + 30, iy + 25)):
        o += circle(fx, fy, 4, f, c, 1.5)
    o += text(lx + lw / 2, 24, '480 x 272 RGB LCD', 12.5, fill=c)
    o += path([(510, 355), (560, 355), (560, 150), (575, 150)], c, 2, '4 4', head=False)
    # encoder
    o += circle(690, 330, 50, f, c, 3) + circle(690, 330, 30, f, c, 2)
    for i in range(20):
        a = i * math.pi / 10
        o += line(690 + 36 * math.cos(a), 330 + 36 * math.sin(a), 690 + 45 * math.cos(a), 330 + 45 * math.sin(a), c, 2)
    o += line(690, 330, 690, 303, c, 4)
    o += path([(500, 152), (580, 152), (580, 260), (650, 300)], c, 2, '4 4', head=False)
    o += text(690, 400, 'rotary encoder (PMOD0, optional)', 11.5, fill=c)
    return svg(W, H, o, panel=False)


# ---------------------------------------------------------------- concept: active SLAM loop
def fig_concept():
    W, H = 820, 400
    o = ''
    o += box(20, 40, 150, 92, 'simulated world', ('truth bitmap, pillars', 'robot motion', '(differential drive)'), 'ext', 12.5)
    o += box(20, 190, 150, 110, 'sensors', ('lidar: 128 beams, 4 m', 'odometry (noisy)', 'pillar detector:', 'range, bearing'), 'ext', 12)
    o += path([(95, 132), (95, 190)])
    o += group(205, 22, 330, 340, 'SLAM back-end: estimate x_t, m', 'hw')
    algs = [('EKF-SLAM', 'joint Gaussian, O(n^2)'), ('FastSLAM 2.0', '16 particles x landmark EKFs'),
            ('Grid SLAM', 'correlative scan-to-map'), ('Graph SLAM', 'keyframes, loop closures')]
    for i, (a, s) in enumerate(algs):
        o += box(222, 52 + i * 52, 140, 42, a, s, 'n', 12)
    o += box(380, 52, 140, 94, 'occupancy grid', ('128 x 96 cells, log-odds', 'distance field D', 'one per run'), 'mem', 12)
    o += box(380, 160, 140, 94, 'estimate', ('pose x_t, covariance', 'landmarks / particles', '/ pose graph'), 'cpu', 12)
    o += box(222, 268, 298, 80, 'SLAM engine (FPGA)', ('ray casting, map update, distance field,', 'correlative matching, statistics, frontiers,',
                                                         'information gain, FP32 vector unit'), 'hw', 12)
    o += path([(170, 245), (205, 245)])
    o += group(570, 22, 230, 340, 'active SLAM: choose where to go', 'ctl')
    o += box(585, 52, 200, 58, '1. candidate goals', ('frontier clusters,', 'revisit places (loop closing)'), 'n', 12)
    o += box(585, 126, 200, 72, '2. utility', ('P1 nearest frontier', 'P2 information gain - cost', 'P3 + uncertainty (D-opt)'), 'n', 12)
    o += box(585, 214, 200, 58, '3. path and control', ('BFS on the free cells,', 'pure pursuit'), 'n', 12)
    o += box(585, 288, 200, 58, 'stop', ('no frontier with gain left,', 'entropy rate small, budget'), 'n', 12)
    o += path([(685, 110), (685, 126)]) + path([(685, 198), (685, 214)]) + path([(685, 272), (685, 288)])
    o += path([(535, 160), (570, 160)])
    o += label(538, 150, 'map, x_t, Sigma', BLU, 10.5)
    o += path([(785, 243), (805, 243), (805, 385), (8, 385), (8, 86), (20, 86)], INK)
    o += label(300, 378, 'velocity command (v, omega) every 0.2 s', SUB, 11)
    return svg(W, H, o)


# ---------------------------------------------------------------- SoC
def fig_soc():
    W, H = 820, 560
    o = ''
    o += group(110, 20, 600, 485, 'GW2A-LV18PG256C8/I7  ·  clk_sys 45 MHz, one clock domain', 'g')
    o += box(10, 40, 80, 44, '27 MHz', 'oscillator H11', 'ext', 11)
    o += box(10, 104, 80, 70, 'keys, DIP', ('Key1-3, SW0-4', 'encoder', '(PMOD0)'), 'ext', 10.5)
    o += box(10, 194, 80, 50, 'BL702', 'USB-UART', 'ext', 11)
    o += box(10, 264, 80, 44, 'LEDs', 'LED2-5', 'ext', 11)
    o += box(735, 60, 75, 70, 'LCD', ('480 x 272', 'RGB565'), 'ext', 11.5)
    o += box(130, 46, 96, 40, 'rPLL', '27 -> 45 MHz', 'n', 11)
    o += box(130, 104, 96, 60, 'sync, encoder', ('2-flop sync,', 'quadrature,', 'debounce'), 'ctl', 10.5)
    o += box(130, 182, 96, 50, 'UART', ('115200 8N1', 'TX FIFO 16'), 'ctl', 10.5)
    o += path([(90, 62), (130, 66)]) + path([(90, 134), (130, 134)]) + path([(90, 219), (130, 207)], start=True)
    o += path([(130, 284), (90, 284)])
    o += box(130, 250, 96, 140, 'PicoRV32', ('RV32IMC', '45 MHz', 'firmware', 'fw/*.c'), 'cpu', 13)
    o += path([(178, 164), (178, 182)], head=False) + path([(178, 232), (178, 250)], head=False)
    mems = [('RAM 48 KB', 'code, data, stack'), ('display list', '2 x 256 x 128 bit'), ('gdata', '2 x 768 x 32 bit'),
            ('I/O', 'keys, LEDs, UART, palette')]
    for i, (a, s) in enumerate(mems):
        yy = 46 + i * 54
        o += box(290, yy, 150, 44, a, s, 'mem' if i < 3 else 'n', 11.5)
    o += line(260, 68, 260, 440, INK, 1.4)
    o += path([(226, 320), (260, 320)], INK, head=False)
    for i in range(4):
        o += path([(260, 68 + i * 54), (290, 68 + i * 54)])
    o += label(132, 455, 'CPU bus', SUB, 10.5) + label(132, 469, '(valid / ready)', SUB, 10.5)
    o += group(470, 36, 230, 228, 'gpu: line renderer', 'ctl')
    o += box(485, 62, 200, 34, 'sequencer', 'walks the list, 1 pixel / clock', 'n', 11)
    o += box(485, 104, 200, 40, 'pixel pipelines', 'shape, arc, text, icon, span, MAP', 'n', 11)
    o += box(485, 152, 96, 44, 'line buffers', '2 x 512', 'mem', 10.5)
    o += box(589, 152, 96, 44, 'LCD timing', '9 MHz pixels', 'n', 10.5)
    o += box(485, 204, 200, 46, 'map fetch', ('row buffers 3 x 128, classify,', 'frontier flag, 16-colour palette'), 'ctl', 10.5)
    o += path([(440, 122), (470, 122)]) + path([(440, 176), (470, 176)])
    o += path([(700, 174), (720, 174), (720, 100), (735, 100)])
    o += group(290, 290, 410, 200, 'slam: SLAM engine (0x5000_0000, 0x6000_0000, 0x7000_0000)', 'hw')
    o += box(305, 318, 115, 74, 'control', ('registers, jobs,', 'scan buffer,', 'slice table'), 'hw', 11.5)
    o += box(430, 318, 130, 74, 'grid RAM', ('128 x 96 x 9 bit', '{T, D, L}', '6 BSRAM, 2 ports'), 'mem', 11)
    o += box(570, 318, 120, 74, 'units', ('ray caster, LF,', 'matcher, stats,', 'Gaussian'), 'hw', 11.5)
    o += box(305, 404, 115, 72, 'arbiter', ('port A: units /', 'map fetch / CPU'), 'ctl', 11)
    o += box(430, 404, 130, 72, 'VRAM', ('1024 x 32 bit', 'state, lists, scores', '2 BSRAM'), 'mem', 11)
    o += box(570, 404, 120, 72, 'vector FPU', ('FP32 multiply-add', 'RANK1, GEMV'), 'hw', 11.5)
    o += path([(260, 440), (305, 440)])
    o += path([(495, 290), (495, 260), (585, 260), (585, 250)], BLU, dash='5 3')
    o += label(500, 282, 'map rows', BLU, 10)
    o += legend(120, 535, [('cpu', 'CPU'), ('hw', 'SLAM engine'), ('ctl', 'renderer, I/O'), ('mem', 'memory'), ('ext', 'on the board')], 136)
    return svg(W, H, o)


# ---------------------------------------------------------------- tool flow
def fig_toolflow():
    W, H = 820, 400
    o = ''
    cols = [20, 220, 420, 620]
    o += box(cols[0], 30, 170, 56, 'tools/worlds.py', ('4 scenarios: geometry,', 'start poses, pillars'), 'n', 12, mono=True)
    o += box(cols[1], 30, 170, 56, 'doc/slamref.py', ('reference model', '(NumPy)'), 'n', 12, mono=True)
    o += box(cols[2], 30, 170, 56, 'tools/gen_tables.py', ('LUTs: entropy, w[D],', 'sin, 1/x seeds'), 'n', 12, mono=True)
    o += box(cols[3], 20, 180, 76, 'generated', ('fw/worlds.c, fw/tables.c', 'rtl/init_*.vh', 'host/tables.h'), 'mem', 12)
    o += path([(190, 58), (220, 58)]) + path([(390, 58), (420, 58)]) + path([(590, 58), (620, 58)])
    o += box(cols[0], 140, 170, 56, 'fw/*.c', ('clang -Oz -flto', 'rv32imc, ilp32, no libc'), 'cpu', 12, mono=True)
    o += box(cols[1], 140, 170, 56, 'firmware.bin', ('<= 43 KB of 48 KB', 'bin2hex, gen_init'), 'cpu', 12, mono=True)
    o += box(cols[2], 140, 170, 56, 'rtl/*.v + init_*.vh', ('yosys synth_gowin,', 'nextpnr, gowin_pack'), 'hw', 12, mono=True)
    o += box(cols[3], 140, 180, 56, 'slamlab.fs', ('Fmax >= 67.5 MHz', 'openFPGALoader'), 'ext', 12, mono=True)
    o += path([(190, 168), (220, 168)]) + path([(390, 168), (420, 168)]) + path([(590, 168), (620, 168)])
    o += path([(710, 96), (710, 120), (505, 120), (505, 140)], GRN)
    o += box(cols[0], 260, 170, 56, 'host/slam_model.c', ('SLAM engine model', 'bit-exact'), 'ctl', 12, mono=True)
    o += box(cols[1], 260, 170, 56, 'host/raster.c', ('renderer model', 'bit-exact (+ MAP)'), 'ctl', 12, mono=True)
    o += box(cols[2], 250, 170, 76, 'Verilator', ('tb_slam, tb_gpu, tb_soc', 'RTL against', 'the models'), 'ctl', 12)
    o += box(cols[3], 250, 180, 76, 'PC and browser', ('slam_host (Bench runs)', 'slamlab_demo.html', '(WebAssembly)'), 'ctl', 12)
    o += path([(190, 288), (220, 288)], BLU) + path([(390, 288), (420, 288)], BLU) + path([(590, 288), (620, 288)], BLU)
    o += path([(305, 196), (305, 228), (505, 228), (505, 250)], BLU, dash='4 3')
    o += label(312, 222, 'the same firmware', BLU, 11)
    o += legend(20, 372, [('n', 'Python'), ('cpu', 'firmware'), ('hw', 'hardware'), ('ctl', 'models, simulation'), ('mem', 'generated'), ('ext', 'board')], 130)
    return svg(W, H, o)


# ---------------------------------------------------------------- board connections
def fig_board():
    W, H = 820, 430
    o = ''
    o += group(20, 20, 500, 390, 'Tang Primer 20K dock', 'g')
    o += group(180, 60, 195, 200, 'SOM (SODIMM 204)', 'cpu')
    o += box(195, 90, 165, 70, 'GW2A-LV18', ('PG256C8/I7', '20 736 LUT4, 46 BSRAM'), 'cpu', 12)
    o += box(195, 172, 78, 38, '27 MHz', 'H11', 'ext', 10.5)
    o += box(282, 172, 78, 38, 'SPI flash', 'bitstream', 'mem', 10.5)
    o += box(195, 218, 165, 32, 'DDR3 128 MB', '', 'g', 10.5)
    o += box(30, 60, 130, 62, 'BL702', ('USB-JTAG,', 'UART M11 / T13'), 'ext', 11)
    o += box(30, 140, 130, 92, 'keys', ('Key0 T10: reset', 'Key1 T3, Key2 T2,', 'Key3 D7 (1.5 V)', 'Key4 B10: reconfig'), 'ext', 10.5)
    o += box(30, 250, 130, 62, 'DIP SW0-4', ('C7 E9 E8 T4 T5', '(1.5 V banks)'), 'ext', 10.5)
    o += box(30, 330, 130, 62, 'LEDs', ('LED2-5: N16 N14', 'L14 L16 (low = on)'), 'ext', 10.5)
    o += box(390, 60, 115, 120, 'RGB LCD FPC J7', ('40 pin, 5-6-5 bits', 'to R3-7, G2-7, B3-7', 'CLK R9, DE E15', 'HS A15, VS D14', 'BL E10'), 'ext', 10.5)
    o += box(390, 200, 115, 100, 'PMOD0 J14', ('encoder A: T8 (7)', 'B: P8 (8), SW: R8 (9)', '(MIC array FPC J15', 'not fitted)'), 'ext', 10.5)
    o += box(390, 320, 115, 72, 'not used', ('HDMI, camera, USB', 'OTG, Ethernet, audio'), 'g', 10.5)
    for y in (90, 186, 280, 360):
        o += path([(160, y), (180, y if y < 260 else 250)], INK, head=False)
    o += path([(370, 120), (390, 120)], INK, head=False) + path([(370, 240), (390, 240)], INK, head=False)
    # LCD and encoder
    o += box(560, 40, 240, 120, '4.3" LCD 480 x 272', ('RGB565 parallel, DE + H/V sync', '9 MHz pixel clock', '57.7 frames per second', 'backlight: LP3320 driver, EN = 1'), 'ext', 11.5)
    o += path([(505, 110), (560, 100)])
    o += box(560, 190, 240, 100, 'KY-040 encoder', ('A, B, SW: contacts to ground', '+ to 3V3 of PMOD0,', 'GND to GND (check the dock', 'silkscreen for the power pins)'), 'ext', 11)
    o += path([(560, 240), (505, 250)])
    o += box(560, 316, 240, 76, 'PC (USB-C)', ('JTAG: openFPGALoader', 'UART: logs, Bench CSV'), 'ext', 11)
    o += path([(560, 352), (530, 352), (530, 404), (14, 404), (14, 92), (30, 92)], BLU, dash='5 3', head=False)
    return svg(W, H, o)


# ---------------------------------------------------------------- address map
def fig_addrmap():
    W, H = 820, 360
    o = ''
    rows = [('0x0000_0000', 'RAM', '48 KB: code, data, stack (top 0xC000)', 'mem'),
            ('0x1000_0000', 'display list', '2 banks x 256 commands x 4 words', 'mem'),
            ('0x2000_0000', 'gdata', '2 banks x 768 words', 'mem'),
            ('0x3000_0000', 'I/O', 'frame, keys, cycles, encoder, UART, LEDs, DIP, map mode, palettes', 'n'),
            ('0x5000_0000', 'engine registers', '0x000 registers, 0x200 scan buffer, 0x400 slice table', 'hw'),
            ('0x6000_0000', 'VRAM', '1024 x 32 bit: state, candidate lists, scores, frontier list', 'mem'),
            ('0x7000_0000', 'grid window', '12 288 cells, one word each: {T, D, L}; 48 KB', 'mem')]
    for i, (a, n, d, k) in enumerate(rows):
        y = 20 + i * 46
        o += text(110, y + 19, a, 12, 'end', fill=CRIM, mono=True)
        o += box(125, y, 170, 38, n, '', k, 12.5)
        o += text(310, y + 19, d, 11.5, 'start', fill=SUB)
    o += text(110, 352, 'region = addr[31:28]', 11, 'end', fill=SUB)
    o += text(310, 352, 'regions 4 and 8-15 are free; a read of a free region returns 0', 11, 'start', fill=SUB)
    return svg(W, H, o)


# ---------------------------------------------------------------- block RAM budget
BRAM = [('CPU RAM 48 KB', 24, 'cpu'), ('display list', 4, 'ctl'), ('gdata', 3, 'ctl'), ('fonts, icons', 4, 'ctl'),
        ('line buffers', 2, 'ctl'), ('grid {T, D, L}', 6, 'hw'), ('VRAM', 2, 'hw'), ('spare', 1, 'g')]


def fig_bsram():
    W, H = 820, 160
    o = ''
    x, y, bw = 20, 40, 780 / 46
    for n, k, kind in BRAM:
        fill, st = PAL[kind]
        for i in range(k):
            o += rect(x + i * bw + 1, y, bw - 2, 40, fill, st, 2, 1, dash='3 2' if kind == 'g' else None)
        idx = [q[0] for q in BRAM].index(n)
        yy = y + 56 + (16 * (idx % 2) if k < 5 else 0)
        o += text(x + k * bw / 2, yy, f'{n} ({k})', 10, fill=INK)
        x += k * bw
    o += text(20, 22, '46 block RAMs of 18 Kbit (2 KB): 45 used', 12, 'start', 'bold')
    o += text(800, 22, 'Diffusion Policy Lab on the Tang Nano 20K: 43 used', 11, 'end', fill=SUB)
    o += text(20, 148, 'Distributed RAM (RAM16SDP4) for the scan buffer (128 x 17), the slice table (32 x 32), the map row buffers and the '
                       'small register files.', 10.5, 'start', fill=SUB)
    return svg(W, H, o)


# ---------------------------------------------------------------- the SLAM engine
def fig_engine():
    W, H = 820, 610
    o = ''
    o += group(10, 10, 800, 590, 'slam: SLAM engine', 'g')
    o += box(30, 40, 150, 120, 'register file', ('CMD, STATUS, CYCLES', 'pose (x, y, cos, sin)', 'beams, ranges, log-odds', 'match window', 'VFU descriptors'), 'ctl', 11.5)
    o += box(30, 176, 150, 70, 'scan buffer', ('128 x {hit, range Q7.8}', 'endpoints (x, y)'), 'mem', 11)
    o += box(30, 262, 150, 56, 'slice table', '32 x {cos, sin} Q1.14', 'mem', 11)
    o += box(30, 334, 150, 70, 'job sequencer', ('decodes CMD, starts', 'a unit, counts clocks,', 'sets DONE'), 'hw', 11.5)
    o += box(30, 420, 150, 70, 'Gaussian', ('xorshift32, sum of', '4 bytes: N(0, 1) Q10'), 'hw', 11)
    o += path([(105, 160), (105, 176)], head=False)
    # units
    units = [('RCU: ray caster', ('DDA, 1 cell / clock', 'SIMSCAN, INTEGRATE,', 'GAIN, beam setup divider')),
             ('LFB: distance field', ('two raster passes,', 'chamfer 2-3, 3 bits')),
             ('CSM: matcher', ('rotate 2 pts / clock,', '2 lookups / clock, argmax')),
             ('GSU: statistics', ('counts, entropy sum,', 'frontier list, accuracy')),
             ('VFU: vector FPU', ('FP32 a*b, c + p, RNE', 'RANK1, GEMV, AXPY'))]
    for i, (a, s) in enumerate(units):
        o += box(230, 40 + i * 92, 200, 76, a, s, 'hw', 12)
        o += path([(180, 369), (205, 369), (205, 78 + i * 92), (230, 78 + i * 92)], CRIM, 1.1, head=True) if i == 0 else \
             path([(205, 78 + i * 92), (230, 78 + i * 92)], CRIM, 1.1)
    o += line(205, 78, 205, 446, CRIM, 1.1)
    o += label(186, 392, 'start', CRIM, 10, 'end')
    # arbiter and memories
    o += box(480, 40, 140, 120, 'grid arbiter', ('port A: unit / fetch /', 'CPU window', 'port B: unit', 'fetch stalls the', 'units (ce = 0)'), 'ctl', 11.5)
    o += box(660, 40, 130, 210, 'grid RAM', ('6 x BSRAM', '2048 x 9', '', 'cell = 128 y + x', 'block = cell >> 11', '', 'word {T, D, L}', '9 bits'), 'mem', 12)
    o += path([(620, 80), (660, 80)], GRN, start=True) + path([(620, 130), (660, 130)], GRN, start=True)
    o += label(626, 72, 'A', GRN, 11) + label(626, 122, 'B', GRN, 11)
    for i in range(4):
        o += path([(430, 78 + i * 92), (455, 78 + i * 92), (455, 100), (480, 100)], GRN, 1.1, head=(i == 0), start=False)
    o += line(455, 100, 455, 354, GRN, 1.1)
    o += box(480, 300, 140, 76, 'map fetch port', ('from gpu: row r', '128 + 4 clocks', 'every 2 lines'), 'ctl', 11)
    o += path([(550, 300), (550, 160)], BLU, dash='4 3')
    o += box(480, 408, 140, 92, 'VRAM port', ('A: VFU read / CPU', 'B: VFU write,', 'unit results', '(scores, lists)'), 'ctl', 11)
    o += box(660, 408, 130, 92, 'VRAM', ('1024 x 32', '2 x BSRAM 512 x 36', 'float, int16, lists'), 'mem', 12)
    o += path([(620, 454), (660, 454)], GRN, start=True)
    o += path([(430, 446), (480, 446)], GRN, start=True)
    o += path([(430, 262), (465, 262), (465, 470), (480, 470)], GRN, 1.1)
    o += path([(430, 170), (445, 170), (445, 540), (180, 540), (180, 200)], PUR, dash='4 3')
    o += label(300, 556, 'RCU writes ranges and hits; CSM reads endpoints', PUR, 10.5)
    o += box(660, 270, 130, 110, 'tables', ('w[D]: 8 x 8 bit', 'H(L): 32 x 8 bit', 'sin: 256 x 16', '(quarter wave)', 'LUTs'), 'n', 11)
    o += legend(30, 580, [('hw', 'datapath unit'), ('mem', 'memory'), ('ctl', 'control, ports'), ('n', 'tables')], 150)
    return svg(W, H, o)


# ---------------------------------------------------------------- the cell word
def fig_cellword():
    W, H = 820, 250
    o = ''
    x0, y0, cw = 60, 46, 62
    fields = [('T', 1, AMB_F, AMB, 'truth wall'), ('D', 3, GRN_F, GRN, 'distance, half cells, sat. 7'),
              ('L', 5, CRIM_F, CRIM, 'log-odds, Q2.2 nat, signed')]
    bit = 8
    x = x0
    for n, wdt, f, st, d in fields:
        for i in range(wdt):
            o += rect(x + i * cw, y0, cw, 40, f, st, 0, 1.2)
            o += text(x + i * cw + cw / 2, y0 - 12, str(bit), 11, fill=SUB, mono=True)
            bit -= 1
        o += text(x + wdt * cw / 2, y0 + 20, n, 15, weight='bold', fill=st)
        o += text(x + wdt * cw / 2, y0 + 58, d, 10.5, fill=SUB)
        x += wdt * cw
    o += text(x0 - 10, y0 + 20, 'cell', 12, 'end', 'bold')
    rows = [('T', 'written once per scenario by the CPU (raster of the world); read by SIMSCAN; kept by every other write'),
            ('D', 'written by LFIELD from the occupied cells (L >= 2); read by MATCH, SCORE and the planner (clearance)'),
            ('L', 'INTEGRATE: L <- clamp(L + L_free or L_occ, -14, +14); CLEAR: L <- 0; classes: free <= -2 < unknown < 2 <= occupied')]
    for i, (a, b) in enumerate(rows):
        o += text(x0, 150 + i * 24, a, 12, 'start', 'bold', [AMB, GRN, CRIM][i])
        o += text(x0 + 24, 150 + i * 24, b, 11, 'start', fill=INK)
    o += text(x0, 230, 'One 9-bit word per cell in a 2048 x 9 block RAM: no second memory for the truth or the distance field (Section 5.3).', 11, 'start', fill=SUB)
    return svg(W, H, o)


# ---------------------------------------------------------------- ray caster
def fig_rcu():
    W, H = 820, 380
    o = ''
    o += box(20, 40, 150, 80, 'beam direction', ('u_b from the sine ROM', 'rotated by (cos, sin)', 'of the pose: 4 mult.'), 'hw', 11.5)
    o += box(20, 140, 150, 80, 'setup', ('|dx|, |dy|, signs', 'tDelta = 2^14 / |d|', '20-clock divider'), 'hw', 11.5)
    o += box(20, 240, 150, 80, 'origin', ('cell (ix, iy) =', 'floor(x), floor(y)', 'tMax from fractions'), 'hw', 11.5)
    o += path([(95, 120), (95, 140)]) + path([(95, 220), (95, 240)])
    o += group(200, 24, 380, 320, 'walk: one cell per clock', 'hw')
    o += box(220, 54, 160, 60, 'compare', ('tMaxX < tMaxY ?', 'step x or step y'), 'n', 11.5)
    o += box(400, 54, 160, 60, 'advance', ('ix += sx, tMaxX += tDx', 'or iy += sy, ...'), 'n', 11.5)
    o += box(220, 140, 160, 60, 'address', ('cell = 128 iy + ix', 'bounds check'), 'n', 11.5)
    o += box(400, 140, 160, 60, 'grid read', ('port A, 1 clock', '{T, D, L}'), 'mem', 11.5)
    o += box(220, 226, 160, 100, 'mode', ('SIMSCAN: stop at T = 1', 'INTEGRATE: L + L_free,', 'stop at range r_b', 'GAIN: sum H(L), stop', 'at L >= 2'), 'n', 11)
    o += box(400, 226, 160, 100, 'result', ('range t (Q7.8 cells)', '+ sigma z (SIMSCAN)', 'hit flag', 'gain sum (GAIN)', 'write port B (INTEGRATE)'), 'n', 11)
    o += path([(380, 84), (400, 84)]) + path([(480, 114), (480, 128), (300, 128), (300, 140)])
    o += path([(380, 170), (400, 170)]) + path([(480, 200), (480, 213), (300, 213), (300, 226)])
    o += path([(380, 276), (400, 276)])
    o += path([(560, 84), (575, 84), (575, 40), (300, 40), (300, 54)], CRIM, dash='4 3')
    o += path([(170, 180), (220, 84)], INK) + path([(170, 280), (220, 170)], INK)
    o += box(610, 40, 190, 110, 'beam pipeline', ('setup of beam b + 1 runs', 'while beam b walks:', 'a beam costs', 'max(cells + 4, 22) clocks'), 'ctl', 11.5)
    o += box(610, 170, 190, 80, 'scan buffer', ('128 x {hit, range}', 'endpoints for MATCH:', 'r (cos b, sin b)'), 'mem', 11.5)
    o += path([(560, 276), (590, 276), (590, 210), (610, 210)])
    o += box(610, 270, 190, 70, 'Gaussian', ('z ~ N(0, 1), Q10', 'sigma Q8.8 cells'), 'hw', 11.5)
    o += label(20, 366, 'Amanatides-Woo traversal: every cell a beam crosses is visited exactly once, so INTEGRATE needs no visited marks.', SUB, 10.5)
    return svg(W, H, o)


# ---------------------------------------------------------------- chamfer masks
def fig_lfb():
    W, H = 820, 256
    o = ''
    def mask(x0, y0, vals, title, sub):
        out = text(x0 + 75, y0 - 14, title, 12, weight='bold')
        for j in range(3):
            for i in range(3):
                v = vals[j][i]
                f = WHITE if v is None else (CRIM_F if v == 'c' else GRN_F)
                st = '#C9CED3' if v is None else (CRIM if v == 'c' else GRN)
                out += rect(x0 + i * 50, y0 + j * 50, 50, 50, f, st, 0, 1.2)
                if v is not None:
                    out += text(x0 + i * 50 + 25, y0 + j * 50 + 25, 'D' if v == 'c' else f'+{v}', 14, weight='bold', fill=st)
        out += text(x0 + 75, y0 + 166, sub, 10.5, fill=SUB)
        return out
    o += mask(40, 40, [[3, 2, 3], [2, 'c', None], [None, None, None]], 'forward pass', 'row by row, x = 0 .. 127')
    o += mask(260, 40, [[None, None, None], [None, 'c', 2], [3, 2, 3]], 'backward pass', 'row by row, x = 127 .. 0')
    o += box(470, 40, 335, 160, 'per clock', ('D(x, y) = min(D0, neighbours + 2 or 3),', 'saturating at 7; D0 = 0 if L >= 2, else 7', '',
                                             'the row above (below) comes from a', '128 x 3 bit row buffer, the left (right)', 'neighbour from a register: one read and',
                                             'one write per cell, 2 x 12 288 cells'), 'n', 11)
    o += text(40, 236, '2 (orthogonal) and 3 (diagonal) half cells approximate 1 and 1.41 cells (error < 8 %).', 10.5, 'start', fill=SUB)
    return svg(W, H, o)


# ---------------------------------------------------------------- matcher
def fig_csm():
    W, H = 820, 420
    o = ''
    o += box(20, 40, 150, 70, 'scan buffer', ('64 endpoints (px, py)', 'Q7.8 cells'), 'mem', 11.5)
    o += box(20, 140, 150, 70, 'slice table', ('cos k, sin k', 'k = 0 .. n_theta - 1'), 'mem', 11.5)
    o += box(210, 40, 170, 170, 'ROTATE', ('2 endpoints / clock,', '8 multipliers:', '', "ex = x0 + c px - s py", "ey = y0 + s px + c py", '', 'into the endpoint', 'RAM 2 x 32 x 32'), 'hw', 11.5)
    o += path([(170, 75), (210, 100)]) + path([(170, 175), (210, 150)])
    o += group(410, 24, 390, 270, 'TRANSLATE: for every (i, j) of the window', 'hw')
    o += box(425, 54, 170, 60, 'lane A', ('ex + i step, ey + j step', '-> cell address'), 'n', 11)
    o += box(610, 54, 170, 60, 'lane B', ('the next endpoint', '-> cell address'), 'n', 11)
    o += box(425, 130, 355, 44, 'grid RAM: port A and port B, D field (3 bits)', '', 'mem', 11.5)
    o += box(425, 190, 170, 40, 'w[D_A] + w[D_B]', '', 'n', 11.5)
    o += box(610, 190, 170, 40, 'acc += ; 32 clocks', '', 'n', 11.5)
    o += box(425, 244, 355, 40, 'argmax, second best, optional score store (VRAM)', '', 'n', 11)
    o += path([(510, 114), (510, 130)]) + path([(695, 114), (695, 130)]) + path([(510, 174), (510, 190)])
    o += path([(595, 210), (610, 210)]) + path([(695, 230), (695, 244)])
    o += path([(380, 125), (425, 84)])
    o += box(20, 240, 360, 160, 'job MATCH', ('pose prediction (x0, y0, theta0), n_theta slices,', 'window n_x x n_y, translation step (Q4.8 cells)', '',
                                             'clocks = 28 + n_theta (P/2 + 10 + n_x n_y P/2)', 'P = 64 points: 32 clocks per candidate',
                                             '9 x 13 x 13 = 1 521 candidates: 49 078 clocks = 1.09 ms'), 'ctl', 11)
    o += box(410, 316, 390, 84, 'outputs', ('BEST: slice, i, j, score; SECOND: score of the best', 'candidate more than 2 steps away (ambiguity)',
                                            'SCORES (optional): all n_theta n_x n_y sums -> VRAM (covariance)'), 'ctl', 11)
    return svg(W, H, o)


# ---------------------------------------------------------------- statistics unit
def fig_gsu():
    W, H = 820, 260
    o = ''
    for j in range(3):
        for i in range(5):
            f = WHITE
            if j == 1 and i == 2:
                f = GRN_F
            o += rect(40 + i * 40, 40 + j * 40, 40, 40, f, '#9AA0A6', 0, 1)
    o += text(140, 100, 'c', 13, weight='bold', fill=GRN)
    o += text(140, 60, 'n', 12, fill=SUB) + text(140, 140, 's', 12, fill=SUB) + text(100, 100, 'w', 12, fill=SUB) + text(180, 100, 'e', 12, fill=SUB)
    o += text(140, 176, 'rows y-1, y, y+1: 2-bit classes in', 10.5, fill=SUB) + text(140, 190, 'two 128-entry row buffers', 10.5, fill=SUB)
    o += box(270, 30, 250, 180, 'per cell, one clock', ('class: free / unknown / occupied', 'counts n_free, n_unk, n_occ',
                                                         'entropy sum += H(L) (LUT, 32 x 8 bit)', '',
                                                         'frontier: c free and n, s, w or e unknown', '-> append (x, y) to the VRAM list',
                                                         '(up to 512 entries)', '', 'with T: TP, FP, FN, TN counts'), 'hw', 11)
    o += box(560, 30, 240, 180, 'results', ('N_FREE, N_UNK, N_OCC', 'H_SUM (bits, Q.7)', 'N_FRONT, list in VRAM', 'TP, FP, FN (accuracy)',
                                            'coverage = (TN + TP) / known truth', '', 'clocks: 12 288 + 2 x 128 + 24'), 'ctl', 11)
    o += path([(240, 100), (270, 100)]) + path([(520, 120), (560, 120)])
    o += text(40, 236, 'The same 3-row window marks the frontier cells on the screen: the map fetch unit of the renderer classifies the rows it fetches.', 10.5, 'start', fill=SUB)
    return svg(W, H, o)


# ---------------------------------------------------------------- vector FPU
def fig_vfu():
    W, H = 820, 330
    o = ''
    st = [('RD', 'VRAM read', 'C(i,j); v_j from the', 'local RF (32 x 32)'), ('M1', 'unpack', 'signs, exponents', 'a u_i: once per row'),
          ('M2', '24 x 24', '2 MULT18X18', '+ 1 MULT9X9'), ('M3', 'normalise', 'round (RNE)', 'p = a u_i v_j'),
          ('A1', 'align', 'swap, exp. diff.', 'shift <= 26'), ('A2', 'add', '27-bit', 'sticky bit'),
          ('A3', 'normalise', 'leading zeros', 'shift left'), ('A4', 'round', 'RNE, FTZ', 'write C(i,j)')]
    for i, (a, b, c, d) in enumerate(st):
        x = 20 + i * 98
        o += box(x, 50, 88, 96, a, (b, c, d), 'hw' if 0 < i < 7 else 'mem', 11.5)
        if i:
            o += path([(x - 10, 98), (x, 98)])
    o += text(20, 26, 'RANK1 C <- C + alpha u v^T: one element per clock, 8-stage pipeline', 12, 'start', 'bold')
    o += box(20, 176, 380, 128, 'operations', ('RANK1  C(m x n, ld) += alpha u v^T       m n + 2 m + 14', 'GEMV   y(m) = beta y + A(m x n, ld) x     m (max(n, 8) + 6) + 16',
                                               'AXPY   y += alpha x                     n + 14', '', 'float32, round to nearest even, flush to zero,',
                                               'multiply rounded, then the add rounded: c + a*b in C'), 'ctl', 11, mono=False)
    o += box(420, 176, 380, 128, 'GEMV accumulation', ('a dot product needs the previous sum: the adder has', '4 stages, so 8 partial sums rotate (j mod 8),',
                                                       'then a 3-level tree adds them (6 clocks per row);', 'the C model sums in the same order.',
                                                       '', 'VRAM: port A reads, port B writes: 1 element / clock'), 'ctl', 11)
    return svg(W, H, o)


# ---------------------------------------------------------------- EKF covariance and update
def fig_ekf():
    W, H = 820, 300
    o = ''
    n = 15
    s = 15
    x0, y0 = 40, 40
    for j in range(n):
        for i in range(n):
            if i < 3 and j < 3:
                f, st = PUR_F, PUR
            elif i < 3 or j < 3:
                f, st = BLU_F, BLU
            elif (i - 3) // 2 == (j - 3) // 2:
                f, st = AMB_F, AMB
            else:
                f, st = '#F4F5F6', '#C9CED3'
            o += rect(x0 + i * s, y0 + j * s, s, s, f, st, 0, 0.6)
    o += rect(x0 + 7 * s, y0, 2 * s, n * s, 'none', CRIM, 0, 2)
    o += rect(x0, y0 + 7 * s, n * s, 2 * s, 'none', CRIM, 0, 2)
    o += text(x0 + n * s / 2, y0 - 14, 'P (n x n), n = 3 + 2 N', 11.5, weight='bold')
    o += text(x0 + n * s / 2, y0 + n * s + 16, 'robot (3), landmark blocks (2 x 2)', 10.5, fill=SUB)
    o += text(x0 + 8 * s, y0 + n * s + 32, 'observing landmark 3: columns read for W = P H^T', 10.5, fill=CRIM)
    steps = [('1  W = P H^T', 'H: 5 non-zero columns; 2 GEMV (n x 5)', 'VFU', 2 * R.clk_gemv(27, 5)),
             ('2  S = H W + Q, S^-1', '2 x 2 on the CPU', 'CPU', None),
             ('3  K = W S^-1 = V', 'n x 2 on the CPU (4 n mult.)', 'CPU', None),
             ('4  mu += V nu', 'n x 2', 'VFU', R.clk_gemv(27, 2)),
             ('5  P -= v1 w1^T + v2 w2^T', 'two RANK1 over n x n', 'VFU', 2 * R.clk_rank1(27, 27))]
    for i, (a, b, c, k) in enumerate(steps):
        y = 50 + i * 46
        o += box(330, y, 230, 38, a, '', 'hw' if c == 'VFU' else 'cpu', 11.5)
        o += text(575, y + 13, b, 10.5, 'start', fill=SUB)
        o += text(575, y + 29, f'{c}' + (f': {k} clocks (n = 27)' if k else ''), 10.5, 'start', fill=CRIM if c == 'VFU' else PUR)
    return svg(W, H, o)


# ---------------------------------------------------------------- pose graph
def fig_graph():
    W, H = 820, 280
    o = ''
    import random
    rnd = random.Random(3)
    pts = []
    for k in range(18):
        a = 2 * math.pi * k / 18
        pts.append((220 + 150 * math.cos(a) + rnd.uniform(-6, 6), 140 + 90 * math.sin(a) + rnd.uniform(-6, 6)))
    drift = [(x + k * 2.8, y - k * 1.4) for k, (x, y) in enumerate(pts)]
    o += poly(drift + [drift[0]][:0], '#C9CED3', 1.2, dash='3 3')
    for k in range(17):
        o += line(pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1], BLU, 1.6)
    o += line(pts[17][0], pts[17][1], pts[0][0], pts[0][1], CRIM, 2.2, '6 3')
    o += line(pts[16][0], pts[16][1], pts[1][0], pts[1][1], CRIM, 1.6, '6 3')
    for k, (x, y) in enumerate(pts):
        o += circle(x, y, 6, PUR_F if k else CRIM_F, PUR if k else CRIM, 1.4)
    o += label(pts[0][0] + 10, pts[0][1] + 4, 'x_0 (fixed)', CRIM, 10.5)
    o += label(330, 30, 'loop closures (MATCH, wide window)', CRIM, 10.5)
    o += label(30, 266, 'grey: the chain before the optimisation (drift)', SUB, 10.5)
    o += box(450, 30, 350, 220, 'Graph SLAM in SLAM Lab', ('nodes: keyframes every 0.5 m or 15 degrees (<= 48)', 'edges: consecutive matches (scan to map)',
                                                          '+ loop closures: MATCH +-0.5 m, +-9 degrees', 'around an old keyframe; accepted if the score',
                                                          'is high and the second best is far below', '', 'optimisation: Gauss-Newton, sparse 3 x 3 blocks,',
                                                          'preconditioned CG on the CPU', 'then CLEAR + INTEGRATE of every keyframe scan',
                                                          '(48 x 64 beams on the engine: 0.12 M clocks)'), 'n', 11)
    return svg(W, H, o)


# ---------------------------------------------------------------- firmware structure
def fig_fw():
    W, H = 820, 430
    o = ''
    o += box(330, 20, 160, 50, 'main.c', ('frame loop', 'pages, input'), 'cpu', 12, mono=True)
    o += group(20, 96, 380, 300, 'estimation and planning', 'cpu')
    o += box(36, 126, 170, 48, 'sim.c', 'world, robot, sensors', 'n', 11.5, mono=True)
    o += box(214, 126, 170, 48, 'slam.c', 'common step, metrics', 'n', 11.5, mono=True)
    o += box(36, 186, 82, 48, 'ekf.c', 'EKF', 'n', 11, mono=True)
    o += box(124, 186, 82, 48, 'fast.c', 'FastSLAM 2', 'n', 11, mono=True)
    o += box(214, 186, 82, 48, 'grid.c', 'CSM', 'n', 11, mono=True)
    o += box(302, 186, 82, 48, 'graph.c', 'pose graph', 'n', 11, mono=True)
    o += box(36, 246, 170, 48, 'explore.c', 'frontiers, utility, BFS', 'n', 11.5, mono=True)
    o += box(214, 246, 170, 48, 'drive.c', 'pure pursuit, safety', 'n', 11.5, mono=True)
    o += box(36, 306, 170, 48, 'eng.c', 'engine driver, jobs', 'hw', 11.5, mono=True)
    o += box(214, 306, 170, 48, 'fmath.c', 'sin, cos, atan2, sqrt, exp, log', 'n', 10.5, mono=True)
    o += group(420, 96, 380, 300, 'user interface (from Diffusion Policy Lab)', 'ctl')
    o += box(436, 126, 170, 48, 'ui.c', 'controls, focus, tabs', 'n', 11.5, mono=True)
    o += box(614, 126, 170, 48, 'gfx.c, text.c', 'display list, text', 'n', 11.5, mono=True)
    o += box(436, 186, 82, 48, 'pg_explore', '', 'n', 10, mono=True)
    o += box(524, 186, 82, 48, 'pg_match', '', 'n', 10, mono=True)
    o += box(614, 186, 82, 48, 'pg_state', '', 'n', 10, mono=True)
    o += box(702, 186, 82, 48, 'pg_bench', '', 'n', 10, mono=True)
    o += box(436, 246, 82, 48, 'pg_accel', '', 'n', 10, mono=True)
    o += box(524, 246, 82, 48, 'pg_help', '', 'n', 10, mono=True)
    o += box(614, 246, 170, 48, 'view.c', 'map, robot, ellipses', 'n', 11.5, mono=True)
    o += box(436, 306, 170, 48, 'log.c', 'UART: CSV, CRC', 'n', 11.5, mono=True)
    o += box(614, 306, 170, 48, 'tables.c', 'generated', 'mem', 11.5, mono=True)
    o += path([(410, 70), (210, 96)]) + path([(410, 70), (610, 96)])
    o += legend(20, 416, [('cpu', 'firmware'), ('hw', 'engine driver'), ('mem', 'generated data')], 150)
    return svg(W, H, o)


# ---------------------------------------------------------------- one step of each back-end (timeline)
def fig_step(rows):
    """rows: (name, [(lane, label, start_ms, dur_ms)]) lane 0 CPU, 1 engine"""
    W, H = 820, 60 + len(rows) * 74
    o = ''
    x0, sc = 130, 680 / 16.0
    for v in range(0, 17, 2):
        o += line(x0 + v * sc, 30, x0 + v * sc, H - 26, '#E6E9EC', 1)
        o += text(x0 + v * sc, H - 14, f'{v} ms', 10.5, fill=SUB)
    for r, (name, items) in enumerate(rows):
        y = 40 + r * 74
        o += text(x0 - 10, y + 14, name, 12, 'end', 'bold')
        o += text(x0 - 10, y + 30, 'CPU', 10, 'end', fill=PUR) + text(x0 - 10, y + 52, 'engine', 10, 'end', fill=CRIM)
        for lane, lab, s, d in items:
            yy = y + 20 + lane * 22
            kind = 'cpu' if lane == 0 else 'hw'
            f, st = PAL[kind]
            if s >= 16:
                continue
            wd = max(min(d, 16 - s) * sc, 2)
            o += rect(x0 + s * sc, yy, wd, 18, f, st, 2, 1)
            if wd > 34:
                o += text(x0 + s * sc + wd / 2, yy + 9, lab, 9.5, fill=INK)
    return svg(W, H, o)


# ---------------------------------------------------------------- screen mock-ups (480 x 272, drawn at 1.6 x)
def _screen(x0, y0, sc, tabs, active):
    o = rect(x0, y0, 480 * sc, 272 * sc, '#101418', '#4A5056', 4, 2)
    tx = x0 + 4 * sc
    for i, t in enumerate(tabs):
        w = (len(t) * 6.2 + 14) * sc
        o += rect(tx, y0 + 3 * sc, w, 14 * sc, '#C51A4A' if i == active else '#22282E', 'none', 3, 0)
        o += text(tx + w / 2, y0 + 10 * sc, t, 7.2 * sc, fill='#FFFFFF')
        tx += w + 3 * sc
    return o


def fig_ui_explore():
    W, H = 820, 370
    sc = 1.25
    x0, y0 = 10, 10
    o = _screen(x0, y0, sc, ['EXPLORE', 'MATCH', 'STATE', 'BENCH', 'ACCEL', '?'], 0)
    mx, my = x0 + 4 * sc, y0 + 22 * sc
    import figs_data as FD
    L = FD.mapping()
    img = FD.occ_rgb(L)
    f = R.frontiers(L)
    img[f] = (30, 140, 78)
    img = img[::-1]
    o += FD.image(mx, my, 256 * sc, 192 * sc, FD.png(img, 2))
    # overlays: truth outline is in the map; trajectory, robot, ellipse, goal
    cs = 2 * sc
    pts = [(mx + p[0] / R.CELL * cs, my + (R.GH - p[1] / R.CELL) * cs) for p in FD.PATH]
    o += poly(pts, '#FFD34D', 1.6)
    ex, ey = pts[-1]
    o += f'<ellipse cx="{ex}" cy="{ey}" rx="12" ry="7" fill="none" stroke="#FFD34D" stroke-width="1.2" stroke-dasharray="3 2"/>'
    o += circle(ex, ey, 5, '#C51A4A', WHITE, 1.4)
    o += circle(mx + 14 * cs, my + (R.GH - 66) * cs, 5, 'none', '#4FC3F7', 2)
    o += poly([(ex, ey), (ex - 30, ey - 40), (mx + 14 * cs, my + (R.GH - 66) * cs)], '#4FC3F7', 1.2, dash='4 3')
    # side panel
    px = x0 + 266 * sc
    items = [('SLAM', 'Graph'), ('POLICY', 'Info gain'), ('WORLD', 'Rooms'), ('LAYER', 'occupancy'), ('SHOW', 'scan, ellipse'), ('SPEED', 'x 4')]
    for i, (a, b) in enumerate(items):
        yy = y0 + (26 + i * 19) * sc
        o += text(px, yy, a, 7.5 * sc * 0.9, 'start', fill='#9AA4AE')
        o += rect(px + 52 * sc, yy - 7 * sc, 90 * sc, 14 * sc, '#22282E', '#1E8C4E' if i == 1 else '#3A4148', 3, 1.6 if i == 1 else 1)
        o += text(px + 97 * sc, yy, b, 7.8 * sc * 0.9, fill='#FFFFFF')
    o += rect(px + 150 * sc, y0 + 19 * sc, 52 * sc, 22 * sc, '#1E8C4E', 'none', 4, 0) + text(px + 176 * sc, y0 + 30 * sc, 'RUN', 8 * sc * 0.9, fill=WHITE, weight='bold')
    o += rect(px + 150 * sc, y0 + 45 * sc, 52 * sc, 18 * sc, '#22282E', '#3A4148', 4, 1) + text(px + 176 * sc, y0 + 54 * sc, 'RESET', 7 * sc * 0.9, fill=WHITE)
    stats = [('step', '412'), ('ATE', '0.041 m'), ('coverage', '63 %'), ('entropy', '5 210 bits'), ('D-opt', '2.1e-3'), ('loops', '2'), ('engine', '1.9 ms / step')]
    for i, (a, b) in enumerate(stats):
        yy = y0 + (148 + i * 12) * sc
        o += text(px, yy, a, 7 * sc * 0.9, 'start', fill='#9AA4AE') + text(px + 200 * sc, yy, b, 7 * sc * 0.9, 'end', fill='#FFFFFF')
    # mini plots
    gx, gy = x0 + 6 * sc, y0 + 218 * sc
    o += rect(gx, gy, 124 * sc, 48 * sc, '#161B20', '#3A4148', 2, 1) + rect(gx + 130 * sc, gy, 124 * sc, 48 * sc, '#161B20', '#3A4148', 2, 1)
    xs = [gx + 4 * sc + i * 3.8 * sc for i in range(30)]
    o += poly([(x, gy + 44 * sc - 38 * sc * (1 - math.exp(-i / 9))) for i, x in enumerate(xs)], '#1E8C4E', 1.6)
    o += poly([(x + 130 * sc, gy + 42 * sc - (min(i, 20) * 1.4 - (i >= 20) * 22) * sc) for i, x in enumerate(xs)], '#FFD34D', 1.4)
    o += text(gx + 6 * sc, gy + 7 * sc, 'coverage', 6.5 * sc * 0.9, 'start', fill='#9AA4AE')
    o += text(gx + 136 * sc, gy + 7 * sc, 'ATE (loop closure at 270)', 6.5 * sc * 0.9, 'start', fill='#9AA4AE')
    # annotations
    ax = x0 + 480 * sc + 10
    notes = [(y0 + 23, 'page tabs (hold the knob or Key1)'), (y0 + 93, 'map: 128 x 96 cells, 2 px each,'), (y0 + 104, 'MAP layer of the renderer'),
             (y0 + 148, 'frontier cells (green)'), (y0 + 159, 'from the map fetch unit'), (y0 + 210, 'estimate, ellipse, goal, path:'),
             (y0 + 221, 'shapes and spans of the list'), (y0 + 304, 'mini plots: spans')]
    for yy, t in notes:
        o += label(ax, yy, t, SUB, 10.5)
    return svg(W, H, o, panel=False)


def fig_ui_bench():
    W, H = 820, 370
    sc = 1.25
    x0, y0 = 10, 10
    o = _screen(x0, y0, sc, ['EXPLORE', 'MATCH', 'STATE', 'BENCH', 'ACCEL', '?'], 3)
    algs = ['EKF', 'Fast', 'Grid', 'Graph']
    worlds = ['Rooms', 'Loop', 'Pillars', 'Corridor']
    cols = ['#B98EF0', '#4FC3F7', '#FFB74D', '#81C784']
    bx, by = x0 + 10 * sc, y0 + 30 * sc
    o += text(bx, by, 'ATE RMSE (m), policy P2, 8 seeds  [placeholder bars: results come from the runs]', 7 * sc * 0.9, 'start', fill='#9AA4AE')
    import random
    rnd = random.Random(1)
    for w, wn in enumerate(worlds):
        gx = bx + w * 66 * sc
        for a in range(4):
            hgt = rnd.uniform(10, 60) * sc
            o += rect(gx + a * 13 * sc, by + 100 * sc - hgt, 11 * sc, hgt, cols[a], 'none', 1, 0, op=0.35)
        o += text(gx + 26 * sc, by + 110 * sc, wn, 7 * sc * 0.9, fill='#FFFFFF')
    for a in range(4):
        o += rect(bx + a * 60 * sc, by + 122 * sc, 9 * sc, 9 * sc, cols[a], 'none', 1, 0) + text(bx + a * 60 * sc + 14 * sc, by + 127 * sc, algs[a], 7 * sc * 0.9, 'start', fill='#FFFFFF')
    px = x0 + 290 * sc
    items = [('SWEEP', 'SLAM x world'), ('POLICY', 'Info gain'), ('METRIC', 'ATE'), ('SEEDS', '8'), ('STEPS', '1500'), ('UART', 'CSV on')]
    for i, (a, b) in enumerate(items):
        yy = y0 + (30 + i * 19) * sc
        o += text(px, yy, a, 7.5 * sc * 0.9, 'start', fill='#9AA4AE')
        o += rect(px + 52 * sc, yy - 7 * sc, 120 * sc, 14 * sc, '#22282E', '#3A4148', 3, 1)
        o += text(px + 112 * sc, yy, b, 7.8 * sc * 0.9, fill='#FFFFFF')
    o += rect(px, y0 + 148 * sc, 80 * sc, 22 * sc, '#1E8C4E', 'none', 4, 0) + text(px + 40 * sc, y0 + 159 * sc, 'RUN', 8 * sc * 0.9, fill=WHITE, weight='bold')
    stats = [('runs', '57 / 128'), ('steps / s', '410'), ('engine busy', '38 %'), ('time left', '4 min 10 s')]
    for i, (a, b) in enumerate(stats):
        yy = y0 + (186 + i * 13) * sc
        o += text(px, yy, a, 7 * sc * 0.9, 'start', fill='#9AA4AE') + text(px + 172 * sc, yy, b, 7 * sc * 0.9, 'end', fill='#FFFFFF')
    o += text(x0 + 10 * sc, y0 + 200 * sc, 'table: mean, std of ATE, coverage at 500 steps, steps to 90 %, path length, loop closures', 7 * sc * 0.9, 'start', fill='#9AA4AE')
    ax = x0 + 480 * sc + 10
    for yy, t in [(y0 + 46, 'grouped bars: one'), (y0 + 57, 'colour per back-end'), (y0 + 187, 'sweep settings'), (y0 + 234, 'progress; every run'), (y0 + 245, 'also goes to the UART')]:
        o += label(ax, yy, t, SUB, 10.5)
    return svg(W, H, o, panel=False)


# ---------------------------------------------------------------- active SLAM policies
def fig_policy():
    W, H = 820, 300
    o = ''
    o += box(20, 30, 170, 110, 'STATS job', ('frontier list (VRAM)', 'entropy, coverage', '12.6 k clocks'), 'hw', 12)
    o += box(220, 30, 170, 110, 'clusters (CPU)', ('8-connected groups', '>= 8 cells', 'centroid -> goal cell', 'clearance D >= 4'), 'cpu', 11.5)
    o += box(420, 30, 170, 110, 'path cost (CPU)', ('BFS on a 64 x 48', 'grid of 2 x 2 cells', 'free and D >= 4', '~3 ms'), 'cpu', 11.5)
    o += box(620, 30, 180, 110, 'GAIN job', ('16 candidates,', '32 beams each:', 'sum of H(L) seen', '22.6 k clocks'), 'hw', 11.5)
    o += path([(190, 85), (220, 85)]) + path([(390, 85), (420, 85)]) + path([(590, 85), (620, 85)])
    pol = [('P1 nearest frontier', 'Yamauchi 1997', 'U = -d(c)', 'no GAIN job'),
           ('P2 information gain', 'Gonzalez-Banos 2002', 'U = IG(c) exp(-lambda d(c))', 'lambda = 1 / m'),
           ('P3 uncertainty-aware', 'Carrillo 2015, Placed 2023', 'U = IG exp(-lambda d) / (1 + kappa D_pred)', 'D-opt > tau: revisit (loop)')]
    for i, (a, b, c, d) in enumerate(pol):
        x = 20 + i * 265
        o += box(x, 170, 250, 110, a, (b, c, d), 'ctl', 12)
    return svg(W, H, o)


if __name__ == '__main__':
    import sys
    print('ok')
