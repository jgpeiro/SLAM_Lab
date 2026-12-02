"""Front matter and chapters 1-4: introduction and requirements, SLAM algorithms, active SLAM, scenarios."""
import math
import slamref as R
import figs_blocks as FB
import figs_data as FD


def front(D):
    p, C, note = D.p, D.C, D.note
    o = []
    o.append(f'''<div class="cover"><div class="top"><b>SLAM Lab</b> &nbsp;Tang Primer 20K</div>
<h1 class="title">SLAM Lab: Detailed Design Document</h1>
<div class="sub">A SLAM hardware accelerator, four SLAM back-ends and three active-SLAM exploration policies compared on four
test scenarios, with the PicoRV32 system that shows them on an LCD, for the Tang Primer 20K</div>
<div class="art">{FB.fig_cover()}</div>
<div class="foot"><b>SLAM Lab project</b><span>Detailed design document · revision 0.1 (design phase) · {D.DATE}</span></div></div>''')

    o.append(D.chapter('About this document', front=True))
    o.append(p('This document is the detailed design of <b>SLAM Lab</b>: a hardware accelerator for 2D LiDAR SLAM and '
               'autonomous exploration in the FPGA of a Sipeed Tang Primer 20K, a PicoRV32 processor that runs four '
               'common SLAM algorithms (EKF-SLAM, FastSLAM 2.0, grid SLAM with correlative scan matching and pose-graph SLAM) '
               'and three active-SLAM policies (nearest frontier, information gain, uncertainty-aware with active loop '
               'closing), and an application that compares them on four simulated test scenarios and shows everything on '
               'a 480 x 272 RGB LCD.'))
    o.append(p('The project reuses the CPU, the display-list renderer, the LCD timing, the encoder input and the '
               'documentation style of <b>Diffusion Policy Lab</b> (Tang Nano 20K). The diffusion-policy accelerator is '
               'replaced by the SLAM engine, the system moves to the Tang Primer 20K and its dock, and the clock is lowered '
               'from 54 to 45 MHz. The document goes from the top down: requirements, algorithms (Chapters 2 '
               'and 3), test scenarios (4), system (5), SLAM engine (6), timing (7), firmware (8), user interface (9), '
               'verification (10), implementation (11) and the design review (12).'))
    o.append(p('The block diagrams are drawn for this document. The timing diagrams are WaveDrom diagrams whose WaveJSON '
               'sources are part of the design (<code>doc/waves/</code>): they fix the cycle behaviour the RTL must have, '
               'and will be replaced by traces of the RTL once it exists, as in the Diffusion Policy Lab document. The maps, '
               'distance fields, scan-matching scores and information gains are computed with the Python reference model '
               '<code>doc/slamref.py</code>, which uses the integer formats of the engine.'))
    o.append('<table class="meta">' + ''.join(f'<tr><td>{a}</td><td>{b}</td></tr>' for a, b in [
        ('Project', 'SLAM Lab (<code>slamlab/</code>)'),
        ('Target board', 'Sipeed Tang Primer 20K: SOM with Gowin GW2A-LV18PG256C8/I7 on the Dock, 4.3" 480 x 272 RGB LCD; optional KY-040 encoder on PMOD0'),
        ('Clock', '27 MHz oscillator, rPLL to 45 MHz, one clock domain (design margin: Fmax &ge; 67.5 MHz)'),
        ('Processor', 'PicoRV32 (RV32IMC), 48 KB RAM, soft-float'),
        ('Accelerator', '<code>rtl/slam*.v</code>: ray caster, map integrator, distance field, correlative matcher, grid statistics and frontiers, information gain, FP32 vector unit'),
        ('Algorithms', 'EKF-SLAM, FastSLAM 2.0, grid SLAM (correlative scan-to-map), graph SLAM; exploration P1 nearest frontier, P2 information gain, P3 uncertainty-aware'),
        ('Scenarios', 'Rooms, Loop, Pillars, Corridor (8 x 6 m, 128 x 96 cells of 6.25 cm)'),
        ('Tools', 'Yosys 0.70, nextpnr-himbaechel 0.11.1, Apicula 0.32, Verilator 5.020, clang 18, Python 3.13, NumPy, WeasyPrint, WaveDrom, ziamath'),
        ('Status', '<span class="status">DESIGN</span> &nbsp;revision 0.1: architecture and interfaces fixed, RTL and firmware not yet written'),
        ('Document date', D.DATE)]) + '</table>')
    o.append(note('<p>This is a <b>design-phase</b> document. Clock counts are computed from the cycle model of each unit '
                  '(Section 6.13), resource figures are estimates scaled from the measured blocks of Diffusion Policy Lab, and '
                  'software times on the PicoRV32 are estimates from instruction counts. Every number that is an estimate is '
                  'marked as one; the implementation will replace them with measurements. Scenario results are stated as '
                  'hypotheses with acceptance criteria (Chapter 4), not as results.</p>'))
    o.append('<h1 class="front" id="contents">Contents</h1><div class="toc">%%TOC%%</div>')
    return o


def chapters(D):
    p, C, note, sec, sub, fig, table, ul, EQ, M, eref, fref, tref, where = (
        D.p, D.C, D.note, D.sec, D.sub, D.fig, D.table, D.ul, D.EQ, D.M, D.eref, D.fref, D.tref, D.where)
    K, MS = D.K, D.MS
    o = []
    # ================================================================== 1 Introduction
    o.append(D.chapter('Introduction'))
    o.append(p('A mobile robot in an unknown building has to answer two questions at once: where am I, and what does the '
               'building look like? Simultaneous localisation and mapping (SLAM) answers both from the same noisy data. '
               '<b>Active SLAM</b> adds a third: where should I go next, so that the map becomes complete and the '
               'estimate stays accurate? The survey of Placed et al. [2] describes active SLAM as three steps repeated: '
               'find candidate goals, compute the utility of each, and execute the best. SLAM Lab builds that loop on one '
               'small FPGA board, with a simulated robot so that every run can be repeated exactly and compared with the '
               'ground truth.'))
    o.append(p('Most of the arithmetic of a 2D LiDAR SLAM system is regular and memory-bound: tracing rays through a grid, '
               'updating the cells they cross, computing distance fields, scoring thousands of candidate poses against '
               'the map, counting cells and their entropy, and, for filter-based SLAM, updating a dense covariance matrix. '
               'This is what the SLAM engine does in hardware; the PicoRV32 keeps the decisions: data association, '
               'particle sampling, graph optimisation, goal selection, path planning and the user interface.'))
    o.append(sec('Summary'))
    o.append(table('summary', 'Main characteristics.', ['', 'SLAM Lab'], [
        ('Board', 'Tang Primer 20K (GW2A-LV18PG256C8/I7 SOM + Dock), 4.3" 480 x 272 RGB LCD, Key1-3, DIP switches, LEDs, USB-UART; optional rotary encoder'),
        ('World', 'simulated: 8 x 6 m, 128 x 96 cells of 6.25 cm; differential-drive robot of radius 0.12 m; LiDAR 128 beams, 4 m; odometry; pillar detector'),
        ('SLAM back-ends', 'EKF-SLAM (12 landmarks, n = 27), FastSLAM 2.0 (16 particles), grid SLAM (correlative scan-to-map), graph SLAM (48 keyframes, loop closures)'),
        ('Active SLAM', 'P1 nearest frontier, P2 information gain minus travel cost, P3 uncertainty-aware (D-optimality) with active loop closing; common stopping rule'),
        ('SLAM engine', '14 jobs: CLEAR, SIMSCAN, INTEGRATE, LFIELD, MATCH, SCORE, STATS, GAIN, VRANK1, VGEMV, VAXPY; one cell, two lookups or one FP32 multiply-add per clock'),
        ('Speed (model)', 'grid SLAM step 2.8 ms instead of about 139 ms in software (x 49); EKF-SLAM step x 15; planner x 10; FastSLAM x 1.8 (Section 8.3)'),
        ('Scenarios', 'S1 Rooms, S2 Loop, S3 Pillars, S4 Corridor; 4 back-ends x 3 policies x 4 scenarios x 8 seeds = 384 runs, results on the LCD and the UART'),
        ('User interface', '6 pages: Explore, Match, State, Bench, Accel, Help; three keys and the optional encoder'),
        ('Resources (estimate)', 'about 14 k LUT4 (67 %), 7.4 k DFF, 45 of 46 BSRAM, 26 of 48 MULT18X18'),
        ('Clock', '45 MHz, one domain; LCD 9 MHz pixel clock, 57.7 frames per second'),
        ('Verification', 'C models bit-exact with the RTL (engine, renderer); Verilator testbenches; deterministic runs: board, PC and browser give the same CRC')]))
    o.append(sec('Requirements'))
    o.append(p('The requirements come from the request for the project (a SLAM accelerator in Verilog on the Tang Primer 20K '
               'with the 480 x 272 RGB LCD at a conservative clock, the PicoRV32, several common SLAM algorithms compared '
               'with the methods of the Active-SLAM paper list, a few test scenarios) and from the conventions of the earlier '
               'projects. Each is traced to the sections that satisfy it and to a test (Chapter 10).'))
    o.append(table('req', 'Requirements.', ['ID', 'Requirement', 'Where', 'Verified by'], [
        ('F-1', 'Runs on the Tang Primer 20K with the Dock and the 4.3" 480 x 272 RGB LCD; uses the pins of the Dock as documented by Sipeed', '5.1, 11.3', 'pin check against the CSV, board test'),
        ('F-2', 'Uses the PicoRV32 soft-core for all control, the algorithms\' decision logic and the user interface', '5, 8', 'tb_soc'),
        ('F-3', 'A SLAM accelerator in Verilog that executes the regular, data-parallel parts of the algorithms', '6', 'tb_slam'),
        ('F-4', 'At least four common SLAM algorithms: EKF-SLAM, FastSLAM 2.0, grid SLAM, graph SLAM', '2', 'TC-3 to TC-5'),
        ('F-5', 'Active-SLAM exploration policies drawn from the Active-SLAM paper list, compared on the same runs', '3', 'TC-6, TC-7'),
        ('F-6', 'A few test scenarios with ground truth and repeatable seeds; metrics computed on the board', '4', 'TC-1 to TC-10'),
        ('F-7', 'Results on the LCD (live and benchmark) and as CSV on the USB-UART', '8.8, 9', 'TC-9'),
        ('F-8', 'The same firmware runs on the PC and in a browser on bit-exact models', '1.5, 10', 'tb_soc, CRC'),
        ('N-1', 'Conservative clock: one 45 MHz domain, post-route Fmax at least 1.5 x (67.5 MHz)', '5.1, 11.2', 'nextpnr report'),
        ('N-2', 'Fits the GW2A-18 without external memory: &le; 46 BSRAM, &le; 80 % LUT4; the DDR3 is not used', '5.4, 11.1', 'nextpnr report'),
        ('N-3', 'The engine is bit-exact with its C model; FP32 results equal C float arithmetic', '6, 10', 'tb_slam'),
        ('N-4', 'Open-source tool flow (Yosys, nextpnr-himbaechel, Apicula); Gowin EDA optional', '1.5, 11.4', 'build script'),
        ('N-5', 'Interactive speed: at least 20 grid-SLAM steps per second with the Explore page at full frame rate', '8.3', 'tb_soc, board'),
        ('N-6', 'Documentation in the style of the Diffusion Policy Lab design document', 'this document', 'review')],
        cls=('m', '', '', '')))
    o.append(sec('SLAM and active SLAM in brief'))
    o.append(p(f'{fref("concept")} shows the loop. The simulated world produces a LiDAR scan, odometry and pillar detections '
               'every 0.2 s of simulated time. One of the four back-ends estimates the robot pose and builds the occupancy '
               'grid. The active-SLAM planner extracts candidate goals from the map, rates them with one of three utilities '
               'and sends the robot along a path to the best one; the controller turns the path into velocity commands. '
               'The SLAM engine serves both the back-ends and the planner.'))
    o.append(fig('concept', FB.fig_concept(), 'The active-SLAM loop of SLAM Lab. Everything in crimson runs on the SLAM engine '
                 'or is held in its memories; the rest runs on the PicoRV32.'))
    o.append(p('The four back-ends were chosen because they are the four families every SLAM survey describes [1] and '
               'they stress the hardware differently: EKF-SLAM is a dense matrix problem, FastSLAM a sampling problem, grid '
               'SLAM a search problem over the map and graph SLAM a sparse optimisation with map rebuilding. The three '
               'policies span the axis of the Active-SLAM literature: from pure coverage (frontiers, Yamauchi [4]) to '
               'information gain [28, 29] to uncertainty-aware decision making with optimality criteria [6, 7] and active '
               'loop closing [9, 30].'))
    o.append(sec('The system'))
    o.append(p(f'{fref("soc")} shows the SoC. The PicoRV32 runs the firmware from a 48 KB RAM, builds a display list for '
               'the renderer every frame and starts jobs on the SLAM engine. The engine owns the grid RAM: 12 288 cells of 9 '
               'bits that hold the ground truth, the distance field and the log-odds of every cell. The renderer draws the '
               'map directly from that RAM through a new MAP layer, so the CPU never copies the map.'))
    o.append(fig('soc', FB.fig_soc(), 'The SoC. One clock domain at 45 MHz; the LCD pixel clock (9 MHz) is made by the '
                 'renderer. The SLAM engine replaces the diffusion-policy accelerator of Diffusion Policy Lab.'))
    o.append(sec('Tool flow'))
    o.append(p(f'{fref("toolflow")} shows how the parts are made. Python generates the worlds and the tables and holds the '
               'reference model; the firmware is compiled with clang and becomes the initial contents of the RAM; Yosys, '
               'nextpnr and Apicula build the bitstream. Two C models, of the engine and of the renderer, are bit-exact with '
               'the RTL: the testbenches compare against them, and the PC build and the browser demo run the unchanged '
               'firmware on them, as in the earlier projects.'))
    o.append(fig('toolflow', FB.fig_toolflow(), 'Tool flow. The firmware is the same for the board, the testbenches, the PC '
                 'and the browser.'))
    o.append(sec('Source tree'))
    o.append(table('tree', 'Planned repository layout.', ['Directory', 'Contents'], [
        ('rtl/', 'tangprimer20k_top.v (PLL, reset, pins), soc.v, slam.v (engine top, registers, sequencer), slam_rcu.v, slam_lfb.v, slam_csm.v, slam_gsu.v, slam_vfu.v, slam_grid.v (grid RAM, arbiter, map fetch), gauss.v, gpu.v, encoder.v, uart.v, picorv32.v, init_*.vh, tangprimer20k.cst, slamlab.sdc'),
        ('fw/', 'main.c, ui.c, pg_explore.c, pg_match.c, pg_state.c, pg_bench.c, pg_accel.c, pg_help.c, sim.c, slam.c, ekf.c, fast.c, grid.c, graph.c, explore.c, drive.c, eng.c, fmath.c, log.c, view.c, gfx.c, text.c, slam.h (engine registers), hw.h; generated worlds.c, tables.c'),
        ('host/', 'slam_model.c (engine model), raster.c (renderer model), main_host.c (PC build, Bench runs)'),
        ('tb/', 'tb_slam.cpp, tb_gpu.cpp, tb_soc.cpp, tb_vfu.cpp, scripts'),
        ('tools/', 'worlds.py, gen_tables.py, gen_cst.py, bin2hex.py, gen_init.py, fs_header.py, profile.py, frames.py'),
        ('web/', 'slamlab_demo.html: firmware + models as WebAssembly'),
        ('doc/', 'this document: build_doc.py, content_*.py, figs_*.py, slamref.py, waves.py, waves/*.json'),
        ('docs/, bitstream/', 'design document, screenshots, benchmark CSV, slamlab.fs')], cls=('m', '')))

    # ================================================================== 2 SLAM algorithms
    o.append(D.chapter('SLAM algorithms'))
    o.append(p('This chapter defines what is estimated and how: the world, the robot and its sensors, the occupancy grid, '
               'the scan matcher, and the four back-ends with the equations the firmware and the engine implement. The '
               'notation follows Probabilistic Robotics [24]: the pose is '
               + M(r'\mathbf{x}_t = (x_t, y_t, \theta_t)^\top') + ', the map ' + M(r'm') + ', the controls '
               + M(r'\mathbf{u}_t') + ' and the measurements ' + M(r'\mathbf{z}_t') + '.'))
    o.append(sec('World, robot and sensors'))
    o.append(p('The world is a rectangle of 8.0 x 6.0 m drawn from walls (rectangles) and round pillars, rasterised into the '
               'truth bit T of every cell (Section 6.4). The robot is a disk of radius 0.12 m with differential drive. The '
               'planner commands a forward speed v &le; 0.3 m/s and a turn rate &omega; &le; 1.2 rad/s; the simulation '
               'integrates them over the step &Delta;t = 0.2 s and stops the robot at walls. The odometry reports the '
               'motion as a rotation, a translation and a rotation, each with noise that grows with the motion (the '
               'odometry model of [24]):'))
    o.append(EQ(r'\hat\delta_{\mathrm{r1}} = \delta_{\mathrm{r1}} + \varepsilon_1,\qquad \hat\delta_{\mathrm{t}} = \delta_{\mathrm{t}} + \varepsilon_2,\qquad \hat\delta_{\mathrm{r2}} = \delta_{\mathrm{r2}} + \varepsilon_3', 'odo'))
    o.append(EQ(r'\varepsilon_{1,3} \sim \mathcal{N}\!\left(0,\ (\alpha_1|\delta_{\mathrm{r}}| + \alpha_2\delta_{\mathrm{t}})^2\right),\qquad \varepsilon_2 \sim \mathcal{N}\!\left(0,\ (\alpha_3\delta_{\mathrm{t}} + \alpha_4(|\delta_{\mathrm{r1}}|+|\delta_{\mathrm{r2}}|))^2\right)', 'odonoise'))
    o.append(EQ(r'\mathbf{x}_t = \mathbf{x}_{t-1} \oplus \hat{\mathbf{u}}_t = \begin{bmatrix} x_{t-1} + \hat\delta_{\mathrm t}\cos(\theta_{t-1}+\hat\delta_{\mathrm{r1}}) \\ y_{t-1} + \hat\delta_{\mathrm t}\sin(\theta_{t-1}+\hat\delta_{\mathrm{r1}}) \\ \theta_{t-1} + \hat\delta_{\mathrm{r1}} + \hat\delta_{\mathrm{r2}} \end{bmatrix}', 'motion'))
    o.append(where('with &alpha; = (0.05, 0.03 rad/m, 0.05, 0.01 m/rad) by default (Odometry noise setting: low, default, high = 0.5, 1, 2 times).'))
    o.append(p('The <b>LiDAR</b> casts B = 128 beams over 360&deg; (2.8125&deg; apart) up to r<sub>max</sub> = 4 m (64 cells). '
               'Beam b returns the distance to the first truth cell on its ray, plus Gaussian noise with &sigma;<sub>r</sub> = 0.25 cell (1.6 cm); '
               'a beam that hits nothing returns "no hit". The SIMSCAN job of the engine computes it exactly so (Section 6.5):'))
    o.append(EQ(r'r_b = \min\{\, t \ge 0 : T\big(\lfloor \mathbf{p} + t\,\mathbf{u}(\theta + b\,\Delta\phi) \rfloor\big) = 1 \,\} + \sigma_r\, z_b,\qquad \Delta\phi = \frac{2\pi}{B}', 'lidar'))
    o.append(p('The <b>pillar detector</b> stands for a feature extractor: it reports range and bearing of every pillar '
               'centre within 3.5 m whose LiDAR beam is not blocked (the beam closest to the bearing must reach at least '
               'the pillar surface), without the identity of the pillar:'))
    o.append(EQ(r'\mathbf{z}^{(j)} = \begin{bmatrix} \sqrt{(m_{j,x}-x)^2 + (m_{j,y}-y)^2} \\ \operatorname{atan2}(m_{j,y}-y,\ m_{j,x}-x) - \theta \end{bmatrix} + \mathbf{v},\qquad \mathbf{v}\sim\mathcal N\big(\mathbf 0,\ \mathbf Q\big),\ \ \mathbf Q = \operatorname{diag}(0.03^2\,\mathrm{m}^2,\ (1^\circ)^2)', 'pillar', 13))
    o.append(p('EKF-SLAM and FastSLAM use the pillar detections; grid SLAM and graph SLAM use the scans. All four use the '
               'odometry and all four build an occupancy grid from the scans, so that the exploration policies and the '
               'map metrics work the same way for every back-end.'))
    o.append(sec('Occupancy grid mapping'))
    o.append(p('The map is an occupancy grid [27] of 128 x 96 cells. Each cell keeps the log-odds of being occupied, '
               'updated with the inverse sensor model of each beam: the cells the beam crosses become more likely free, '
               'the cell where it ends more likely occupied. Because the log-odds of independent evidence add, the update '
               'is a saturating addition per cell:'))
    o.append(EQ(r'L_t(c) = \operatorname{clamp}\!\big(L_{t-1}(c) + \ell(c \mid \mathbf z_t, \mathbf x_t),\ L_{\min},\ L_{\max}\big),\qquad \ell = \begin{cases} L_{\mathrm{free}} = -2 & c \text{ crossed by a beam} \\ L_{\mathrm{occ}} = +3 & c \text{ the end cell of a hit} \\ 0 & \text{otherwise} \end{cases}', 'logodds', 13))
    o.append(EQ(r'p(c) = \frac{1}{1 + e^{-L(c)/4}},\qquad L \in \{-16, \dots, 15\}\ \text{(5 bits, units of 0.25 nat)},\quad L_{\min} = -14,\ L_{\max} = +14', 'pofl', 13.5))
    o.append(p('The 5-bit field is small on purpose (Section 5.4): with units of 0.25 nat, L<sub>free</sub> = -2 is '
               'p = 0.38 and L<sub>occ</sub> = +3 is p = 0.68, as the usual inverse sensor models; the clamp at &plusmn;3.5 nat '
               '(p = 0.03 and 0.97) keeps the map able to change, as in OctoMap. A cell counts as <i>free</i> for L &le; -2, '
               f'<i>occupied</i> for L &ge; 2 and <i>unknown</i> in between. {fref("mapping")} shows a map after seven scans.'))
    o.append(fig('mapping', FD.fig_mapping(), 'Left: the grid after seven scans of the Rooms world with known poses (grey: '
                 'unknown, white: free, black: occupied; one scan drawn in orange). Right: the log-odds along one beam.'))
    o.append(fig('entropy', FD.fig_entropy(), 'Left: entropy of a cell against its log-odds, as the 32-entry table of the engine '
                 '(bars, Q1.7) and exactly (line). Right: the probability of the 5-bit values and the two update steps.'))
    o.append(sec('Distance field and correlative scan matching'))
    o.append(p('Scan matching finds the pose at which the current scan fits the map best. SLAM Lab uses the correlative '
               'scan matcher of Olson [19] on a likelihood field: instead of tracing rays, every scan endpoint is put into '
               'the map and scored by how close it lands to an occupied cell. The closeness is the distance field D of the '
               'occupied cells, computed with a two-pass chamfer transform [26] (Section 6.7) and turned into a score by a '
               '8-entry table:'))
    o.append(EQ(r'D(c) = \min\Big(7,\ \min_{c^{\prime}\ \text{occupied}} d_{\mathrm{chamfer}}(c, c^{\prime})\Big)\ \ \text{(half cells)}', 'dfield'))
    o.append(EQ(r'w[d] = \left\lfloor 255\, e^{-d^2/2\sigma_D^2} + \tfrac12\right\rfloor,\qquad \sigma_D = 2,\quad w[7] = 0', 'wtab'))
    o.append(EQ(r's(\mathbf x) = \sum_{b=1}^{P} w\!\left[ D\!\left( \left\lfloor R(\theta)\,\mathbf p_b + \mathbf t \right\rfloor \right)\right],\qquad \hat{\mathbf x} = \underset{\mathbf x \in \mathcal W}{\mathrm{arg\,max}}\ s(\mathbf x)', 'score'))
    o.append(where('with the endpoints ' + M(r'\mathbf p_b = r_b\,\mathbf u(b\Delta\phi)') + ' in the robot frame (P = 64: every second beam '
                   'that hit), ' + M(r'\mathbf x = (\mathbf t, \theta)') + ' and ' + M(r'\mathcal W') + ' a window of n<sub>&theta;</sub> rotations '
                   'times n<sub>x</sub> x n<sub>y</sub> translations around the prediction.'))
    o.append(p('The search is brute force, which is what hardware does well: rotate the endpoints once per rotation, then '
               'every translation only adds an offset (Section 6.8). Grid SLAM searches in two stages: a coarse window of '
               '9 x 13 x 13 candidates (1.5&deg;, 0.5 cell: &plusmn;6&deg;, &plusmn;19 cm) and a fine window of 5 x 5 x 5 '
               '(0.375&deg;, 1/8 cell) around the best. Following Olson [19], the scores of the window also give the '
               'uncertainty of the match: treating the scores as an unnormalised likelihood,'))
    o.append(EQ(r'\boldsymbol\mu = \frac{1}{S}\sum_i s_i\,\mathbf x_i,\qquad \boldsymbol\Sigma_{\mathrm{match}} = \frac{1}{S}\sum_i s_i\,\mathbf x_i\mathbf x_i^\top - \boldsymbol\mu\boldsymbol\mu^\top,\qquad S = \sum_i s_i,\ \ s_i \leftarrow \max(0,\ s_i - s_{\mathrm{floor}})', 'olson'))
    o.append(p(f'{fref("lfield")} shows the distance field of the map of {fref("mapping")} and the score table; {fref("csmvol")} '
               'a whole coarse search. The peak is sharp across the walls and wide along the corridor: the covariance '
               + D.eref('olson') + ' captures exactly the degeneracy that makes the Corridor scenario hard.'))
    o.append(fig('lfield', FD.fig_lfield(), 'Left: the distance field D of the map of Figure 4 (3 bits, crimson = on or next to '
                 'an occupied cell). Right: the score table w[D] (CPU-writable registers WTAB0, WTAB1).'))
    o.append(fig('csmvol', FD.fig_csm(), 'Scores of one coarse MATCH job (9 x 13 x 13 = 1 521 candidates), computed with the '
                 'reference model in the integer formats of the engine.'))
    o.append(sec('EKF-SLAM'))
    o.append(p('EKF-SLAM [15, 16] keeps one Gaussian over the robot pose and all landmark positions: the mean '
               + M(r'\boldsymbol\mu \in \mathbb R^n') + ' and the covariance ' + M(r'\boldsymbol\Sigma \in \mathbb R^{n\times n}')
               + ', n = 3 + 2N for N landmarks. SLAM Lab allows N &le; 12 (n &le; 27, Section 5.4). The prediction only '
               'touches the robot rows and columns:'))
    o.append(EQ(r'\bar{\boldsymbol\mu} = \boldsymbol\mu \oplus \hat{\mathbf u}_t,\qquad \bar{\boldsymbol\Sigma} = \begin{bmatrix} \mathbf G\boldsymbol\Sigma_{rr}\mathbf G^\top + \mathbf V\mathbf M\mathbf V^\top & \mathbf G\boldsymbol\Sigma_{rm} \\ (\mathbf G\boldsymbol\Sigma_{rm})^\top & \boldsymbol\Sigma_{mm}\end{bmatrix}', 'ekfpred'))
    o.append(where('with G the 3 x 3 Jacobian of the motion ' + D.eref('motion') + ' with respect to the pose, V its Jacobian with respect to '
                   'the odometry and M the odometry noise ' + D.eref('odonoise') + '. The 3 x (n - 3) block ' + M(r'\mathbf G\boldsymbol\Sigma_{rm}') +
                   ' is a matrix product on the vector unit (three GEMV rows).'))
    o.append(p('Each pillar detection is associated with a landmark by the nearest Mahalanobis distance, gated by the '
               '&chi;<sup>2</sup> quantile with 2 degrees of freedom; a detection farther than the 99.9 % quantile from '
               'every landmark creates a new one, one between the gates is ignored:'))
    o.append(EQ(r'd_j^2 = \boldsymbol\nu_j^\top \mathbf S_j^{-1}\boldsymbol\nu_j,\quad \boldsymbol\nu_j = \mathbf z - h_j(\bar{\boldsymbol\mu}),\quad \mathbf S_j = \mathbf H_j\bar{\boldsymbol\Sigma}\mathbf H_j^\top + \mathbf Q;\qquad d_j^2 < 5.99 \Rightarrow \text{associate},\ \ \min_j d_j^2 > 13.8 \Rightarrow \text{new landmark}', 'gate', 13))
    o.append(p('The update with an associated detection is where the time goes. H<sub>j</sub> has five non-zero columns '
               '(robot and landmark j), so W = &Sigma; H<sup>T</sup> needs only those columns of &Sigma;; the O(n<sup>2</sup>) '
               'part is the rank-2 correction of the whole covariance:'))
    o.append(EQ(r'\mathbf W = \bar{\boldsymbol\Sigma}\mathbf H^\top,\quad \mathbf K = \mathbf W\mathbf S^{-1},\quad \boldsymbol\mu = \bar{\boldsymbol\mu} + \mathbf K\boldsymbol\nu,\quad \boldsymbol\Sigma = \bar{\boldsymbol\Sigma} - \mathbf K\mathbf W^\top = \bar{\boldsymbol\Sigma} - \mathbf k_1\mathbf w_1^\top - \mathbf k_2\mathbf w_2^\top', 'ekfupd'))
    o.append(p(f'{fref("ekf")} shows the structure and the split between the CPU and the vector unit. Because '
               + M(r'\mathbf K\mathbf W^\top') + ' is rounded differently from its transpose, the firmware symmetrises &Sigma; every '
               '10 updates. The filter is checked for consistency with the normalised estimation error squared of the '
               'pose (NEES, Section 4.2).'))
    o.append(fig('ekf', FB.fig_ekf(), 'EKF-SLAM: the covariance (left, N = 6 drawn) and one update. Steps 1, 4 and 5 run on the '
                 'vector unit (clock counts for n = 27).'))
    o.append(sec('FastSLAM 2.0'))
    o.append(p('FastSLAM [17] factors the SLAM posterior into a particle filter over robot paths and, for every particle, '
               'independent 2 x 2 EKFs of the landmarks. FastSLAM 2.0 samples the pose from a proposal that already '
               'includes the current detection, which keeps the filter healthy with few particles; SLAM Lab uses M = 16 '
               'particles with up to 12 landmarks each. For particle k and a detection associated with landmark j:'))
    o.append(EQ(r'\boldsymbol\Sigma_{x} = \left[\mathbf G_x^\top \mathbf Z^{-1}\mathbf G_x + \mathbf P_t^{-1}\right]^{-1},\quad \boldsymbol\mu_x = \boldsymbol\Sigma_x\mathbf G_x^\top\mathbf Z^{-1}(\mathbf z - \hat{\mathbf z}) + \bar{\mathbf x}^{[k]},\quad \mathbf x^{[k]} \sim \mathcal N(\boldsymbol\mu_x, \boldsymbol\Sigma_x)', 'fs2prop', 13))
    o.append(EQ(r'w^{[k]} \propto w^{[k]}\ \mathcal N\!\left(\mathbf z;\ \hat{\mathbf z},\ \mathbf G_x\mathbf P_t\mathbf G_x^\top + \mathbf Z\right),\qquad \mathbf Z = \mathbf G_m\boldsymbol\Sigma_j\mathbf G_m^\top + \mathbf Q,\qquad N_{\mathrm{eff}} = \frac{1}{\sum_k (w^{[k]})^2}', 'fs2w', 13))
    o.append(p('with P<sub>t</sub> the odometry noise mapped to the pose and G<sub>x</sub>, G<sub>m</sub> the Jacobians of '
               + D.eref('pillar') + '. Data association is done per particle, so different particles may keep different '
               'hypotheses; the particles are resampled (low variance) when N<sub>eff</sub> &lt; M/2. The grid map is built '
               'with the pose of the particle of largest weight. FastSLAM is the back-end the engine helps least: its work is '
               'many small 2 x 2 and 3 x 3 operations with branches, which the PicoRV32 does in software (Section 8.3).'))
    o.append(sec('Grid SLAM with correlative scan-to-map matching'))
    o.append(p('Grid SLAM keeps one map and one pose. Every step it predicts the pose with the odometry, rebuilds the '
               'distance field (LFIELD), finds the pose that fits the scan to the map with the coarse and the fine MATCH '
               'of ' + D.eref('score') + ', fuses it with the prediction and integrates the scan at that pose. This is the '
               'front end of Hector SLAM [20] and of the local SLAM of Cartographer [21], with the correlative matcher of '
               'Olson [19] in place of their gradient methods. The fusion weighs the match by its covariance '
               + D.eref('olson') + ':'))
    o.append(EQ(r'\mathbf x_t = \bar{\mathbf x}_t + \boldsymbol\Sigma_{\mathrm{odo}}\left(\boldsymbol\Sigma_{\mathrm{odo}} + \boldsymbol\Sigma_{\mathrm{match}}\right)^{-1}\left(\hat{\mathbf x}_{\mathrm{match}} - \bar{\mathbf x}_t\right),\qquad \boldsymbol\Sigma_t = \left(\boldsymbol\Sigma_{\mathrm{odo}}^{-1} + \boldsymbol\Sigma_{\mathrm{match}}^{-1}\right)^{-1}', 'gridfuse', 13.5))
    o.append(p('Grid SLAM has no loop closure: once the pose has drifted, the map is drawn at the wrong place and the error '
               'stays. This is the reference against which graph SLAM shows the value of loop closing, and the back-end '
               'for which the uncertainty-aware policy should matter most.'))
    o.append(sec('Graph SLAM'))
    o.append(p('Graph SLAM [22, 23] keeps the trajectory as a graph of poses connected by measured relative motions. SLAM '
               'Lab uses the grid-SLAM front end and adds a <b>keyframe</b> every 0.5 m or 15&deg; (at most 48), storing '
               'every second range of its scan in 64 bytes (quarter cells). When the robot comes within 1 m of a keyframe that is at '
               'least ten keyframes old, a wide MATCH (13 x 17 x 17: &plusmn;9&deg;, &plusmn;0.5 m) against the map as it is '
               'around that keyframe proposes a loop closure; it is accepted when the best score is above 60 % of the '
               'maximum and the best candidate more than two steps away scores below 85 % of it (no second peak). The '
               'graph is then optimised:'))
    o.append(EQ(r'\mathbf e_{ij} = \mathrm{t2v}\!\left(\mathbf Z_{ij}^{-1}\left(\mathbf X_i^{-1}\mathbf X_j\right)\right),\qquad F(\mathbf x) = \sum_{\langle i,j\rangle\in\mathcal C}\mathbf e_{ij}^\top\boldsymbol\Omega_{ij}\,\mathbf e_{ij},\qquad \mathbf H\,\Delta\mathbf x = -\mathbf b', 'graph'))
    o.append(where('X<sub>i</sub>: homogeneous transform of pose i, Z<sub>ij</sub>: measured relative pose, &Omega;<sub>ij</sub> = '
                   '&Sigma;<sub>match</sub><sup>-1</sup>: information of the edge; H and b are assembled from 3 x 3 blocks, x<sub>0</sub> '
                   'is fixed. The CPU runs up to 5 Gauss-Newton iterations, each solved with block-Jacobi preconditioned '
                   'conjugate gradients (sparse, 3 x 3 blocks).'))
    o.append(p(f'After the optimisation the map is wrong everywhere the poses moved, so it is rebuilt: CLEAR, then '
               f'INTEGRATE of every keyframe scan at its new pose ({fref("graph")}). On the engine this costs about 0.12 M '
               'clocks (2.8 ms); in software it would take about 0.3 s, which is why systems such as Cartographer use '
               'submaps.'))
    o.append(fig('graph', FB.fig_graph(), 'Graph SLAM: keyframes (purple), odometry and match edges (blue), loop closures '
                 '(crimson). After the optimisation the map is rebuilt from the keyframe scans.'))
    o.append(sec('Comparison'))
    o.append(table('algs', 'The four back-ends as built in SLAM Lab.', ['', 'EKF-SLAM', 'FastSLAM 2.0', 'Grid SLAM', 'Graph SLAM'], [
        ('Estimates', 'joint Gaussian of pose and landmarks', '16 paths, landmark EKFs per particle', 'one pose, one map', 'keyframe poses, map from them'),
        ('Measurements', 'pillars, odometry', 'pillars, odometry', 'scans, odometry', 'scans, odometry'),
        ('Data association', 'Mahalanobis nearest neighbour, one hypothesis', 'per particle: several hypotheses', 'implicit (dense)', 'implicit; loop closures verified'),
        ('Cost per step', 'O(n<sup>2</sup>) per detection', 'O(M N) (no tree for 12 landmarks)', 'O(candidates x P)', 'as grid; O(edges) per closure'),
        ('State memory', '&Sigma;: 729 floats (n = 27)', '16 x 12 x 5 floats = 960', 'the grid', '48 keyframes x 64 B, 48 poses'),
        ('Uncertainty', 'full &Sigma;, consistent if linearisation holds', 'particle spread', 'match covariance ' + D.eref('olson'), 'information matrix of the graph'),
        ('Loop closure', 'implicit through correlations', 'implicit, through resampling', 'none', 'explicit, then map rebuild'),
        ('Engine jobs', 'VGEMV, VRANK1; SIMSCAN, INTEGRATE', 'SIMSCAN, INTEGRATE', 'LFIELD, MATCH x 2, INTEGRATE', 'as grid + MATCH (loop), CLEAR, INTEGRATE x K'),
        ('Expected weakness', 'few pillars (Corridor); wrong association', 'particle depletion on long loops', 'drift on loops; corridor degeneracy', 'false loop closures in symmetric places')]))

    # ================================================================== 3 Active SLAM
    o.append(D.chapter('Active SLAM: exploration policies'))
    o.append(p('The exploration policies come from the Active-SLAM paper list of DoongLi [35], which collects the '
               'surveys and the main lines of work: frontier-based exploration, information-theoretic exploration, '
               'uncertainty and optimality criteria, active loop closure and graph-based active SLAM. SLAM Lab implements '
               'one representative of each line that fits a 2D grid and a small CPU, in the three-step structure of the '
               'survey of Placed et al. [2]: identify candidate goals, compute their utility, execute.'))
    o.append(fig('policy', FB.fig_policy(), 'The planner. The engine jobs (crimson) find the frontiers and rate the candidates; '
                 'the CPU clusters, plans paths and decides.'))
    o.append(sec('Candidate goals: frontiers'))
    o.append(p('A frontier cell is a free cell next to an unknown one (4-neighbourhood), the boundary between what the robot '
               'knows and what it does not [4]. The STATS job lists them (Section 6.9); the CPU groups them into 8-connected '
               'clusters, drops clusters of fewer than 8 cells, and takes as the goal of a cluster the frontier cell '
               'closest to its centroid, moved along the distance field until the clearance D &ge; 4 half cells (two cells, '
               'more than the robot radius). P3 adds <i>revisit</i> candidates: keyframes (graph SLAM), well-known '
               'landmarks (EKF, FastSLAM) or earlier poses (grid SLAM) where a loop could be closed.'))
    o.append(sec('Information gain'))
    o.append(p('The uncertainty of the map is its entropy, the sum of the cell entropies (cells are assumed independent, '
               'as in the grid itself). The information gain of a view from candidate c is approximated by the entropy of '
               'the cells the sensor would see from there: the GAIN job casts 32 rays from c through the current map and '
               'sums H over the cells each ray crosses until it reaches an occupied cell or r<sub>max</sub>:'))
    o.append(EQ(r'H(m) = -\sum_{c}\Big[p_c\log_2 p_c + (1-p_c)\log_2(1-p_c)\Big],\qquad \mathrm{IG}(\mathbf c) \approx \sum_{k=1}^{32}\ \sum_{c\,\in\,\mathrm{ray}_k(\mathbf c)} H(L(c))', 'ig', 13.5))
    o.append(p('The approximation counts every unknown cell as one bit and assumes the unknown space is empty, the common '
               'choice of [28, 29]; map-prediction methods such as MapEx [14] (on the list) replace it by a learned prediction, '
               f'which is out of reach here. {fref("frontier")} shows frontiers, clusters and gains on the map of '
               f'{fref("mapping")}.'))
    o.append(fig('frontier', FD.fig_frontier(), 'Frontier cells (green), clusters and the information gain of their goals '
                 '(reference model, 32 rays per candidate). The nearest cluster is not the most informative one.'))
    o.append(sec('Uncertainty and optimality criteria'))
    o.append(p('The pose uncertainty is a matrix; deciding needs a number. The theory of optimal experimental design gives '
               'the criteria, and the papers on the list by Carrillo et al. [6] and Rodríguez-Arévalo et al. [7] show '
               'that only D-optimality keeps the monotonicity an active-SLAM utility needs when the uncertainty is '
               'propagated correctly (the uncertainty grows while the robot explores and shrinks at loop closures). With '
               'the eigenvalues &lambda;<sub>k</sub> of the n x n covariance:'))
    o.append(EQ(r'\text{A-opt} = \frac1n\operatorname{tr}(\boldsymbol\Sigma) = \frac1n\sum_k\lambda_k,\qquad \text{D-opt} = \det(\boldsymbol\Sigma)^{1/n} = \exp\!\Big(\frac1n\sum_k\log\lambda_k\Big),\qquad \text{E-opt} = \max_k\lambda_k', 'opt'))
    o.append(p('SLAM Lab uses D-optimality of the 3 x 3 pose covariance with the position in metres and the angle in '
               'radians scaled by the robot radius, so that the units agree. Each back-end supplies the covariance it has: '
               'the pose block of &Sigma; (EKF), the weighted sample covariance of the particles (FastSLAM), the fused '
               'covariance ' + D.eref('gridfuse') + ' propagated since the start (grid SLAM) and the same propagated since the last '
               'loop closure (graph SLAM).'))
    o.append(sec('The three policies'))
    o.append(p('With d(c) the path length to candidate c (BFS on the free cells, Section 3.6), the policies are:'))
    o.append(EQ(r'\text{P1:}\ \ \mathbf c^* = \underset{\mathbf c}{\mathrm{arg\,min}}\ d(\mathbf c)\qquad\qquad \text{P2:}\ \ \mathbf c^* = \underset{\mathbf c}{\mathrm{arg\,max}}\ \mathrm{IG}(\mathbf c)\,e^{-\lambda d(\mathbf c)},\ \ \lambda = 1\,\mathrm m^{-1}', 'p12'))
    o.append(EQ(r'\text{P3:}\ \ \mathbf c^* = \underset{\mathbf c}{\mathrm{arg\,max}}\ \frac{\mathrm{IG}(\mathbf c)\,e^{-\lambda d(\mathbf c)}}{1 + \kappa\,\widehat{\text{D-opt}}(\mathbf c)},\qquad \widehat{\text{D-opt}}(\mathbf c) = \text{D-opt}\big(\boldsymbol\Sigma_t + d(\mathbf c)\,\mathbf Q_{\mathrm{odo}}\big)', 'p3'))
    o.append(p('P1 is Yamauchi\'s frontier exploration [4]. P2 is the information-gain utility with an exponential travel '
               'cost of González-Baños and Latombe [28] (the paper "Information Gain Is Not All You Need" [10] on the list argues '
               'for exactly such a distance term against back-and-forth motion). P3 divides by the uncertainty the robot is '
               'expected to have on arrival, and adds <b>active loop closing</b> [30, 9]: when the current D-opt exceeds '
               'the threshold &tau;<sub>D</sub>, the candidates are the revisit places only, rated by their expected '
               'uncertainty reduction per metre, until the D-opt has fallen below &tau;<sub>D</sub>/2. Revisiting reduces '
               'the uncertainty in EKF-SLAM and FastSLAM through the landmarks and in graph SLAM through loop closures; in '
               'grid SLAM it can only help if the matcher re-anchors on the old map, which is one of the questions of the '
               'comparison.'))
    o.append(table('pol', 'Policies and their sources.', ['Policy', 'Candidates', 'Utility', 'Engine jobs', 'Sources (paper list and classic)'], [
        ('P1 nearest frontier', 'frontier clusters', '-d(c)', 'STATS', 'Yamauchi, CIRA 1997 [4]'),
        ('P2 information gain', 'frontier clusters', 'IG(c) e<sup>-&lambda; d(c)</sup>', 'STATS, GAIN', '[28, 29]; "Information Gain Is Not All You Need", ECMR 2025 [10]'),
        ('P3 uncertainty-aware', 'frontier clusters + revisit places', D.eref('p3') + '; loop-closing mode', 'STATS, GAIN (+ MATCH for verification)', 'Carrillo et al., ICRA 2015 [6]; Rodríguez-Arévalo et al., TRO 2018 [7]; Placed et al., TRO 2023 [2]; active loop closure [9, 30]')],
        cls=('', '', '', '', '')))
    o.append(sec('Path planning and control'))
    o.append(p('Paths are planned on a coarse grid of 64 x 48 cells of 2 x 2 map cells. A coarse cell is traversable if all '
               'four map cells are free (L &le; -2) and their clearance D &ge; 4, so the distance field built for the matcher '
               'also inflates the obstacles for the planner. A breadth-first search from the robot gives d(c) for every '
               'candidate at once (about 3 ms in software). The robot follows the path with pure pursuit (look-ahead '
               '0.3 m); a safety check on the truth stops it 2 cm before a wall, which counts as a collision in the metrics.'))
    o.append(sec('Stopping'))
    o.append(p('All policies stop when one of three conditions holds: no frontier cluster with a gain above 40 bits remains '
               '(P1 counts cells instead: no cluster of 8 or more), the map entropy fell by less than 1 % over the last 100 '
               'steps, or the step budget (1 500 steps = 300 s of simulated time) is used up. The uncertainty-based stopping '
               'criteria discussed in the Active-SLAM literature (Placed et al. [2]) are reported as a metric (the D-opt at '
               'the end) rather than used, so that all policies are compared on the same budget.'))

    # ================================================================== 4 Scenarios and evaluation
    o.append(D.chapter('Test scenarios and evaluation'))
    o.append(p('The application compares the back-ends and the policies on four scenarios. Each is a fixed world with a '
               'start pose; a run is defined by (world, back-end, policy, seed, odometry noise), and the seed fixes every '
               'random number of the simulation and of the algorithms, so the same run gives the same result on the board, '
               'on the PC and in the browser.'))
    o.append(sec('The four worlds'))
    o.append(fig('worlds', FD.fig_worlds(), 'The four test worlds, rasterised from their geometry (tools/worlds.py) exactly as the '
                 'firmware writes the truth bits. Pillars are the landmarks of EKF-SLAM and FastSLAM.'))
    o.append(table('worlds', 'What each scenario tests.', ['Scenario', 'Geometry', 'Tests', 'Expected to be hard for'], [
        ('S1 Rooms', 'corridor, five rooms with doors, a box, seven pillars', 'complete exploration through doors; frontier choice', 'P1 (back and forth between rooms)'),
        ('S2 Loop', 'ring corridor 1.5 m wide round a 5 x 3 m block; alcoves and boxes break the symmetry; six pillars', 'drift and loop closure', 'grid SLAM (no closure); FastSLAM (depletion)'),
        ('S3 Pillars', 'open hall, twelve pillars, two wall stubs', 'landmark-based SLAM; long free lines of sight', 'grid and graph SLAM (few walls within 4 m)'),
        ('S4 Corridor', '7.8 m corridor 0.8 m wide with five side rooms, three pillars', 'degenerate matching along the corridor', 'grid and graph SLAM along x; EKF (few pillars)')]))
    o.append(sec('Metrics'))
    o.append(p('The firmware computes the metrics on the fly; the engine counts the map metrics in the STATS job, so they '
               'cost 0.3 ms instead of 19 ms. The absolute trajectory error [36] needs no alignment because '
               'the start pose is known:'))
    o.append(EQ(r'\mathrm{ATE} = \sqrt{\frac1T\sum_{t=1}^{T}\left\|\mathbf p_t - \hat{\mathbf p}_t\right\|^2},\qquad e_\theta = \sqrt{\frac1T\sum_t \operatorname{wrap}(\theta_t - \hat\theta_t)^2}', 'ate'))
    o.append(EQ(r'\epsilon_t = (\mathbf x_t - \hat{\mathbf x}_t)^\top\boldsymbol\Sigma_{t}^{-1}(\mathbf x_t - \hat{\mathbf x}_t),\qquad \text{consistent if } \epsilon_t \in [\chi^2_3(0.025),\ \chi^2_3(0.975)] = [0.22,\ 9.35]\ \text{for 95 \% of the steps}', 'nees', 13.5))
    o.append(EQ(r'\text{coverage} = \frac{|\{c : T(c) = 0,\ L(c) \le -2\}|}{|\{c : T(c) = 0,\ c\ \text{reachable}\}|},\qquad \text{accuracy} = \frac{\mathrm{TP} + \mathrm{TN}}{\mathrm{TP} + \mathrm{TN} + \mathrm{FP} + \mathrm{FN}}\ \text{over the known cells}', 'cov', 13.5))
    o.append(table('metrics', 'Metrics of a run (one CSV line per run on the UART).', ['Metric', 'Definition', 'Source'], [
        ('ATE, e_theta', D.eref('ate') + ', every step', 'CPU (truth from the simulation)'),
        ('NEES', D.eref('nees') + ': share of steps inside the 95 % band (EKF, FastSLAM with the particle covariance)', 'CPU'),
        ('coverage', D.eref('cov') + ' at 250, 500, 1 000 steps and at the end; steps to 90 %', 'STATS: TN, TP counts'),
        ('map accuracy', D.eref('cov') + '; false occupied (FP) and missed walls (FN) separately', 'STATS'),
        ('entropy', 'H(m) of ' + D.eref('ig') + ' over time; at the end', 'STATS: H_SUM'),
        ('path length, collisions, time', 'travelled distance, safety stops, steps until the stop rule', 'CPU'),
        ('loop closures', 'accepted and rejected closures; false closures (truth error of the closure &gt; 0.2 m)', 'CPU (graph SLAM)'),
        ('compute', 'engine clocks per step by job, CPU clocks per step', 'CYCLES, BUSY_ACC, cycle counter')]))
    o.append(sec('Test cases'))
    o.append(p('The test cases check the system end to end; the unit-level verification of the RTL is in Chapter 10. Each '
               'has an acceptance criterion that the implementation must meet, or the design must be revised.'))
    o.append(table('tc', 'Scenario test cases and acceptance criteria.', ['ID', 'Run', 'Acceptance criterion'], [
        ('TC-1', 'Mapping with known poses (oracle back-end), every world, P2', 'accuracy &ge; 98 % of the known cells; coverage &ge; 95 % of the reachable free cells'),
        ('TC-2', 'Odometry only (no correction), Loop, 1 000 steps', 'ATE &gt; 0.3 m (the baseline the back-ends must beat)'),
        ('TC-3', 'EKF-SLAM, Pillars, P2, 8 seeds', 'ATE &lt; 5 cm; NEES inside the 95 % band in &ge; 85 % of the steps; no false new landmarks'),
        ('TC-4', 'FastSLAM 2.0, Pillars and Rooms, P2, 8 seeds', 'ATE &lt; 8 cm; N<sub>eff</sub> &lt; 2 in &lt; 5 % of the steps'),
        ('TC-5', 'Grid and graph SLAM, Loop, P2, 8 seeds', 'graph: &ge; 1 accepted closure per run, 0 false closures, ATE after the closure &lt; 6 cm; grid: ATE reported'),
        ('TC-6', 'All back-ends x policies, Rooms', 'every combination reaches 90 % coverage within 1 500 steps or stops with a reason'),
        ('TC-7', 'P3 against P2, Loop and Corridor, grid and graph SLAM', 'reported: ATE and path length; hypothesis H4 (Section 4.4)'),
        ('TC-8', 'Hardware against software (Accel page): every job with random parameters', 'identical results; speed-up printed'),
        ('TC-9', 'Bench: 384 runs, UART on', 'CSV complete and parsable; per-run CRC equal to the PC build'),
        ('TC-10', 'Determinism: one run on the board, the PC and the browser', 'identical CRC of poses and map after every 100 steps')],
        cls=('m', '', '')))
    o.append(sec('Experiment plan and hypotheses'))
    o.append(p('The Bench page sweeps the full matrix: 4 back-ends x 3 policies x 4 worlds x 8 seeds = 384 runs of up to '
               '1 500 steps, about an hour on the board with the display off (Section 8.3). The comparison is organised '
               'around hypotheses taken from the literature, so that the results answer questions rather than produce a '
               'table:'))
    o.append(table('hyp', 'Hypotheses tested by the benchmark.', ['ID', 'Hypothesis', 'Evidence'], [
        ('H1', 'Landmark back-ends (EKF, FastSLAM) beat scan back-ends on Pillars and lose on Corridor', 'ATE per world'),
        ('H2', 'Graph SLAM has the lowest ATE on Loop; grid SLAM the highest', 'ATE, closures'),
        ('H3', 'P2 reaches 90 % coverage with a shorter path than P1 on Rooms; P1 is never worse on Corridor', 'path length to 90 %'),
        ('H4', 'P3 lowers the ATE of grid and graph SLAM on Loop at the cost of path length (active loop closing [2, 9])', 'ATE, path length'),
        ('H5', 'With D-opt, P3 behaves monotonically: the D-opt at the end decreases with more revisits (Carrillo et al. [6])', 'D-opt traces'),
        ('H6', 'EKF-SLAM is consistent (NEES) on Pillars and becomes inconsistent on long loops (linearisation)', 'NEES share'),
        ('H7', 'The engine makes grid and graph SLAM real-time on the PicoRV32; FastSLAM remains CPU-bound', 'clocks per step')],
        cls=('m', '', '')))
    return o
