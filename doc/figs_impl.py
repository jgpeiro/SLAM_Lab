"""Figures of the design document updated to the implementation as built (README): the same drawing code as
figs_blocks.py with the changes of the implementation applied (CPU FPU instead of the vector unit, memory sizes,
matcher without endpoint tables, planner on the coarse grid, firmware file names).
usage: python3 doc/figs_impl.py   -> docs/figs/*.svg and *.png (rsvg-convert)"""
import os, re, inspect, subprocess
import figs_blocks as FB
import figs_data as FD

SRC = inspect.getsource(FB)


def variant(name, new, subs):
    """the source of FB.<name> with the replacements, compiled in the namespace of figs_blocks"""
    m = re.search(r'^def %s\(.*?(?=^def |^# ---|^if __name__)' % name, SRC, re.S | re.M)
    code = m.group(0).replace('def %s(' % name, 'def %s(' % new, 1)
    for a, b in subs:
        assert a in code, (name, a)
        code = code.replace(a, b)
    ns = vars(FB)
    exec(code, ns)
    return ns[new]


soc = variant('fig_soc', 'fig_soc_impl', [
    ("('RV32IMC', '45 MHz', 'firmware', 'fw/*.c')", "('RV32IMC + Zfinx', '45 MHz', 'FPU on PCPI:', 'FP32 add, mul, div, sqrt')"),
    ("('RAM 48 KB', 'code, data, stack')", "('RAM 56 KB', 'code, data, stack')"),
    ("'2 x 768 x 32 bit'", "'2 x 512 x 32 bit'"),
    ("'shape, arc, text, icon, span, MAP'", "'shape, arc, text, span, MAP'"),
    ("('ray caster, LF,', 'matcher, stats,', 'Gaussian')", "('ray caster, field,', 'matcher, stats,', 'Gaussian')"),
    ("box(570, 404, 120, 72, 'vector FPU', ('FP32 multiply-add', 'RANK1, GEMV'), 'hw', 11.5)",
     "box(570, 404, 120, 72, 'tables', ('w[D], H(L), sin', 'in LUTs'), 'n', 11.5)")])

engine = variant('fig_engine', 'fig_engine_impl', [
    ("'match window', 'VFU descriptors'", "'match window', 'STATS results'"),
    ("('128 x {hit, range Q7.8}', 'endpoints (x, y)')", "('128 x {hit, range Q7.8}', 'read by RCU and CSM')"),
    ("('rotate 2 pts / clock,', '2 lookups / clock, argmax')", "('endpoints recomputed,', '1 point / clock, argmax')"),
    ("             ('VFU: vector FPU', ('FP32 a*b, c + p, RNE', 'RANK1, GEMV, AXPY'))]", "             ]"),
    ("o += line(205, 78, 205, 446, CRIM, 1.1)", "o += line(205, 78, 205, 354, CRIM, 1.1)"),
    ("('A: VFU read / CPU', 'B: VFU write,', 'unit results', '(scores, lists)')", "('A: GAIN read / CPU', 'B: unit results,', '(scores, lists)', 'CPU writes')"),
    ("    o += path([(430, 446), (480, 446)], GRN, start=True)\n", ""),
    ("'RCU writes ranges and hits; CSM reads endpoints'", "'RCU writes ranges and hits; CSM reads them for every candidate'")])

fw = variant('fig_fw', 'fig_fw_impl', [
    ("'slam.c', 'common step, metrics'", "'run.c', 'step, metrics, CRC'"),
    ("'drive.c', 'pure pursuit, safety'", "'la.c', '3 x 3 algebra'"),
    ("'explore.c', 'frontiers, utility, BFS'", "'explore.c', 'frontiers, BFS, driving'"),
    ("'tables.c', 'generated'", "'text.c, worlds.h', 'generated'"),
    ("'fmath.c', 'sin, cos, atan2, sqrt, exp, log'", "'fmath.c', 'sin, cos, atan2, exp, log'")])

bram_impl = [('CPU RAM 56 KB', 28, 'cpu'), ('display list', 4, 'ctl'), ('gdata', 2, 'ctl'), ('small font', 2, 'ctl'),
             ('line buffers', 2, 'ctl'), ('grid {T, D, L}', 6, 'hw'), ('VRAM', 2, 'hw')]
bsram = variant('fig_bsram', 'fig_bsram_impl', [
    ("for n, k, kind in BRAM:", "for n, k, kind in BRAM_I:"),
    ("idx = [q[0] for q in BRAM].index(n)", "idx = [q[0] for q in BRAM_I].index(n)"),
    ("'46 block RAMs of 18 Kbit (2 KB): 45 used'", "'46 block RAMs of 18 Kbit (2 KB): 46 used'"),
    ("'Diffusion Policy Lab on the Tang Nano 20K: 43 used'", "'as built: the large font and the icons gave their blocks to the CPU'"),
    ("'Distributed RAM (RAM16SDP4) for the scan buffer (128 x 17), the slice table (32 x 32), the map row buffers and the '\n                       'small register files.'",
     "'Distributed RAM (RAM16SDP4) for the scan buffer, the slice table, the beam list of the matcher, the map row buffers.'")])
FB.BRAM_I = bram_impl

policy = variant('fig_policy', 'fig_policy_impl', [
    ("('frontier list (VRAM)', 'entropy, coverage', '12.6 k clocks')", "('counts, entropy,', 'coverage, accuracy', '12.6 k clocks')"),
    ("'clusters (CPU)', ('8-connected groups', '>= 8 cells', 'centroid -> goal cell', 'clearance D >= 4')",
     "'frontiers (CPU)', ('coarse grid 64 x 48:', 'free block next to', 'unknown block; clusters', '>= 8 cells')"),
    ("('16 candidates,', '32 beams each:'", "('up to 32 candidates,', '32 beams each:'"),
    ("('BFS on a 64 x 48', 'grid of 2 x 2 cells', 'free and D >= 4', '~3 ms')", "('BFS on the 64 x 48', 'grid of 2 x 2 cells', 'free and D >= 6', '(19 cm clearance)')")])

concept = variant('fig_concept', 'fig_concept_impl', [
    ("'information gain, FP32 vector unit'", "'information gain; FPU for the CPU'")])

FIGS = [('concept', concept), ('soc', soc), ('engine', engine), ('bsram', bsram), ('fw', fw), ('policy', policy),
        ('board', FB.fig_board), ('cellword', FB.fig_cellword), ('rcu', FB.fig_rcu), ('graph', FB.fig_graph),
        ('worlds', FD.fig_worlds), ('mapping', FD.fig_mapping), ('lfield', FD.fig_lfield), ('csm_scores', FD.fig_csm),
        ('frontier', FD.fig_frontier)]

if __name__ == '__main__':
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'figs')
    os.makedirs(out, exist_ok=True)
    for name, f in FIGS:
        s = f()
        if not s.lstrip().startswith('<svg'):
            s = s[s.index('<svg'):]
            s = s[:s.rindex('</svg>') + 6]
        if 'xmlns=' not in s[:200]:
            s = s.replace('<svg', '<svg xmlns="http://www.w3.org/2000/svg"', 1)
        p = os.path.join(out, name + '.svg')
        open(p, 'w').write(s)
        subprocess.run(['rsvg-convert', '-z', '1.5', '-b', 'white', '-o', p[:-4] + '.png', p], check=True)
        print(name)
