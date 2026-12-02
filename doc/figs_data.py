"""Figures computed with the reference model (slamref.py): worlds, mapping, distance field, scan matching,
frontiers and information gain, tables of the cell formats, clock counts."""
import base64, io, math
import numpy as np
from PIL import Image
from svg import *
import slamref as R

_cache = {}


def png(rgb, scale):
    """numpy HxWx3 uint8 (row 0 = top) -> data URI, nearest-neighbour upscaled"""
    im = Image.fromarray(rgb.astype(np.uint8), 'RGB')
    im = im.resize((im.width * scale, im.height * scale), Image.NEAREST)
    b = io.BytesIO()
    im.save(b, 'PNG', optimize=True)
    return 'data:image/png;base64,' + base64.b64encode(b.getvalue()).decode()


def image(x, y, w, h, uri):
    return f'<image x="{x}" y="{y}" width="{w}" height="{h}" href="{uri}" preserveAspectRatio="none"/>'


def hexrgb(h):
    return [int(h[i:i + 2], 16) for i in (1, 3, 5)]


def truth(name):
    k = 't' + name
    if k not in _cache:
        _cache[k] = R.raster(R.WORLDS[name]['shapes'])
    return _cache[k]


def world_rgb(m):
    img = np.full((R.GH, R.GW, 3), 255, np.uint8)
    img[m] = (52, 58, 64)
    return img[::-1]


def to_px(ax, ay, x, y, s):
    """metres -> svg (map drawn at s units per cell, y up)"""
    return ax + x / R.CELL * s, ay + (R.GH - y / R.CELL) * s


# ---------------------------------------------------------------- the four worlds
def fig_worlds():
    W, H = 820, 640
    o = ''
    s = 2.85
    names = list(R.WORLDS)
    for i, n in enumerate(names):
        ax, ay = 30 + (i % 2) * 400, 40 + (i // 2) * 300
        m = truth(n)
        o += image(ax, ay, R.GW * s, R.GH * s, png(world_rgb(m), 2))
        o += rect(ax, ay, R.GW * s, R.GH * s, 'none', '#9AA0A6', 0, 1)
        for sh in R.WORLDS[n]['shapes']:
            if sh[0] == 'c':
                px, py = to_px(ax, ay, sh[1], sh[2], s)
                o += circle(px, py, 5.2, 'none', AMB, 1.6)
        x, y, th = R.WORLDS[n]['start']
        px, py = to_px(ax, ay, x, y, s)
        o += circle(px, py, 7, CRIM, WHITE, 1.5)
        o += line(px, py, px + 13 * math.cos(th), py - 13 * math.sin(th), WHITE, 2)
        o += text(ax, ay - 14, f'S{i + 1}  {n}', 13, 'start', 'bold')
        o += text(ax + R.GW * s, ay - 14, R.WORLDS[n]['desc'], 10.5, 'end', fill=SUB)
    o += legend(30, 628, [('#343A40', 'wall (truth bit T = 1)'), ((WHITE, AMB), 'pillar (landmark)'), ((CRIM, CRIM), 'start pose')], 190)
    o += text(790, 628, '8.0 m x 6.0 m, 128 x 96 cells of 6.25 cm', 10.5, 'end', fill=SUB)
    return svg(W, H, o)


# ---------------------------------------------------------------- mapping example
PATH = [(0.6, 3.0, 0.0), (1.2, 3.0, 0.0), (1.6, 2.95, -0.8), (1.6, 2.2, -1.57), (1.6, 1.6, -1.2), (2.0, 1.2, -0.4),
        (2.8, 1.1, 0.2)]


def mapping():
    if 'map' not in _cache:
        m = truth('Rooms')
        L = np.zeros((R.GH, R.GW), int)
        for p in PATH:
            R.integrate(L, m, p)
        _cache['map'] = L
    return _cache['map']


def occ_rgb(L):
    v = np.clip(128 - L * 8.5, 0, 255).astype(np.uint8)
    img = np.stack([v, v, v], -1)
    img[L == 0] = (214, 222, 230)
    return img


def fig_mapping():
    """log-odds after 7 scans in Rooms; one scan drawn; the profile of one beam"""
    W, H = 820, 360
    o = ''
    L = mapping()
    s = 3.0
    ax, ay = 20, 34
    o += image(ax, ay, R.GW * s, R.GH * s, png(occ_rgb(L)[::-1], 2))
    o += rect(ax, ay, R.GW * s, R.GH * s, 'none', '#9AA0A6', 0, 1)
    pts = [to_px(ax, ay, p[0], p[1], s) for p in PATH]
    o += poly(pts, CRIM, 1.8, dash='4 3')
    last = PATH[-1]
    sc = R.scan(truth('Rooms'), last)
    lx, ly = to_px(ax, ay, last[0], last[1], s)
    for a, r, hit in sc:
        ang = a + last[2]
        ex, ey = lx + r * s * math.cos(ang), ly - r * s * math.sin(ang)
        o += line(lx, ly, ex, ey, '#E9A23B', 0.6)
        if hit:
            o += circle(ex, ey, 1.8, CRIM, 'none', 0)
    for p in pts:
        o += circle(p[0], p[1], 3.5, WHITE, CRIM, 1.3)
    o += circle(lx, ly, 6, CRIM, WHITE, 1.4)
    o += text(ax, ay - 14, 'occupancy grid after 7 scans (Rooms, poses known)', 12, 'start', 'bold')
    # beam profile
    A = Axes(470, 50, 320, 200, (0, 40), (-16, 16))
    o += A.frame([0, 10, 20, 30, 40], [-14, -8, -2, 0, 2, 8, 14], 'cells along the beam from the robot', 'log-odds L (units of 0.25 nat)', size=10.5)
    # one beam of the last scan toward the east wall in the room
    a, r, hit = sc[0]
    rr = int(r)
    xs = list(range(0, 41))
    one = [R.L_FREE if c < rr else (R.L_OCC if c == rr else 0) for c in xs]
    o += A.curve(xs, one, BLU, 1.6)
    xx, yy = [], []
    for c in xs:
        px, py = last[0] / R.CELL + c * math.cos(last[2] + a) + 0.5, last[1] / R.CELL + c * math.sin(last[2] + a)
        ix, iy = int(px), int(py)
        xx.append(c)
        yy.append(L[iy, ix] if 0 <= ix < R.GW and 0 <= iy < R.GH else 0)
    o += A.curve(xx, yy, CRIM, 1.8)
    o += line(A.x, A.py(2), A.x + A.w, A.py(2), GRN, 1, '5 3') + line(A.x, A.py(-2), A.x + A.w, A.py(-2), GRN, 1, '5 3')
    o += label(A.x + A.w - 4, A.py(2) - 8, 'occupied: L >= 2', GRN, 10, 'end')
    o += label(A.x + A.w - 4, A.py(-2) + 10, 'free: L <= -2', GRN, 10, 'end')
    o += label(A.x + 6, A.py(14) + 6, 'one scan: L_free = -2 per crossed cell, L_occ = +3 at the hit', BLU, 10)
    o += label(A.x + 6, A.py(11) + 6, 'map after the 7 scans (clamped to -14 .. +14)', CRIM, 10)
    o += legend(470, 336, [(('#D6DEE6', '#9AA0A6'), 'unknown (L = 0)'), ('#2A2A2A', 'occupied'), ((WHITE, '#9AA0A6'), 'free')], 112)
    return svg(W, H, o)


def hexcol(t):
    return '#%02X%02X%02X' % tuple(t)


# ---------------------------------------------------------------- distance field and matching
D_COLS = ['#C51A4A', '#E2557A', '#F08DA6', '#F6B9C9', '#F9D8E1', '#FBE8EE', '#FDF4F7', '#FFFFFF']


def lfield():
    if 'D' not in _cache:
        L = mapping()
        _cache['D'] = R.chamfer(L >= 2)
    return _cache['D']


def fig_lfield():
    W, H = 820, 330
    o = ''
    D = lfield()
    s = 3.0
    ax, ay = 20, 34
    img = np.array([hexrgb(D_COLS[d]) for d in range(8)], np.uint8)[D]
    o += image(ax, ay, R.GW * s, R.GH * s, png(img[::-1], 2))
    o += rect(ax, ay, R.GW * s, R.GH * s, 'none', '#9AA0A6', 0, 1)
    o += text(ax, ay - 14, 'distance field D of the map of the previous figure (3 bits, half cells)', 12, 'start', 'bold')
    # weight table
    w = R.lf_weights()
    A = Axes(470, 50, 320, 190, (-0.5, 7.5), (0, 270))
    o += A.frame(range(8), [0, 64, 128, 192, 255], 'D (half cells: 0 = on an occupied cell, 7 = 3.5 cells or more)', 'score weight w[D]', size=10.5)
    for d in range(8):
        o += rect(A.px(d) - 13, A.py(w[d]), 26, A.py(0) - A.py(w[d]), D_COLS[d] if d < 7 else '#EEEEEE', CRIM, 0, 1)
        o += text(A.px(d), A.py(w[d]) - 9, str(w[d]), 10, fill=INK)
    xs = np.linspace(0, 7, 60)
    o += A.curve(xs, 255 * np.exp(-xs ** 2 / 8), BLU, 1.3, '4 3')
    o += label(A.px(2.3), A.py(220), 'Gaussian of sigma = 2 half cells', BLU, 10)
    o += label(A.px(2.3), A.py(198), 'w[7] = 0: far from every wall', BLU, 10)
    return svg(W, H, o)


def match_example():
    if 'csm' not in _cache:
        D = lfield()
        last = PATH[-1]
        sc = R.scan(truth('Rooms'), last)
        pts = [(r * math.cos(a), r * math.sin(a)) for b, (a, r, hit) in enumerate(sc) if hit and b % 2 == 0]
        x0, y0 = last[0] / R.CELL, last[1] / R.CELL
        err = (1.6, -1.1, math.radians(3.0))          # the prediction is off by 10 cm, -7 cm and 3 degrees
        S = R.csm(D, pts, (x0 + err[0], y0 + err[1], last[2] + err[2]))
        _cache['csm'] = (S, err, len(pts))
    return _cache['csm']


def heat(v):
    """0..1 -> crimson ramp"""
    a = np.array(hexrgb('#FFFFFF')), np.array(hexrgb('#F6B9C9')), np.array(hexrgb('#C51A4A')), np.array(hexrgb('#5A0B22'))
    v = np.clip(v, 0, 1) * 3
    i = np.minimum(v.astype(int), 2)
    f = (v - i)[..., None]
    A = np.stack(a)
    return (A[i] * (1 - f) + A[i + 1] * f).astype(np.uint8)


def fig_csm():
    W, H = 820, 300
    S, err, nb = match_example()
    o = ''
    nth = S.shape[0]
    mx = S.max()
    k0, j0, i0 = np.unravel_index(S.argmax(), S.shape)
    cs = 7.2
    for k in range(nth):
        ax, ay = 22 + k * 88, 58
        img = heat((S[k] - S.min()) / (mx - S.min()))[::-1]
        o += image(ax, ay, 13 * cs, 13 * cs, png(img, 8))
        o += rect(ax, ay, 13 * cs, 13 * cs, 'none', '#9AA0A6', 0, 0.8)
        dth = (k - nth // 2) * 1.5
        o += text(ax + 13 * cs / 2, ay - 12, f'{dth:+.1f} deg', 10.5, fill=CRIM if k == k0 else SUB, weight='bold' if k == k0 else 'normal')
        o += text(ax + 13 * cs / 2, ay + 13 * cs + 12, f'max {S[k].max()}', 9.5, fill=SUB)
        if k == k0:
            o += rect(ax + i0 * cs, ay + (12 - j0) * cs, cs, cs, 'none', BLU, 0, 1.8)
    o += text(22, 22, f'score volume of one MATCH job: 9 rotations x 13 x 13 translations (step 0.5 cell), {nb} endpoints', 12, 'start', 'bold')
    tx, ty = -err[0], -err[1]
    o += label(22, 200, f'The prediction was off by ({err[0] * 6.25:.0f} mm, {err[1] * 6.25:.0f} mm, +3.0 deg); the best candidate (blue) is '
               f'slice {k0 - nth // 2:+d} (-{1.5 * (nth // 2 - k0):.1f} deg),', INK, 10.5)
    o += label(22, 216, f'offset ({(i0 - 6) * 0.5:+.1f}, {(j0 - 6) * 0.5:+.1f}) cells against the true correction ({tx:+.1f}, {ty:+.1f}): within one step '
               'of 0.5 cell; the fine search (step 1/8 cell, 0.375 deg) refines it.', INK, 10.5)
    o += label(22, 236, 'The peak is narrow in rotation and wider along the corridor (x): the covariance of the match (Section 2.3) '
               'is larger along x.', SUB, 10.5)
    for i, t in enumerate(['low', '', '', 'high']):
        pass
    bar = heat(np.linspace(0, 1, 100)[None, :].repeat(6, 0))
    o += image(560, 262, 200, 12, png(bar, 1))
    o += text(552, 268, 'low', 10, 'end', fill=SUB) + text(768, 268, 'high score', 10, 'start', fill=SUB)
    return svg(W, H, o)


# ---------------------------------------------------------------- frontiers and information gain
def fig_frontier():
    W, H = 820, 350
    o = ''
    L = mapping()
    f = R.frontiers(L)
    cl = R.clusters(f)
    s = 3.0
    ax, ay = 20, 34
    img = occ_rgb(L)
    img[f] = hexrgb('#1E8C4E')
    o += image(ax, ay, R.GW * s, R.GH * s, png(img[::-1], 2))
    o += rect(ax, ay, R.GW * s, R.GH * s, 'none', '#9AA0A6', 0, 1)
    o += text(ax, ay - 14, f'{int(f.sum())} frontier cells in {len(cl)} clusters, information gain of each centroid', 12, 'start', 'bold')
    rows = []
    lx, ly = PATH[-1][0] / R.CELL, PATH[-1][1] / R.CELL
    for c in cl:
        cy = sum(p[0] for p in c) / len(c)
        cx = sum(p[1] for p in c) / len(c)
        q = min(c, key=lambda p: (p[0] - cy) ** 2 + (p[1] - cx) ** 2)
        ig = R.gain(L, q[1], q[0])
        d = math.hypot(q[1] - lx, q[0] - ly) * R.CELL
        rows.append((q, len(c), ig, d))
    rows.sort(key=lambda r: -r[2])
    lam = 1.0
    best_u = max(rows, key=lambda r: r[2] * math.exp(-lam * r[3]))
    best_n = min(rows, key=lambda r: r[3])
    for i, (q, n, ig, d) in enumerate(rows):
        px, py = ax + (q[1] + 0.5) * s, ay + (R.GH - q[0] - 0.5) * s
        col = BLU if (q, n, ig, d) == best_u else GRN
        o += circle(px, py, 4 + math.sqrt(ig) * 0.55, 'none', col, 1.6)
        o += text(px + 8, py - 9, str(i + 1), 10.5, 'start', 'bold', col)
    lpx, lpy = ax + lx * s, ay + (R.GH - ly) * s
    o += circle(lpx, lpy, 6, CRIM, WHITE, 1.4)
    # table
    x0 = 455
    o += text(x0, 56, '#', 10.5, 'start', 'bold') + text(x0 + 26, 56, 'cells', 10.5, 'start', 'bold')
    o += text(x0 + 80, 56, 'IG (bits)', 10.5, 'start', 'bold') + text(x0 + 150, 56, 'dist. (m)', 10.5, 'start', 'bold')
    o += text(x0 + 220, 56, 'IG e^(-d)', 10.5, 'start', 'bold')
    for i, (q, n, ig, d) in enumerate(rows[:12]):
        y = 76 + i * 18
        col = BLU if (q, n, ig, d) == best_u else (GRN if (q, n, ig, d) == best_n else INK)
        o += text(x0, y, str(i + 1), 10.5, 'start', fill=col) + text(x0 + 26, y, str(n), 10.5, 'start', fill=col)
        o += text(x0 + 80, y, f'{ig:.0f}', 10.5, 'start', fill=col) + text(x0 + 150, y, f'{d:.2f}', 10.5, 'start', fill=col)
        o += text(x0 + 220, y, f'{ig * math.exp(-lam * d):.0f}', 10.5, 'start', fill=col)
    o += label(x0, 76 + min(12, len(rows)) * 18 + 8, 'blue: best utility (policy P2); green: nearest (policy P1)', SUB, 10)
    o += legend(20, 338, [('#1E8C4E', 'frontier cell'), ((WHITE, GRN), 'cluster (size ~ IG)')], 140)
    _cache['frontier_rows'] = rows
    return svg(W, H, o)


# ---------------------------------------------------------------- entropy table
def fig_entropy():
    W, H = 820, 250
    o = ''
    A = Axes(70, 20, 330, 170, (-16.5, 15.5), (0, 1.05))
    o += A.frame([-16, -12, -8, -4, 0, 4, 8, 12], [0, 0.25, 0.5, 0.75, 1.0], 'L (units of 0.25 nat)', 'H(L) (bits)', fmt=str, yfmt=lambda v: f'{v:.2f}', size=10.5)
    lut = R.entropy_lut()
    for v, h, q in lut:
        col = '#D5D9DD'
        if v >= 2:
            col = '#F6B9C9'
        if v <= -2:
            col = '#CFE3FF'
        o += rect(A.px(v) - 4.5, A.py(q / 128), 9, A.py(0) - A.py(q / 128), col, '#7D8790', 0, 0.6)
    xs = np.linspace(-16, 15, 200)
    p = 1 / (1 + np.exp(-xs * 0.25))
    o += A.curve(xs, -(p * np.log2(p) + (1 - p) * np.log2(1 - p)), CRIM, 1.6)
    o += label(A.px(-15.5), A.py(0.98), 'free (L <= -2)', BLU, 10) + label(A.px(4), A.py(0.98), 'occupied (L >= 2)', CRIM, 10)
    A2 = Axes(480, 20, 310, 170, (-16.5, 15.5), (0, 1.0))
    o += A2.frame([-16, -12, -8, -4, 0, 4, 8, 12], [0, 0.25, 0.5, 0.75, 1.0], 'L (units of 0.25 nat)', 'p = 1 / (1 + e^-L/4)', yfmt=lambda v: f'{v:.2f}', size=10.5)
    o += A2.curve(xs, p, BLU, 1.6)
    for v, c in ((R.L_FREE, BLU), (R.L_OCC, CRIM)):
        pp = 1 / (1 + math.exp(-v * 0.25))
        o += circle(A2.px(v), A2.py(pp), 4, c, WHITE, 1)
        o += label(A2.px(v) + 8, A2.py(pp) + (14 if v < 0 else -12), f'{"L_free" if v < 0 else "L_occ"} = {v}: p = {pp:.2f}', c, 10)
    return svg(W, H, o)


# ---------------------------------------------------------------- clocks: hardware against software
def job_table():
    B = R.BEAMS
    P = R.MATCH_PTS
    jobs = [
        ('SIMSCAN', '128 beams, 30 cells each (truth)', R.clk_cast(30, B), B * 30 * R.SW['cast_cell'] + B * 300),
        ('INTEGRATE', '128 beams, 30 cells each', R.clk_cast(30, B, True), B * 30 * R.SW['rmw_cell'] + B * 300),
        ('LFIELD', '128 x 96 cells, two passes', R.clk_lf(), R.GW * R.GH * R.SW['lf_cell']),
        ('MATCH coarse', '9 x 13 x 13 candidates, 64 points', R.clk_match(9, 13, 13, P), R.sw_match(9, 13, 13, P)),
        ('MATCH fine', '5 x 5 x 5 candidates, 64 points', R.clk_match(5, 5, 5, P), R.sw_match(5, 5, 5, P)),
        ('MATCH loop', '13 x 17 x 17 candidates, 64 points', R.clk_match(13, 17, 17, P), R.sw_match(13, 17, 17, P)),
        ('SCORE', '64 poses, 64 points', R.clk_score(64, P), 64 * P * (R.SW['rot'] + R.SW['match_lookup'])),
        ('STATS', '128 x 96 cells', R.clk_stats(), R.GW * R.GH * R.SW['stats_cell']),
        ('GAIN', '16 candidates, 32 beams', R.clk_gain(16), 16 * 32 * 40 * R.SW['gain_cell']),
        ('CLEAR', '128 x 96 cells', R.clk_clear(), R.GW * R.GH * 12),
        ('VRANK1', '27 x 27 (EKF, 12 landmarks)', R.clk_rank1(27, 27), 27 * 27 * R.SW['fma']),
        ('VGEMV', '27 x 5', R.clk_gemv(27, 5), 27 * 5 * R.SW['fma']),
    ]
    return jobs


def fig_speed():
    W, H = 820, 350
    jobs = job_table()
    o = ''
    A = Axes(150, 20, 590, 260, (2, 8), (0, len(jobs)))
    for v in range(2, 9):
        o += line(A.px(v), A.y, A.px(v), A.y + A.h, '#E6E9EC', 1)
        o += text(A.px(v), A.y + A.h + 12, ['100', '1 k', '10 k', '100 k', '1 M', '10 M', '100 M'][v - 2], 10.5, fill=SUB)
    o += text(A.x + A.w / 2, A.y + A.h + 30, 'clocks per job (log scale); at 45 MHz, 45 k clocks = 1 ms', 11, fill=INK)
    for i, (n, d, hw, sw) in enumerate(jobs):
        y = A.y + i * (A.h / len(jobs)) + 3
        bh = (A.h / len(jobs) - 6) / 2
        o += rect(A.x, y, A.px(math.log10(hw)) - A.x, bh, CRIM_F, CRIM, 0, 1)
        o += rect(A.x, y + bh, A.px(math.log10(sw)) - A.x, bh, '#E7F0FC', BLU, 0, 1)
        o += text(A.x - 8, y + bh, n, 10.5, 'end', 'bold')
        o += text(A.px(math.log10(sw)) + 6, y + bh, f'x {sw / hw:,.0f}', 10.5, 'start', fill=BLU)
    o += legend(450, 338, [('hw', 'SLAM engine'), ('ctl', 'software on the PicoRV32 (estimate)')], 120)
    return svg(W, H, o)


if __name__ == '__main__':
    for n, d, hw, sw in job_table():
        print(f'{n:14s} {hw:8d} {sw:10d} {sw / hw:7.1f}')
