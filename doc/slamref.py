"""SLAM Lab reference model (design phase): the worlds, the sensor, the packed grid cell, occupancy mapping, the
likelihood field (chamfer distance), correlative scan matching, frontiers, information gain and the clock-count
model of the SLAM engine. Integer formats follow the design document; used to draw the figures and tables.
usage: imported by build_doc.py"""
import math
import numpy as np

# ---------------------------------------------------------------- geometry and formats
CELL = 1.0 / 16.0            # m per cell (6.25 cm)
GW, GH = 128, 96             # grid: 8.0 m x 6.0 m
FCLK = 45e6                  # system clock
L_UNIT = 0.25                # log-odds unit (nats) of the 5-bit cell field (Q2.2)
L_OCC, L_FREE, L_MIN, L_MAX = 3, -2, -14, 14
D_SAT = 7                    # chamfer distance saturates at 7 half-cells (3 bits)
RMAX_CELLS = 64              # 4.0 m lidar range
BEAMS = 128                  # lidar beams per scan (2.8 degrees)
MATCH_PTS = 64               # endpoints used by the matcher (every second beam)
ROBOT_R = 0.12


def wall(x0, y0, x1, y1):
    return ('r', min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))


def pillar(x, y, r=0.1):
    return ('c', x, y, r)


T = 0.125   # wall thickness (2 cells)


def outer():
    return [wall(0, 0, 8, T), wall(0, 6 - T, 8, 6), wall(0, 0, T, 6), wall(8 - T, 0, 8, 6)]


def hwall_doors(y, x0, x1, doors, w=0.8):
    """horizontal wall from x0 to x1 at height y with door openings centred at doors"""
    segs, x = [], x0
    for d in sorted(doors):
        a = d - w / 2
        if a > x:
            segs.append(wall(x, y - T / 2, a, y + T / 2))
        x = d + w / 2
    if x < x1:
        segs.append(wall(x, y - T / 2, x1, y + T / 2))
    return segs


def vwall(x, y0, y1):
    return wall(x - T / 2, y0, x + T / 2, y1)


WORLDS = {}
# S1 Rooms: corridor across the middle, two rooms below, three above, pillars in the rooms
WORLDS['Rooms'] = dict(
    shapes=outer() + hwall_doors(2.5, 0, 8, [1.6, 6.2]) + hwall_doors(3.5, 0, 8, [1.2, 4.0, 6.9])
    + [vwall(3.6, 0, 2.5), vwall(2.6, 3.5, 6), vwall(5.4, 3.5, 6), wall(4.6, 0.9, 5.4, 1.3)]
    + [pillar(1.0, 1.0), pillar(2.4, 1.6), pillar(6.6, 0.9), pillar(1.2, 4.9), pillar(4.2, 5.1), pillar(6.8, 4.6),
       pillar(7.2, 1.8)],
    start=(0.6, 3.0, 0.0), desc='office: corridor, five rooms, seven pillars')
# S2 Loop: a ring corridor round a central block; alcoves and boxes break the symmetry
WORLDS['Loop'] = dict(
    shapes=outer() + [wall(1.5, 1.5, 6.5, 4.5), wall(3.0, 4.5, 3.6, 4.9), wall(6.5, 2.2, 6.9, 2.8),
                      wall(0.12, 2.8, 0.5, 3.6), wall(4.6, 1.1, 5.2, 1.5)]
    + [pillar(0.7, 0.7), pillar(7.3, 5.3), pillar(7.3, 0.7), pillar(0.7, 5.3), pillar(2.2, 5.2), pillar(5.6, 0.75)],
    start=(0.75, 1.6, math.pi / 2), desc='ring corridor round a 5 x 3 m block, six pillars')
# S3 Pillar hall: open hall, twelve pillars, two wall stubs
_ph = [(1.2, 1.1), (2.9, 0.9), (4.8, 1.3), (6.7, 1.0), (1.6, 2.8), (3.6, 2.4), (5.4, 3.0), (7.0, 2.7),
       (1.1, 4.7), (3.0, 4.4), (4.9, 4.9), (6.6, 4.6)]
WORLDS['Pillars'] = dict(
    shapes=outer() + [wall(3.6, 3.6, 4.4, 3.75), vwall(7.4, 4.0, 5.9)] + [pillar(x, y) for x, y in _ph],
    start=(0.5, 3.0, 0.0), desc='open 8 x 6 m hall, twelve pillars, two wall stubs')
# S4 Corridor: a long featureless corridor with side rooms; few landmarks
WORLDS['Corridor'] = dict(
    shapes=outer() + hwall_doors(2.6, 0, 8, [1.4, 4.0, 6.6]) + hwall_doors(3.4, 0, 8, [2.7, 5.3])
    + [vwall(2.7, 0, 2.6), vwall(5.3, 0, 2.6), vwall(1.4, 3.4, 6), vwall(4.0, 3.4, 6), vwall(6.6, 3.4, 6)]
    + [pillar(0.9, 1.2), pillar(4.7, 4.7), pillar(7.1, 1.3)],
    start=(0.5, 3.0, 0.0), desc='7.8 m corridor (0.8 m wide), five side rooms, three pillars')


def raster(shapes):
    """truth bitmap [y][x], y up; a cell is a wall if its centre lies in a shape"""
    xs = (np.arange(GW) + 0.5) * CELL
    ys = (np.arange(GH) + 0.5) * CELL
    X, Y = np.meshgrid(xs, ys)
    m = np.zeros((GH, GW), bool)
    for s in shapes:
        if s[0] == 'r':
            m |= (X >= s[1]) & (X <= s[3]) & (Y >= s[2]) & (Y <= s[4])
        else:
            m |= (X - s[1]) ** 2 + (Y - s[2]) ** 2 <= s[3] ** 2
    return m


# ---------------------------------------------------------------- ray casting (Amanatides & Woo, in cells)
def cast(occ, x, y, a, rmax=RMAX_CELLS):
    """x, y in cells; returns (range in cells, list of visited cells, hit)"""
    dx, dy = math.cos(a), math.sin(a)
    ix, iy = int(math.floor(x)), int(math.floor(y))
    sx = 1 if dx >= 0 else -1
    sy = 1 if dy >= 0 else -1
    tdx = abs(1 / dx) if abs(dx) > 1e-9 else 1e9
    tdy = abs(1 / dy) if abs(dy) > 1e-9 else 1e9
    tmx = ((ix + 1 - x) if dx >= 0 else (x - ix)) * tdx
    tmy = ((iy + 1 - y) if dy >= 0 else (y - iy)) * tdy
    t, cells = 0.0, []
    while t < rmax:
        if not (0 <= ix < GW and 0 <= iy < GH):
            return rmax, cells, False
        if occ[iy, ix]:
            return t, cells, True
        cells.append((ix, iy))
        if tmx < tmy:
            t = tmx; tmx += tdx; ix += sx
        else:
            t = tmy; tmy += tdy; iy += sy
    return rmax, cells, False


def scan(occ, pose, beams=BEAMS, sigma=0.0, rng=None):
    x, y, th = pose[0] / CELL, pose[1] / CELL, pose[2]
    out = []
    for b in range(beams):
        a = th + 2 * math.pi * b / beams
        r, _, hit = cast(occ, x, y, a)
        if hit and sigma > 0:
            r += rng.normal(0, sigma / CELL)
        out.append((a - th, r, hit))
    return out


def integrate(L, occ_truth, pose, beams=BEAMS):
    """inverse sensor model on the 5-bit log-odds field (hardware semantics: free cells along the ray, + L_OCC at the hit)"""
    x, y, th = pose[0] / CELL, pose[1] / CELL, pose[2]
    for b in range(beams):
        a = th + 2 * math.pi * b / beams
        r, cells, hit = cast(occ_truth, x, y, a)
        for cx, cy in cells:
            L[cy, cx] = max(L_MIN, L[cy, cx] + L_FREE)
        if hit:
            ex, ey = int(math.floor(x + r * math.cos(a) + 0.5 * math.cos(a))), int(math.floor(y + r * math.sin(a) + 0.5 * math.sin(a)))
            if 0 <= ex < GW and 0 <= ey < GH:
                L[ey, ex] = min(L_MAX, L[ey, ex] + L_OCC)
    return L


def chamfer(occ):
    """two-pass chamfer distance in half-cells (2 orthogonal, 3 diagonal), saturating at D_SAT, as the LF builder"""
    D = np.where(occ, 0, D_SAT).astype(int)
    for y in range(GH):
        for x in range(GW):
            v = D[y, x]
            if x > 0: v = min(v, D[y, x - 1] + 2)
            if y > 0:
                v = min(v, D[y - 1, x] + 2)
                if x > 0: v = min(v, D[y - 1, x - 1] + 3)
                if x < GW - 1: v = min(v, D[y - 1, x + 1] + 3)
            D[y, x] = min(v, D_SAT)
    for y in range(GH - 1, -1, -1):
        for x in range(GW - 1, -1, -1):
            v = D[y, x]
            if x < GW - 1: v = min(v, D[y, x + 1] + 2)
            if y < GH - 1:
                v = min(v, D[y + 1, x] + 2)
                if x < GW - 1: v = min(v, D[y + 1, x + 1] + 3)
                if x > 0: v = min(v, D[y + 1, x - 1] + 3)
            D[y, x] = min(v, D_SAT)
    return D


def lf_weights(sigma_half=2.0):
    """score table w[d] for d = 0..7 half-cells: round(255 exp(-d^2 / 2 sigma^2)), 0 at saturation"""
    w = [int(round(255 * math.exp(-(d * d) / (2 * sigma_half ** 2)))) for d in range(8)]
    w[7] = 0
    return w


def csm(D, pts, pose, nth=9, dth=math.radians(1.5), nxy=13, step=0.5):
    """correlative matching: pts = (dx, dy) endpoints in the robot frame, cells; returns scores[th][iy][ix]"""
    w = lf_weights()
    x0, y0, t0 = pose
    S = np.zeros((nth, nxy, nxy), int)
    h = nxy // 2
    for k in range(nth):
        th = t0 + (k - nth // 2) * dth
        c, s = math.cos(th), math.sin(th)
        ex = np.array([x0 + c * px - s * py for px, py in pts])
        ey = np.array([y0 + s * px + c * py for px, py in pts])
        for j in range(nxy):
            for i in range(nxy):
                gx = np.floor(ex + (i - h) * step).astype(int)
                gy = np.floor(ey + (j - h) * step).astype(int)
                ok = (gx >= 0) & (gx < GW) & (gy >= 0) & (gy < GH)
                S[k, j, i] = sum(w[D[gy[m], gx[m]]] for m in range(len(pts)) if ok[m])
    return S


def classify(L):
    """0 unknown, 1 free, 2 occupied (thresholds of the engine)"""
    c = np.zeros(L.shape, int)
    c[L <= -2] = 1
    c[L >= 2] = 2
    return c


def frontiers(L):
    c = classify(L)
    f = np.zeros(L.shape, bool)
    for y in range(1, GH - 1):
        for x in range(1, GW - 1):
            if c[y, x] == 1 and (c[y - 1, x] == 0 or c[y + 1, x] == 0 or c[y, x - 1] == 0 or c[y, x + 1] == 0):
                f[y, x] = True
    return f


def entropy_lut():
    """H(L) in bits, Q1.7 (128 = 1 bit), for the 32 values of the 5-bit field"""
    out = []
    for v in range(-16, 16):
        p = 1 / (1 + math.exp(-v * L_UNIT))
        h = -(p * math.log2(p) + (1 - p) * math.log2(1 - p))
        out.append((v, h, int(round(h * 128))))
    return out


def clusters(f):
    pts = list(zip(*np.nonzero(f)))
    S = set(pts)
    seen, out = set(), []
    for p in pts:
        if p in seen:
            continue
        st, comp = [p], []
        seen.add(p)
        while st:
            q = st.pop()
            comp.append(q)
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    n = (q[0] + dy, q[1] + dx)
                    if n in S and n not in seen:
                        seen.add(n)
                        st.append(n)
        if len(comp) >= 8:
            out.append(comp)
    return out


def gain(L, cx, cy, beams=32):
    """information gain of a view from cell (cx, cy): sum of H over the cells each beam crosses until occupied"""
    lut = {v: q for v, _, q in entropy_lut()}
    c = classify(L)
    occ = c == 2
    tot = 0
    for b in range(beams):
        _, cells, _ = cast(occ, cx + 0.5, cy + 0.5, 2 * math.pi * b / beams)
        tot += sum(lut[int(L[yy, xx])] for xx, yy in cells)
    return tot / 128.0


# ---------------------------------------------------------------- clock-count model of the SLAM engine
def clk_cast(cells_per_beam, beams, rmw=False):
    """ray caster: a cell per clock, a beam setup of 22 clocks overlapped with the previous walk"""
    per = max(cells_per_beam + (6 if rmw else 4), 22)
    return 30 + beams * per


def clk_clear():
    return GW * GH + 8


def clk_lf():
    return 2 * (GW * GH + 2 * GH) + 16


def clk_match(nth, nx, ny, beams):
    return 20 + nth * (beams // 2 + 10 + nx * ny * (beams // 2)) + 8


def clk_score(n, beams):
    return 20 + n * (beams // 2 + 4 + beams // 2)


def clk_stats():
    return GW * GH + 2 * GW + 24


def clk_gain(n, beams=32, cells=40):
    return 20 + n * (beams * max(cells + 4, 22) + 6)


def clk_rank1(m, n):
    return 14 + m * n + 2 * m


def clk_gemv(m, n):
    return 16 + m * (max(n, 8) + 6)


# PicoRV32 (RV32IMC, fast multiplier, barrel shifter): software estimates per elementary operation (clocks),
# from instruction counts of the inner loops at ~4 clocks per instruction; to be measured with tb_soc PROFILE.
SW = dict(cast_cell=48, rmw_cell=64, lf_cell=2 * 58, stats_cell=70, match_lookup=40, rot=60,
          fma=230, gain_cell=55)


def sw_match(nth, nx, ny, beams):
    return nth * (beams * SW['rot'] + nx * ny * beams * SW['match_lookup'])


if __name__ == '__main__':
    for k, w in WORLDS.items():
        m = raster(w['shapes'])
        print(k, m.sum(), 'wall cells')
    print(lf_weights())
    print([q for _, _, q in entropy_lut()])
