"""SVG primitives in the style of the design documents: pastel blocks with coloured outlines, dashed groups,
Roboto text, light panel background. Units: a figure is 820 wide (the text column, 146 mm), 1 unit = 0.5 pt."""
import math

CRIM, CRIM_F = '#C51A4A', '#FCE8EE'
GRN, GRN_F = '#1E8C4E', '#E8F5EC'
BLU, BLU_F = '#1E5FBF', '#E7F0FC'
PUR, PUR_F = '#6B46C1', '#F1ECFB'
AMB, AMB_F = '#B7791F', '#FFF4E0'
INK, SUB, MUTE = '#222222', '#555555', '#8A9096'
PANEL, PANEL_B = '#F8F9FA', '#DDE1E4'
WHITE = '#FFFFFF'

PAL = {'hw': (CRIM_F, CRIM), 'mem': (GRN_F, GRN), 'ctl': (BLU_F, BLU), 'cpu': (PUR_F, PUR), 'ext': (AMB_F, AMB),
       'n': (WHITE, INK), 'g': ('#F1F3F5', '#9AA0A6')}


def esc(s):
    return str(s).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def defs():
    m = ''
    for name, col in (('a', INK), ('ac', CRIM), ('ab', BLU), ('ag', GRN), ('am', MUTE), ('ap', PUR)):
        m += (f'<marker id="{name}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" '
              f'orient="auto-start-reverse"><path d="M0 0.5L10 5L0 9.5z" fill="{col}"/></marker>')
    m += ('<pattern id="hatch" width="6" height="6" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">'
          '<rect width="6" height="6" fill="#FFFFFF"/><line x1="0" y1="0" x2="0" y2="6" stroke="#B8BEC4" stroke-width="1.6"/></pattern>')
    return f'<defs>{m}</defs>'


def svg(w, h, body, panel=True, maxw=None):
    bg = f'<rect x="0.5" y="0.5" width="{w - 1}" height="{h - 1}" fill="{PANEL}" stroke="{PANEL_B}"/>' if panel else ''
    st = f'width:100%;max-width:{maxw}px' if maxw else 'width:100%'
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" style="{st}" '
            f'font-family="Roboto" font-size="12">{defs()}{bg}{body}</svg>')


def text(x, y, s, size=12, anchor='middle', weight='normal', fill=INK, mono=False, italic=False, rot=None):
    fam = ' font-family="Roboto Mono"' if mono else ''
    it = ' font-style="italic"' if italic else ''
    tr = f' transform="rotate({rot} {x} {y})"' if rot is not None else ''
    return (f'<text x="{x:.1f}" y="{y + 0.35 * size:.1f}" font-size="{size}" text-anchor="{anchor}" '
            f'font-weight="{weight}" fill="{fill}"{fam}{it}{tr}>{esc(s)}</text>')


def rect(x, y, w, h, fill=WHITE, stroke=INK, rx=0, sw=1.2, dash=None, op=None):
    d = f' stroke-dasharray="{dash}"' if dash else ''
    o = f' fill-opacity="{op}"' if op is not None else ''
    return f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{d}{o}/>'


def box(x, y, w, h, title, subs=(), kind='n', size=13, mono=False, rx=6, stack=0, dash=None):
    fill, stroke = PAL[kind]
    out = ''
    for s in range(stack, 0, -1):
        out += rect(x - 6 * s, y - 6 * s, w, h, fill, stroke, rx)
    out += rect(x, y, w, h, fill, stroke, rx, dash=dash)
    if subs is None:
        subs = ()
    if isinstance(subs, str):
        subs = (subs,)
    lines = [title] + list(subs)
    lh = size + 4
    y0 = y + h / 2 - (len(lines) - 1) * lh / 2
    for i, s in enumerate(lines):
        if i == 0:
            out += text(x + w / 2, y0, s, size=size, weight='bold', fill=INK, mono=mono)
        else:
            out += text(x + w / 2, y0 + i * lh, s, size=size - 1.5, fill=SUB)
    return out


def group(x, y, w, h, label, kind='hw', lsize=12):
    fill, stroke = PAL[kind]
    col = {'hw': '#8C1238', 'mem': '#14603A', 'ctl': '#143F80', 'cpu': '#4A2F8A', 'ext': '#7A5014', 'n': INK, 'g': SUB}[kind]
    return (rect(x, y, w, h, fill if kind != 'g' else WHITE, stroke if kind != 'g' else '#9AA0A6', 10, 1.1, '6 4',
                 0.35 if kind != 'g' else 0.0) +
            text(x + 12, y + 14, label, size=lsize, anchor='start', weight='bold', fill=col))


def path(pts, color=INK, w=1.3, dash=None, head=True, start=False, curve=False):
    if curve and len(pts) == 2:
        (x1, y1), (x2, y2) = pts
        mx = (x1 + x2) / 2
        d = f'M{x1} {y1} C{mx} {y1} {mx} {y2} {x2} {y2}'
    else:
        d = 'M' + ' L'.join(f'{a:.1f} {b:.1f}' for a, b in pts)
    mk = {INK: 'a', CRIM: 'ac', BLU: 'ab', GRN: 'ag', MUTE: 'am', PUR: 'ap'}.get(color, 'a')
    da = f' stroke-dasharray="{dash}"' if dash else ''
    me = f' marker-end="url(#{mk})"' if head else ''
    ms = f' marker-start="url(#{mk})"' if start else ''
    return f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{w}"{da}{me}{ms}/>'


def label(x, y, s, color=BLU, size=11, anchor='start', weight='500', mono=False):
    return text(x, y, s, size=size, anchor=anchor, weight=weight, fill=color, mono=mono)


def line(x1, y1, x2, y2, color=INK, w=1, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ''
    return f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{color}" stroke-width="{w}"{d}/>'


def circle(x, y, r, fill=WHITE, stroke=INK, sw=1.2, op=None):
    o = f' fill-opacity="{op}"' if op is not None else ''
    return f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{o}/>'


def poly(pts, color=INK, w=1.2, fill='none', op=1.0, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ''
    return (f'<polyline points="{" ".join(f"{a:.1f},{b:.1f}" for a, b in pts)}" fill="{fill}" stroke="{color}" '
            f'stroke-width="{w}" stroke-opacity="{op}" stroke-linejoin="round" stroke-linecap="round"{d}/>')


def legend(x, y, items, dx=140):
    out = ''
    for i, (kind, lab) in enumerate(items):
        if isinstance(kind, str) and kind in PAL:
            fill, stroke = PAL[kind]
        elif isinstance(kind, str):
            fill, stroke = kind, kind
        else:
            fill, stroke = kind
            if isinstance(fill, (tuple, list)):
                fill = '#%02X%02X%02X' % tuple(fill)
        xx = x + i * dx
        out += rect(xx, y - 6, 14, 12, fill, stroke, 3)
        out += text(xx + 20, y, lab, size=11, anchor='start', fill=SUB)
    return out


# ---------------------------------------------------------------- plots
class Axes:
    """a simple x/y plot area: data -> svg coordinates, ticks, grid"""
    def __init__(self, x, y, w, h, xr, yr, xlog=False):
        self.x, self.y, self.w, self.h, self.xr, self.yr = x, y, w, h, xr, yr

    def px(self, v):
        return self.x + (v - self.xr[0]) / (self.xr[1] - self.xr[0]) * self.w

    def py(self, v):
        return self.y + self.h - (v - self.yr[0]) / (self.yr[1] - self.yr[0]) * self.h

    def frame(self, xt, yt, xl='', yl='', fmt=str, yfmt=str, size=11):
        o = rect(self.x, self.y, self.w, self.h, WHITE, '#C9CED3', 0, 1)
        for v in yt:
            o += line(self.x, self.py(v), self.x + self.w, self.py(v), '#E6E9EC', 1)
            o += text(self.x - 6, self.py(v), yfmt(v), size=size, anchor='end', fill=SUB)
        for v in xt:
            o += line(self.px(v), self.y, self.px(v), self.y + self.h, '#EEF0F2', 1)
            o += text(self.px(v), self.y + self.h + 12, fmt(v), size=size, fill=SUB)
        if xl:
            o += text(self.x + self.w / 2, self.y + self.h + 30, xl, size=size + 0.5, fill=INK)
        if yl:
            o += text(self.x - 40, self.y + self.h / 2, yl, size=size + 0.5, fill=INK, rot=-90)
        return o

    def curve(self, xs, ys, color, w=1.6, dash=None):
        return poly([(self.px(a), self.py(b)) for a, b in zip(xs, ys)], color, w, dash=dash)


# ---------------------------------------------------------------- timing diagrams (WaveDrom style)
WAVE_FILL = {'y': '#FFF8C4', 'b': '#CFE3FF', 'g': '#D6F5D6', 'o': '#FFE0C2', 'p': '#F3D9F7', 'c': '#D2F4F4'}


def waves(rows, n, title_cols=120, cw=24, rh=34, x0=10, y0=10, groups=(), marks=()):
    """rows: list of (name, kind, values) with kind 'clk', 'bit' or ('bus', colour) and values per clock
    (None = no data, hatched). groups: (label, first row, last row). marks: (clock, label) vertical lines."""
    out = ''
    X = x0 + title_cols
    for c in range(n + 1):
        xx = X + c * cw
        if c % 2 == 0:
            out += text(xx, y0 + 6, str(c), size=11, fill=MUTE)
        out += line(xx, y0 + 18, xx, y0 + 24 + len(rows) * rh, '#B8BEC4', 0.8, '1 3')
    for c, lab in marks:
        xx = X + c * cw
        out += line(xx, y0 + 18, xx, y0 + 24 + len(rows) * rh, CRIM, 1, '4 3')
        out += label(xx + 3, y0 + 26, lab, CRIM, 10)
    for r, (name, kind, vals) in enumerate(rows):
        yt, yb = y0 + 28 + r * rh, y0 + 28 + r * rh + rh * 0.55
        ym = (yt + yb) / 2
        out += text(X - 10, ym, name, size=13, anchor='end', fill=BLU, mono=False)
        if kind == 'clk':
            pts = []
            for c in range(n):
                xa = X + c * cw
                pts += [(xa, yb), (xa, yt), (xa + cw / 2, yt), (xa + cw / 2, yb)]
            pts.append((X + n * cw, yb))
            out += poly(pts, INK, 1.2)
            continue
        if kind == 'bit':
            pts = []
            for c in range(n):
                v = vals[c]
                yy = yt if v else yb
                xa = X + c * cw
                if pts and abs(pts[-1][1] - yy) > 0.1:
                    pts.append((xa + 3, yy))
                else:
                    pts.append((xa, yy))
                pts.append((xa + cw, yy))
            out += poly(pts, INK, 1.2)
            continue
        col = WAVE_FILL[kind[1]]
        c = 0
        while c < n:
            v = vals[c]
            e = c
            while e + 1 < n and vals[e + 1] == v:
                e += 1
            xa, xb = X + c * cw, X + (e + 1) * cw
            if v is None:
                out += f'<polygon points="{xa},{yt} {xb},{yt} {xb},{yb} {xa},{yb}" fill="url(#hatch)" stroke="none"/>'
                out += line(xa, yt, xb, yt, INK, 1) + line(xa, yb, xb, yb, INK, 1)
            else:
                s = 3
                out += (f'<polygon points="{xa + s},{yt} {xb - s},{yt} {xb},{ym} {xb - s},{yb} {xa + s},{yb} {xa},{ym}" '
                        f'fill="{col}" stroke="{INK}" stroke-width="1"/>')
                if (xb - xa) >= 14:
                    out += text((xa + xb) / 2, ym, str(v), size=11.5 if (xb - xa) >= 22 else 9.5, fill=INK)
            c = e + 1
    for lab, a, b in groups:
        ya, yb = y0 + 28 + a * rh, y0 + 28 + b * rh + rh * 0.55
        xg = x0 + 14
        out += f'<path d="M{xg + 8} {ya} Q{xg} {ya} {xg} {ya + 8} L{xg} {yb - 8} Q{xg} {yb} {xg + 8} {yb}" fill="none" stroke="{BLU}" stroke-width="1.2"/>'
        out += text(xg - 6, (ya + yb) / 2, lab, size=13, fill=BLU, rot=-90)
    return out
