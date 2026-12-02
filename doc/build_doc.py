"""Builds docs/slamlab_design.pdf: HTML + inline SVG figures, WaveDrom timing diagrams and LaTeX formulas
(ziamath) -> PDF with WeasyPrint.
usage: python3 doc/build_doc.py   (needs weasyprint, wavedrom, ziamath, numpy, pillow and the fonts Roboto,
Roboto Slab, Roboto Mono)"""
import os, sys, html, re, logging
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import ziamath as zm               # noqa: E402
import figs_blocks as FB           # noqa: E402
import figs_data as FD             # noqa: E402
import waves as WV                 # noqa: E402
import slamref as R                # noqa: E402

logging.getLogger('weasyprint').setLevel(logging.ERROR)
logging.getLogger('fontTools').setLevel(logging.ERROR)

FIGNUM, TABNUM, EQNUM = {}, {}, {}
STATE = {'fig': 0, 'tab': 0, 'ch': 0, 'sec': 0, 'eq': 0}
TOC = []
DATE = 'December 2, 2026'
TITLE = 'SLAM Lab: Detailed Design Document'


def fref(k):
    return f'<a href="#fig-{k}">Figure {FIGNUM.get(k, "?")}</a>'


def tref(k):
    return f'<a href="#tab-{k}">Table {TABNUM.get(k, "?")}</a>'


def eref(k):
    return f'<a href="#eq-{k}">({EQNUM.get(k, "?")})</a>'


def chapter(title, front=False, app=None):
    if front:
        TOC.append(('c1', title, title.replace(' ', '-').lower()))
        return f'<h1 class="front" id="{title.replace(" ", "-").lower()}">{title}</h1>'
    if app:
        hid = 'app-' + app
        full = f'Appendix {app}. {title}'
        STATE['ch'] = app
        STATE['sec'] = 0
    else:
        STATE['ch'] += 1
        STATE['sec'] = 0
        hid = f'ch{STATE["ch"]}'
        full = f'Chapter {STATE["ch"]}. {title}'
    TOC.append(('c1', full, hid))
    return f'<h1 id="{hid}">{full}</h1>'


def sec(title):
    STATE['sec'] += 1
    n = f'{STATE["ch"]}.{STATE["sec"]}.'
    hid = f's{STATE["ch"]}-{STATE["sec"]}'
    TOC.append(('c2', f'{n} {title}', hid))
    return f'<h2 id="{hid}">{n} {title}</h2>'


def sub(title):
    return f'<h3>{title}</h3>'


def fig(key, svgcode, caption):
    STATE['fig'] += 1
    FIGNUM[key] = STATE['fig']
    return f'<figure id="fig-{key}"><div class="cap"><b>Figure {STATE["fig"]}.</b> {caption}</div>{svgcode}</figure>'


def table(key, caption, head, rows, cls=(), keep=True):
    STATE['tab'] += 1
    TABNUM[key] = STATE['tab']

    def cell(tag, v, i):
        c = cls[i] if i < len(cls) else ''
        if '<svg' not in str(v):
            v = re.sub(r'(?<=\d) (?=\d{3}\b)', '&#8239;', str(v))
        return f'<{tag} class="{c}">{v}</{tag}>' if c else f'<{tag}>{v}</{tag}>'
    h = '<tr>' + ''.join(cell('th', v, i) for i, v in enumerate(head)) + '</tr>'
    b = ''.join('<tr>' + ''.join(cell('td', v, i) for i, v in enumerate(r)) + '</tr>' for r in rows)
    k = ' keep' if keep else ''
    return (f'<div class="tbl{k}" id="tab-{key}"><div class="cap"><b>Table {STATE["tab"]}.</b> {caption}</div>'
            f'<table>{h}{b}</table></div>')


def note(s, title='NOTE'):
    return f'<div class="note"><div class="hd">{title}</div>{s}</div>'


def p(s):
    return f'<p>{s}</p>'


def pre(s):
    return f'<pre>{html.escape(s)}</pre>'


def ul(items):
    return '<ul>' + ''.join(f'<li>{i}</li>' for i in items) + '</ul>'


_MCACHE = {}


def _msvg(tex, size):
    k = (tex, size)
    if k not in _MCACHE:
        m = zm.Latex(tex, size=size)
        s = m.svg()
        mm = re.search(r'viewBox="([-\d.]+) ([-\d.]+) ([-\d.]+) ([-\d.]+)"', s)
        y0, hh = float(mm.group(2)), float(mm.group(4))
        _MCACHE[k] = (s, y0 + hh)
    return _MCACHE[k]


def EQ(tex, key=None, size=14.5):
    """numbered display equation"""
    STATE['eq'] += 1
    if key:
        EQNUM[key] = STATE['eq']
    s, _ = _msvg(tex, size)
    hid = f' id="eq-{key}"' if key else ''
    return f'<div class="eqn"{hid}><div class="f">{s}</div><div class="n">({STATE["eq"]})</div></div>'


def M(tex, size=12.6):
    """inline formula, aligned on the text baseline"""
    s, desc = _msvg(tex, size)
    return s.replace('<svg ', f'<svg style="vertical-align:-{desc:.2f}px" ', 1)


def where(s):
    return f'<div class="where">{s}</div>'


def wave(key, name, caption):
    return fig(key, WV.render(name), caption + f' (WaveDrom source: <code>doc/waves/{name}.json</code>)')


C = lambda s: f'<code>{s}</code>'
MS = lambda clk: f'{clk / R.FCLK * 1e3:.2f} ms'
K = lambda v: f'{v:,}'.replace(',', '&#8239;')


def content():
    for k in STATE:
        STATE[k] = 0
    TOC.clear()
    o = []
    import content_a, content_b
    o += content_a.front(sys.modules[__name__])
    o += content_a.chapters(sys.modules[__name__])
    o += content_b.chapters(sys.modules[__name__])
    return ''.join(o)


def build():
    content()                                    # first pass: numbers of figures, tables and equations
    body = content()
    toc = ''.join(f'<div class="{c}"><a href="#{h}">{t}</a></div>' for c, t, h in TOC if h not in ('contents',))
    body = body.replace('%%TOC%%', toc)
    css = open(os.path.join(HERE, 'style.css')).read()
    doc = (f'<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><title>{TITLE}</title>'
           f'<style>{css}</style></head><body>{body}</body></html>')
    os.makedirs(os.path.join(ROOT, 'build'), exist_ok=True)
    os.makedirs(os.path.join(ROOT, 'docs'), exist_ok=True)
    open(os.path.join(ROOT, 'build', 'slamlab_doc.html'), 'w').write(doc)
    import weasyprint
    out = os.path.join(ROOT, 'docs', 'slamlab_design.pdf')
    weasyprint.HTML(string=doc, base_url=ROOT).write_pdf(out)
    print(out)


if __name__ == '__main__':
    build()
