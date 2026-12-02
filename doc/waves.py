"""WaveDrom timing diagrams of the design document. The WaveJSON sources are written to doc/waves/*.json
(open them in https://wavedrom.com/editor.html); the SVG is rendered with wavedrompy and adapted to the
document fonts. They are design-intent diagrams: they fix the cycle behaviour the RTL must have."""
import json, os, re
import wavedrom

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'waves')

D = {}

D['bus'] = {
    'signal': [
        {'name': 'clk', 'wave': 'p.............'},
        ['CPU',
         {'name': 'valid', 'wave': '01.0..1.0.1.0.'},
         {'name': 'addr', 'wave': 'x3.x..4.x.5.x.', 'data': ['CSM_N', 'CMD', 'STATUS']},
         {'name': 'wstrb', 'wave': 'x3.x..4.x.0.x.', 'data': ['1111', '1111']},
         {'name': 'wdata', 'wave': 'x3.x..4.x.....', 'data': ['0D0D09', 'MATCH']},
         {'name': 'ready', 'wave': '0.10...10..10.'},
         {'name': 'rdata', 'wave': 'x..........5x.', 'data': ['busy']}],
        {},
        ['engine',
         {'name': 'sel', 'wave': '01.0..1.0.1.0.'},
         {'name': 'start', 'wave': '0......10.....'},
         {'name': 'busy', 'wave': '0.......1.....'},
         {'name': 'state', 'wave': '2.......3.....', 'data': ['IDLE', 'MATCH: ROTATE']}],
    ],
    'config': {'hscale': 1.25},
    'head': {'tick': 0},
}

D['job'] = {
    'signal': [
        {'name': 'clk', 'wave': 'p.....|.....|.....'},
        {'name': 'start', 'wave': '010...|.....|.....'},
        {'name': 'busy', 'wave': '0.1...|.....|..0..'},
        {'name': 'phase', 'wave': 'x.345.|5....|56x..', 'data': ['LOAD', 'SETUP', 'RUN', 'RUN', 'RUN', 'DRAIN']},
        {'name': 'ce', 'wave': '1.....|0..1.|.....'},
        {'name': 'map fetch', 'wave': '0.....|1..0.|.....'},
        {'name': 'cycles', 'wave': '2.3333|4..44|4442.', 'data': ['0', '1', '2', '3', '4', 'n', 'n', 'n+1', 'n+2', 'N-2', 'N-1', 'N', 'N']},
        {'name': 'STATUS.done', 'wave': '0.....|.....|..1..'},
    ],
    'config': {'hscale': 1.2},
    'head': {'tick': 0},
}

D['dda'] = {
    'signal': [
        {'name': 'clk', 'wave': 'p..............'},
        ['setup',
         {'name': 'div_busy', 'wave': '1..0......1....'},
         {'name': 'beam', 'wave': '3.........4....', 'data': ['b + 1 (being set up)', 'b + 2']}],
        {},
        ['walk',
         {'name': 'beam', 'wave': '5.........6....', 'data': ['b', 'b + 1']},
         {'name': 'step', 'wave': 'x55555555x666666', 'data': ['x', 'x', 'y', 'x', 'x', 'y', 'x', 'x', 'y', 'x', 'y', 'x', 'x', 'y']},
         {'name': 'cell (ix, iy)', 'wave': 'x777777777x8888', 'data': ['40,30', '41,30', '42,30', '42,31', '43,31', '44,31', '44,32', '45,32', '46,32', '20,30', '20,31', '21,31', '22,31']},
         {'name': 'grid addr', 'wave': 'x777777777x8888', 'data': ['', '', '', '', '', '', '', '', '', '', '', '', '']},
         {'name': 'grid q', 'wave': 'xx777777777x888', 'data': ['', '', '', '', '', '', '', '', 'T=1', '', '', '']},
         {'name': 'hit', 'wave': '0.........10...'},
         {'name': 'range_we', 'wave': '0.........10...'}],
    ],
    'config': {'hscale': 1.35},
    'head': {'tick': 0},
}

D['rmw'] = {
    'signal': [
        {'name': 'clk', 'wave': 'p.........'},
        {'name': 'rd_addr (port A)', 'wave': 'x3456789x.', 'data': ['c0', 'c1', 'c2', 'c3', 'c4', 'hit c5', '']},
        {'name': 'q {T, D, L}', 'wave': 'xx3456789x', 'data': ['L=0', 'L=-2', 'L=-4', 'L=0', 'L=+2', 'L=+5', '']},
        {'name': "L' = sat(L + dL)", 'wave': 'xx3456789x', 'data': ['-2', '-4', '-6', '-2', '0', '+8', '']},
        {'name': 'wr_addr (port B)', 'wave': 'x.x345678x', 'data': ['c0', 'c1', 'c2', 'c3', 'c4', 'c5']},
        {'name': 'we', 'wave': '0..1.....0'},
        {'name': 'dL', 'wave': 'x2.....3x.', 'data': ['L_free = -2', 'L_occ']},
    ],
    'config': {'hscale': 1.4},
    'head': {'tick': 0},
}

D['lf'] = {
    'signal': [
        {'name': 'clk', 'wave': 'p.........'},
        {'name': 'x (row y)', 'wave': '3456789x..', 'data': ['5', '6', '7', '8', '9', '10']},
        {'name': 'occupied', 'wave': 'x0..1.0...'},
        {'name': 'row y-1: x-1..x+1', 'wave': 'x444444x..', 'data': ['7 7 6', '7 6 4', '6 4 2', '4 2 0', '2 0 2', '0 2 4']},
        {'name': 'D left (register)', 'wave': 'x5555555x.', 'data': ['7', '7', '7', '0', '0', '2', '']},
        {'name': 'D = min(..)', 'wave': 'x.555555x.', 'data': ['7', '6', '4', '0', '0', '2']},
        {'name': 'we', 'wave': '0.1.....0.'},
    ],
    'config': {'hscale': 1.4},
    'head': {'tick': 0},
}

D['csm'] = {
    'signal': [
        {'name': 'clk', 'wave': 'p...|............'},
        {'name': 'phase', 'wave': '3...|4...........', 'data': ['ROTATE k', 'TRANSLATE (i, j)']},
        {'name': 'pair', 'wave': 'x...|5555555556666', 'data': ['0', '1', '2', '...', '29', '30', '31', '0', '1', '2', '3', '4', '5']},
        {'name': 'addr A, B', 'wave': 'x...|5555555556666', 'data': ['', '', '', '', '', '', '', '', '', '', '', '', '']},
        {'name': 'D A, B', 'wave': 'x...|x555555555666', 'data': ['', '', '', '', '', '', '', '', '', '', '', '']},
        {'name': 'wA + wB', 'wave': 'x...|xx55555555566', 'data': ['', '', '', '', '', '', '', '', '', '', '']},
        {'name': 'acc', 'wave': 'x...|xx77777777788', 'data': ['', '', '', '', '', '', '', 's(i,j)', '', '']},
        {'name': 'last', 'wave': '0...|.........10..'},
        {'name': 'best update', 'wave': '0...|..........10.'},
    ],
    'config': {'hscale': 1.25},
    'head': {'tick': 0},
}

D['vfu'] = {
    'signal': [
        {'name': 'clk', 'wave': 'p...........'},
        {'name': 'rd C(i,j)', 'wave': 'x3456789x...', 'data': ['j0', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6']},
        {'name': 'u_i, v_j', 'wave': 'x3456789x...', 'data': ['', '', '', '', '', '', '']},
        {'name': 'M1-M3', 'wave': 'xx3456789x..', 'data': ['j0', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6']},
        {'name': 'A1 align', 'wave': 'xxxx3456789x', 'data': ['j0', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6']},
        {'name': 'A2-A4', 'wave': 'xxxxx3456789', 'data': ['j0', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6']},
        {'name': 'wr C(i,j)', 'wave': 'x.......3456', 'data': ['j0', 'j1', 'j2', 'j3']},
    ],
    'config': {'hscale': 1.45},
    'head': {'tick': 0},
}

D['fetch'] = {
    'signal': [
        {'name': 'LCD line', 'wave': '3.....4.....', 'data': ['2r + 21: row r-1', '2r + 22: row r']},
        {'name': 'fetch_req', 'wave': '010.........'},
        {'name': 'port A', 'wave': '5.6..5......', 'data': ['engine', 'fetch row r', 'engine']},
        {'name': 'engine ce', 'wave': '1.0..1......'},
        {'name': 'row buf we', 'wave': '0.1..0......'},
        {'name': 'MAP layer', 'wave': '0.....1.0...'},
    ],
    'config': {'hscale': 1.0},
    'head': {'text': '1 tick = 432 clocks; fetch: 132 clocks every 2 lines'},
}

D['lcd'] = {
    'signal': [
        {'name': 'clk_sys', 'wave': 'p..........|.....'},
        {'name': 'pe', 'wave': '34567345673|45673', 'data': ['0', '1', '2', '3', '4', '0', '1', '2', '3', '4', '0', '1', '2', '3', '4']},
        {'name': 'lcd_clk', 'wave': '1..0.1..0.1|..0.1'},
        {'name': 'lcd_de', 'wave': '1..........|..0..'},
        {'name': 'lcd_rgb', 'wave': '8....9....8|..x..', 'data': ['px 0', 'px 1', 'px 2']},
    ],
    'config': {'hscale': 1.2},
    'head': {'tick': 0},
}

D['enc'] = {
    'signal': [
        {'name': 'enc A', 'wave': '1..0....1....'},
        {'name': 'enc B', 'wave': '1....0....1..'},
        {'name': '{A, B}', 'wave': '3..4.5..6.3..', 'data': ['11', '01', '00', '10', '11']},
        {'name': 'count', 'wave': '7.........8..', 'data': ['n', 'n + 1 (detent)']},
        {},
        {'name': 'uart_tx', 'wave': '1.0333333331.', 'data': ['d0', 'd1', 'd2', 'd3', 'd4', 'd5', 'd6', 'd7']},
    ],
    'config': {'hscale': 1.2},
    'head': {'text': 'not to scale: encoder steps are milliseconds apart, a UART bit is 390 clocks'},
}


def _fix(svg):
    # wavedrompy styles text with Helvetica / font-size in CSS; use the document fonts and flatten style attributes
    svg = svg.replace('font-family:Helvetica', 'font-family:Roboto').replace("Helvetica", "Roboto")
    svg = re.sub(r'<\?xml[^>]*>', '', svg)

    def repl(m):
        items = [kv.split(':', 1) for kv in m.group(1).split(';') if ':' in kv]
        return ' '.join(f'{k.strip()}="{v.strip()}"' for k, v in items)
    svg = re.sub(r'style="([^"]*)"', repl, svg)
    # scale to the column width
    head = svg[:svg.index('>') + 1]
    vb = re.search(r'viewBox="[\d.]+[ ,][\d.]+[ ,]([\d.]+)[ ,]([\d.]+)"', head)
    pct = min(100.0, float(vb.group(1)) / 8.6) if vb else 100.0
    h2 = re.sub(r' (width|height)="\d+"', '', head).replace('<svg ', f'<svg style="width:{pct:.1f}%;display:block;margin:0 auto" ', 1)
    svg = h2 + svg[len(head):]
    return svg


def render(name):
    os.makedirs(OUT, exist_ok=True)
    src = D[name]
    with open(os.path.join(OUT, name + '.json'), 'w') as f:
        json.dump(src, f, indent=1)
    s = wavedrom.render(json.dumps(src)).tostring()
    return _fix(s)


if __name__ == '__main__':
    for n in D:
        print(n, len(render(n)))
