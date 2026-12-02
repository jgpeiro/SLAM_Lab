"""Generates the fonts and icons of SLAM Lab (anti-aliased, 4 bits per pixel).

outputs:
  rtl/rom/font_s.hex   small font  (96 glyphs, ASCII 32..127; the ROM keeps 0..90), (g * HS + row) * 12 + col, 2 bits per pixel
  rtl/rom/font_l.hex   large font  (24 glyphs, see LARGE),       (g * HL + row) * 16 + col
  rtl/rom/icons.hex    24 x 24 icons (12),                       (i * 24 + row) * 24 + col
  rtl/rom/widths.hex   advance widths: small 0..95, large 96..127 (5 bits)
  fw/assets.h          widths, heights, large-font map and icon numbers for the firmware
  host/assets_data.h   all bitmaps for the C reference renderer
"""
import os, math
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
INTER = '/usr/share/fonts/opentype/inter/'
HS, HL = 15, 18          # rows of the small and the large font
STRIDE_S, STRIDE_L = 12, 16   # columns stored per glyph row

LARGE = ' 0123456789.-'
assert len(LARGE) <= 13


def render_font(path, size, chars, H, baseline, maxw, STRIDE):
    f0 = ImageFont.truetype(path, size)
    bm, widths = [], []
    tab = max(int(round(f0.getlength(d))) for d in '0123456789')     # tabular digits
    for ch in chars:
        f, sz = f0, size
        while f.getlength(ch) > maxw:          # shrink glyphs that would not fit the 16 columns
            sz -= 1
            f = ImageFont.truetype(path, sz)
        adv = f.getlength(ch)
        w = max(1, min(maxw, int(round(adv))))
        ox = 0
        if ch in '0123456789':
            ox = (tab - adv) / 2
            w = tab
        img = Image.new('L', (STRIDE + 8, H), 0)
        d = ImageDraw.Draw(img)
        # draw so that the baseline lands on row `baseline`
        d.text((ox, baseline), ch, font=f, fill=255, anchor='ls')
        a = np.array(img)[:, :STRIDE]
        if a[:, STRIDE - 1:].any() and STRIDE == 12:
            pass
        bm.append((a.astype(np.int32) * 15 + 127) // 255)
        widths.append(w)
    return np.array(bm), widths


def icon_canvas():
    S = 96
    img = Image.new('L', (S, S), 0)
    return img, ImageDraw.Draw(img), S


def finish(img):
    a = np.array(img.resize((24, 24), Image.BOX)).astype(np.int32)
    return (a * 15 + 127) // 255


def ic_explore():
    img, d, S = icon_canvas()
    d.line([(6, 6), (6, 90), (90, 90)], fill=255, width=7)
    for k in range(9):
        a = -0.2 - k * 0.17
        d.line([(40, 56), (40 + 46 * math.cos(a) * (0.6 + 0.4 * (k % 2)), 56 + 46 * math.sin(a) * (0.6 + 0.4 * (k % 2)))], fill=120, width=3)
    d.ellipse([28, 44, 52, 68], fill=255)
    return finish(img)


def ic_match():
    img, d, S = icon_canvas()
    d.ellipse([16, 16, 80, 80], outline=255, width=7)
    for (x0, y0, x1, y1) in ((48, 2, 48, 30), (48, 66, 48, 94), (2, 48, 30, 48), (66, 48, 94, 48)):
        d.line([(x0, y0), (x1, y1)], fill=255, width=7)
    d.ellipse([42, 42, 54, 54], fill=255)
    return finish(img)


def ic_state():
    img, d, S = icon_canvas()
    for i in range(4):
        for j in range(4):
            v = 255 if i == j else (150 if abs(i - j) == 1 else 70)
            d.rounded_rectangle([6 + 22 * j, 6 + 22 * i, 24 + 22 * j, 24 + 22 * i], radius=3, fill=v)
    return finish(img)


def ic_bench():
    img, d, S = icon_canvas()
    for i, h in enumerate([40, 70, 55, 82]):
        d.rounded_rectangle([8 + 22 * i, 90 - h, 24 + 22 * i, 90], radius=3, fill=255 if i == 3 else 190)
    d.rectangle([4, 90, 92, 94], fill=255)
    return finish(img)


def ic_chip():
    img, d, S = icon_canvas()
    d.rounded_rectangle([20, 20, 76, 76], radius=6, fill=255)
    d.rounded_rectangle([32, 32, 64, 64], radius=3, fill=0)
    for t in (30, 44, 58):
        for (x0, y0, x1, y1) in ((t, 4, t + 8, 20), (t, 76, t + 8, 92), (4, t, 20, t + 8), (76, t, 92, t + 8)):
            d.rectangle([x0, y0, x1, y1], fill=255)
    return finish(img)


def ic_help():
    img, d, S = icon_canvas()
    d.ellipse([4, 4, 92, 92], fill=255)
    d.ellipse([14, 14, 82, 82], fill=0)
    f = ImageFont.truetype(INTER + 'Inter-Bold.otf', 62)
    d.text((48, 50), '?', font=f, fill=255, anchor='mm')
    return finish(img)


def ic_play():
    img, d, S = icon_canvas()
    d.polygon([(22, 10), (84, 48), (22, 86)], fill=255)
    return finish(img)


ICONS = [('EXPLORE', ic_explore), ('MATCH', ic_match), ('STATE', ic_state), ('BENCH', ic_bench),
         ('CHIP', ic_chip), ('HELP', ic_help), ('PLAY', ic_play)]
assert len(ICONS) <= 7


def main():
    os.makedirs(f'{ROOT}/rtl/rom', exist_ok=True)
    os.makedirs(f'{ROOT}/fw', exist_ok=True)
    os.makedirs(f'{ROOT}/host', exist_ok=True)
    small_chars = [chr(c) for c in range(32, 128)]
    small_chars[127 - 32] = '°'            # code 127 = degree sign
    fs, ws = render_font(INTER + 'Inter-Medium.otf', 12, small_chars, HS, 11, 12, STRIDE_S)
    fl, wl = render_font(INTER + 'Inter-SemiBold.otf', 20, list(LARGE) + [' '] * (32 - len(LARGE)), HL, 16, 16,
                         STRIDE_L)
    fl = fl[:len(LARGE)]
    ic = np.array([f() for _, f in ICONS])

    def hexfile(name, arr):
        with open(f'{ROOT}/rtl/rom/{name}', 'w') as fo:
            fo.write('\n'.join('%x' % v for v in arr.flatten()) + '\n')
    # the ROMs store glyph rows mirrored (column 15 - c): the RTL addresses them with ~col, so the
    # address does not go straight from a register into the block RAM (hold timing)
    fs = (fs + 2) // 5                     # the small font is stored with 2 bits per pixel (alpha 0, 5, 10, 15)
    hexfile('font_s.hex', fs[:, :, ::-1])
    hexfile('font_l.hex', fl[:, :, ::-1])
    hexfile('icons.hex', ic)
    print('large font glyphs', len(fl), 'icons', len(ic))
    hexfile('widths.hex', np.array(ws + wl))

    lmap = [0] * 256
    for i, ch in enumerate(LARGE):
        lmap[ord(ch)] = i
    with open(f'{ROOT}/fw/assets.h', 'w') as fo:
        fo.write('/* generated by tools/gen_assets.py */\n#pragma once\n')
        fo.write(f'#define FONT_S_H {HS}\n#define FONT_L_H {HL}\n#define FONT_S_STRIDE {STRIDE_S}\n#define DEG_SMALL 127\n')
        fo.write('static const unsigned char font_w[128] = {' + ','.join(map(str, ws + wl)) + '};\n')
        fo.write('static const unsigned char large_map[128] = {' + ','.join(map(str, lmap[:128])) + '};\n')
        for i, (n, _) in enumerate(ICONS):
            fo.write(f'#define IC_{n} {i}\n')
    with open(f'{ROOT}/host/assets_data.h', 'w') as fo:
        fo.write('/* generated by tools/gen_assets.py */\n#pragma once\n')
        fo.write('static const unsigned char font_s_bm[] = {' + ','.join(map(str, fs.flatten())) + '};\n')
        fo.write('static const unsigned char font_l_bm[] = {' + ','.join(map(str, fl.flatten())) + '};\n')
        fo.write('static const unsigned char icon_bm[] = {' + ','.join(map(str, ic.flatten())) + '};\n')
    # preview
    prev = Image.new('L', (16 * 24 + 20, 200), 0)
    for i in range(96):
        prev.paste(Image.fromarray((fs[i] * 85).astype(np.uint8)), ((i % 24) * 16, (i // 24) * HS))
    for i in range(32):
        prev.paste(Image.fromarray((fl[i] * 17).astype(np.uint8)), ((i % 24) * 16, 70 + (i // 24) * HL)) if i < len(fl) else None
    for i in range(len(ICONS)):
        prev.paste(Image.fromarray((ic[i] * 17).astype(np.uint8)), (i * 25, 120))
    prev.resize((prev.width * 3, prev.height * 3), Image.NEAREST).save(f'{ROOT}/tools/assets_preview.png')
    os.system(f'python3 {ROOT}/tools/gen_init.py roms')
    print('small widths', ws[:20], 'large', wl[:16], 'icons', len(ICONS))


if __name__ == '__main__':
    main()
