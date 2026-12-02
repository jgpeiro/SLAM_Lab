"""shot.py - converts the last frame (or every frame) of an RGB565 dump of slam_host to PNG
usage: python3 tools/shot.py frames.raw out.png [scale]"""
import sys
import numpy as np
from PIL import Image
d = np.fromfile(sys.argv[1], dtype=np.uint16).reshape(-1, 272, 480)
f = d[-1]
r = ((f >> 11) & 31) * 255 // 31; g = ((f >> 5) & 63) * 255 // 63; b = (f & 31) * 255 // 31
im = Image.fromarray(np.dstack([r, g, b]).astype(np.uint8))
s = int(sys.argv[3]) if len(sys.argv) > 3 else 1
if s > 1: im = im.resize((480 * s, 272 * s), Image.NEAREST)
im.save(sys.argv[2])
