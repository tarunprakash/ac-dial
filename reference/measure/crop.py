"""crop.py <src.png> <out.jpg> x0 y0 x1 y1 [grid] [maxdim]
Crops full-res region, overlays a labelled grid in full-res coordinates."""
import sys
from PIL import Image, ImageDraw, ImageFont

src, out = sys.argv[1], sys.argv[2]
x0, y0, x1, y1 = map(int, sys.argv[3:7])
grid = int(sys.argv[7]) if len(sys.argv) > 7 else 100
maxdim = int(sys.argv[8]) if len(sys.argv) > 8 else 1600
im = Image.open(src).convert("RGB").crop((x0, y0, x1, y1))
sc = maxdim / max(im.size)
im = im.resize((round(im.size[0] * sc), round(im.size[1] * sc)), Image.LANCZOS)
d = ImageDraw.Draw(im)
try:
    font = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 18)
except Exception:
    font = ImageFont.load_default()
gx = (x0 // grid + 1) * grid
while gx < x1:
    px = (gx - x0) * sc
    d.line([(px, 0), (px, im.size[1])], fill=(255, 255, 0), width=1)
    d.text((px + 2, 2), str(gx), fill=(255, 255, 0), font=font, stroke_width=2, stroke_fill=(0, 0, 0))
    gx += grid
gy = (y0 // grid + 1) * grid
while gy < y1:
    py = (gy - y0) * sc
    d.line([(0, py), (im.size[0], py)], fill=(0, 255, 255), width=1)
    d.text((2, py + 2), str(gy), fill=(0, 255, 255), font=font, stroke_width=2, stroke_fill=(0, 0, 0))
    gy += grid
im.save(out, quality=90)
print(out, im.size, "scale", round(sc, 4))
