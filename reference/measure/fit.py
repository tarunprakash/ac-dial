"""Circle-fit the skirt outline of each knob in the top-down photo (rows away from the ridge top),
measure the ridge top face, and convert to mm with the minifig-derived scale."""
import sys
from PIL import Image
import numpy as np

S = sys.argv[1]
im = np.asarray(Image.open(f"{S}/top.png").convert("RGB")).astype(np.int32)
r, g, b = im[..., 0], im[..., 1], im[..., 2]
mask = (b > 70) & (b - r > 60) & (b - g > 50) & (r < 90) & (g < 110)

def circle_fit(x, y):
    A = np.c_[2 * x, 2 * y, np.ones(len(x))]
    cx, cy, c = np.linalg.lstsq(A, x * x + y * y, rcond=None)[0]
    R = np.sqrt(c + cx * cx + cy * cy)
    res = np.hypot(x - cx, y - cy) - R
    return cx, cy, R, np.sqrt(np.mean(res ** 2))

def edges(x0, x1, rows):
    xs, ys = [], []
    for y in rows:
        row = np.flatnonzero(mask[y, x0:x1])
        if len(row) < 50:
            continue
        # longest run only (ignore specks)
        splits = np.split(row, np.flatnonzero(np.diff(row) > 3) + 1)
        run = max(splits, key=len)
        xs += [x0 + run[0], x0 + run[-1]]; ys += [y, y]
    return np.array(xs, float), np.array(ys, float)

F = 2796.0
S_FIG, H_FIG = 970 / 40.1, 8.5          # px/mm on the minifig, at ~8.5 mm above the panel
D = H_FIG + F / S_FIG                   # camera height above panel
scale = lambda h: F / (D - h)
print(f"minifig scale {S_FIG:.2f} px/mm -> camera {D:.0f} mm above panel; panel-plane scale {scale(0):.2f} px/mm")

out = {}
for name, (x0, x1), rows, ridge in (
    ("TEMP", (1050, 1950), list(range(740, 870, 4)) + list(range(1100, 1400, 4)), (880, 1010)),
    ("MODE", (1000, 1900), list(range(2400, 2740, 4)) + list(range(2930, 3050, 4)), (2768, 2906)),
):
    x, y = edges(x0, x1, rows)
    cx, cy, R, rms = circle_fit(x, y)
    out[name] = (cx, cy, R, ridge)
    print(f"{name}: skirt circle centre ({cx:.0f},{cy:.0f}) diameter {2*R:.0f} px (fit rms {rms:.1f} px, {len(x)} pts)")

(cx1, cy1, R1, rg1), (cx2, cy2, R2, rg2) = out["TEMP"], out["MODE"]
d_skirt = np.hypot(cx2 - cx1, cy2 - cy1)
d_top = (rg2[0] + rg2[1]) / 2 - (rg1[0] + rg1[1]) / 2
k = d_top / d_skirt
print(f"knob spacing: {d_skirt:.0f} px at skirt-rim height, {d_top:.0f} px at ridge-top height -> k = {k:.4f}")
for h_rim in (5.0, 6.0, 7.0):
    s = scale(h_rim)
    dh = (D - h_rim) * (1 - 1 / k)
    print(f"  rim at {h_rim:.0f} mm: skirt dia {2*R1/s:.1f} / {2*R2/s:.1f} mm, spacing {d_skirt/s:.1f} mm, "
          f"ridge top {dh:.1f} mm above rim -> total {h_rim+dh:.1f} mm, "
          f"ridge top length {674/(s*k):.1f} mm, width {130/(s*k):.1f}-{138/(s*k):.1f} mm")
