"""Segment the blue knobs in the top-down photo and report extents (full-res px)."""
import sys
from PIL import Image
import numpy as np

S = sys.argv[1]
im = np.asarray(Image.open(f"{S}/top.png").convert("RGB")).astype(np.int32)
r, g, b = im[..., 0], im[..., 1], im[..., 2]
# knob blue: strongly blue-dominant and dark-ish red/green (panel stripe is light cyan-blue)
mask = (b > 70) & (b - r > 60) & (b - g > 50) & (r < 90) & (g < 110)
H, W = mask.shape
print("image", W, H, "mask px", int(mask.sum()))

# connected components via simple labelling on a downsampled mask
from collections import deque
ds = 4
m = mask[::ds, ::ds].copy()
lab = np.zeros(m.shape, np.int32)
comps = []
for y in range(m.shape[0]):
    for x in range(m.shape[1]):
        if m[y, x] and not lab[y, x]:
            q = deque([(y, x)]); lab[y, x] = len(comps) + 1; pts = []
            while q:
                cy, cx = q.popleft(); pts.append((cy, cx))
                for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    ny, nx = cy + dy, cx + dx
                    if 0 <= ny < m.shape[0] and 0 <= nx < m.shape[1] and m[ny, nx] and not lab[ny, nx]:
                        lab[ny, nx] = len(comps) + 1; q.append((ny, nx))
            comps.append(np.array(pts))
comps = sorted(comps, key=len, reverse=True)[:2]
out = Image.fromarray((mask * 255).astype(np.uint8))
out.resize((W // 4, H // 4)).save(f"{S}/blue_mask.png")
for c in sorted(comps, key=lambda p: p[:, 0].mean()):
    ys, xs = c[:, 0] * ds, c[:, 1] * ds
    print(f"component n={len(c)*ds*ds}: x {xs.min()}..{xs.max()} (w={xs.max()-xs.min()}), "
          f"y {ys.min()}..{ys.max()} (h={ys.max()-ys.min()}), centroid ({xs.mean():.0f},{ys.mean():.0f}), "
          f"bbox centre ({(xs.min()+xs.max())/2:.0f},{(ys.min()+ys.max())/2:.0f})")
