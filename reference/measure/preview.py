import sys, struct
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

stl, out = sys.argv[1], sys.argv[2]
with open(stl, "rb") as f:
    f.read(80); n = struct.unpack("<I", f.read(4))[0]
    rec = np.frombuffer(f.read(), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")], count=n)
tri, nrm = rec["v"], rec["n"]
light = np.array([0.4, -0.5, 0.75]); light /= np.linalg.norm(light)
shade = 0.35 + 0.65 * np.clip(nrm @ light, 0, 1)
fig = plt.figure(figsize=(13, 5.5), dpi=130)
for k, (elev, azim) in enumerate(((38, -62), (89.9, -90))):
    ax = fig.add_subplot(1, 2, k + 1, projection="3d")
    col = np.c_[0.25 * shade, 0.55 * shade, 0.95 * shade, np.ones(len(shade))]
    ax.add_collection3d(Poly3DCollection(tri, facecolors=col, edgecolors="none"))
    lo, hi = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(hi - lo); ax.view_init(elev, azim); ax.set_axis_off()
plt.tight_layout(); plt.savefig(out); print("saved", out)
