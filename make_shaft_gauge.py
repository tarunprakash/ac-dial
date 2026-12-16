"""Shaft-fit gauge pins for the AC mode-switch D-shaft.

Ten loose pins, printed stem-up with no supports:
  * round head  = diameter gauge (plain round socket)
  * square head = flat gauge (open slot; fits when slot >= flat-to-round size)
The number of notches in the head is the size index (1 = smallest).

Each stem is 10.5 mm across so it can reach down into the ~12 mm panel hole
if the shaft tip sits below the panel surface.

Needs: pip install manifold3d numpy
Run:   python make_shaft_gauge.py [out.stl]
"""
import struct
import sys
from pathlib import Path

import numpy as np
from manifold3d import CrossSection, Manifold

# ---- parameters (mm) -------------------------------------------------------
ROUND_SOCKETS = [6.2, 6.5, 6.8, 7.1, 7.4]   # nominal printed hole diameters
FLAT_SLOTS = [3.8, 4.1, 4.4, 4.7, 5.0]      # nominal printed slot widths
STEM_D = 10.5
STEM_H = 12.0
SOCKET_DEPTH = 9.0
HEAD_T = 3.0
HEAD_ROUND_D = 18.0
HEAD_SQUARE = 16.0
NOTCH_D = 2.4
LEAD_IN = 0.5
PITCH = 22.0
SEG = 96


def round_head(n_notches):
    cs = CrossSection.circle(HEAD_ROUND_D / 2, SEG)
    for i in range(n_notches):
        a = np.deg2rad(90 - 22 * (i - (n_notches - 1) / 2))
        r = HEAD_ROUND_D / 2
        cs -= CrossSection.circle(NOTCH_D / 2, 24).translate((r * np.cos(a), r * np.sin(a)))
    return cs.extrude(HEAD_T)


def square_head(n_notches):
    h = HEAD_SQUARE / 2
    # rounded square: hull of four corner circles
    cs = CrossSection.batch_hull(
        [CrossSection.circle(1.5, 24).translate((sx * (h - 1.5), sy * (h - 1.5)))
         for sx in (-1, 1) for sy in (-1, 1)])
    for i in range(n_notches):
        x = 3.0 * (i - (n_notches - 1) / 2)
        cs -= CrossSection.circle(NOTCH_D / 2, 24).translate((x, h))
    return cs.extrude(HEAD_T)


def stem():
    return Manifold.cylinder(STEM_H, STEM_D / 2, STEM_D / 2, SEG).translate((0, 0, HEAD_T))


def round_pin(d, idx):
    top = HEAD_T + STEM_H
    bore = Manifold.cylinder(SOCKET_DEPTH + 1, d / 2, d / 2, SEG).translate((0, 0, top - SOCKET_DEPTH))
    lead = Manifold.cylinder(LEAD_IN + 0.01, d / 2, d / 2 + LEAD_IN, SEG).translate((0, 0, top - LEAD_IN))
    return (round_head(idx) + stem()) - bore - lead


def slot_pin(w, idx):
    top = HEAD_T + STEM_H
    slot = Manifold.cube((w, STEM_D + 2, SOCKET_DEPTH + 1)).translate(
        (-w / 2, -(STEM_D + 2) / 2, top - SOCKET_DEPTH))
    return (square_head(idx) + stem()) - slot


def write_stl(manifold, path):
    mesh = manifold.to_mesh()
    v = np.asarray(mesh.vert_properties, dtype=np.float64)[:, :3]
    t = np.asarray(mesh.tri_verts, dtype=np.int64)
    tri = v[t]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, ln, out=np.zeros_like(n), where=ln > 0)
    rec = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    rec["n"], rec["v"] = n, tri
    with open(path, "wb") as f:
        f.write(b"AC mode shaft fit gauge".ljust(80, b" "))
        f.write(struct.pack("<I", len(t)))
        f.write(rec.tobytes())
    return v, t


def build():
    pins = []
    for i, d in enumerate(ROUND_SOCKETS):
        pins.append(("round", d, i + 1, round_pin(d, i + 1).translate((i * PITCH, 0, 0))))
    for i, w in enumerate(FLAT_SLOTS):
        pins.append(("slot", w, i + 1, slot_pin(w, i + 1).translate((i * PITCH, PITCH, 0))))
    return pins


if __name__ == "__main__":
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).with_name("shaft_gauge.stl")
    pins = build()
    for kind, size, idx, m in pins:
        print(f"{kind:5s} #{idx}  {size:.1f} mm  volume {m.volume()/1000:.2f} cm3  genus {m.genus()}  status {m.status()}")
    whole = Manifold.compose([m for *_, m in pins])
    v, t = write_stl(whole, out)
    lo, hi = v.min(0), v.max(0)
    print(f"wrote {out}  ({len(t)} triangles)  bbox {np.round(hi - lo, 1)} mm  total {whole.volume()/1000:.1f} cm3")
