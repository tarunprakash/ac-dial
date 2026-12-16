"""Fit camera pose for the side photo from minifig reference points, then measure the knob.
World frame (mm): x = image-right, y = away from camera, z = up; origin on the panel under the minifig's centre.
"""
import numpy as np

F0 = 2796.0            # px, 24 mm-equiv on a 4032x3024 frame
PP = np.array([1512.0, 2016.0])

def crop2full(origin, scale, pts):
    return [(origin[0] + x / scale, origin[1] + y / scale) for x, y in pts]

# --- minifig model points (mm) and observed pixels (full-res) ---------------------------
TOP = ((300, 850), 1.4783)
BOT = ((150, 1950), 1.2593)
obs, mdl, names = [], [], []
def add(name, m, crop, pt):
    names.append(name); mdl.append(m); obs.append(crop2full(crop[0], crop[1], [pt])[0])

YT, YTOE = -3.9, -5.6            # torso front face, toe front
add("torso bot L", (-7.35, YT, 16.0), BOT, (335, 347))
add("torso bot R", (+7.35, YT, 16.0), BOT, (1197, 402))
add("foot L outer", (-7.8, YTOE, 0.0), BOT, (372, 1222))
add("foot L inner", (-0.4, YTOE, 0.0), BOT, (752, 1258))
add("foot R inner", (+0.4, YTOE, 0.0), BOT, (822, 1262))
add("foot R outer", (+7.8, YTOE, 0.0), BOT, (1200, 1302))
add("shoulder mid", (0.0, -3.7, 28.8), TOP, (686, 1088))
add("head sil L", (-5.08, -0.5, 34.0), TOP, (268, 650))
add("head sil R", (+5.08, -0.5, 34.0), TOP, (1078, 650))
add("stud top L", (-2.4, 0.0, 40.1), TOP, (462, 155))
add("stud top R", (+2.4, 0.0, 40.1), TOP, (860, 160))
add("stud base front", (0.0, -2.4, 38.4), TOP, (661, 300))
obs = np.array(obs); mdl = np.array(mdl)

def rodrigues(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K

BASE = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)   # rows: right, down, forward

def cam(p):
    R = rodrigues(p[:3]) @ BASE
    C = p[3:6]
    f = F0 * (p[6] if len(p) > 6 else 1.0)
    return R, C, f

def project(p, X):
    R, C, f = cam(p)
    Xc = (np.atleast_2d(X) - C) @ R.T
    return PP + f * Xc[:, :2] / Xc[:, 2:3]

def lm(fun, p0, iters=200):
    p = np.array(p0, float); lam = 1e-3
    r = fun(p); cost = r @ r
    for _ in range(iters):
        J = np.empty((len(r), len(p)))
        for i in range(len(p)):
            d = np.zeros(len(p)); d[i] = 1e-5 * max(1.0, abs(p[i]))
            J[:, i] = (fun(p + d) - r) / d[i]
        A = J.T @ J; g = J.T @ r
        while True:
            step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), -g)
            r2 = fun(p + step); c2 = r2 @ r2
            if c2 < cost:
                p, r, cost, lam = p + step, r2, c2, lam * 0.3
                break
            lam *= 5
            if lam > 1e12:
                return p, r
    return p, r

def res_pose(p):
    return (project(p, mdl) - obs).ravel()

p0 = np.array([np.deg2rad(35), 0, 0, 3.0, -45.0, 50.0])   # pitch down about camera x-axis
for label, start in (("f fixed", p0), ("f free", np.append(p0, 1.0))):
    p, r = lm(res_pose, start)
    R, C, f = cam(p)
    fwd = R[2]
    print(f"\n[{label}] camera centre C = {np.round(C,1)} mm, f = {f:.0f} px, "
          f"pitch down = {np.degrees(np.arcsin(-fwd[2])):.1f} deg, rms = {np.sqrt(np.mean(r**2)):.1f} px")
    for n, rr in zip(names, r.reshape(-1, 2)):
        print(f"   {n:16s} dx={rr[0]:6.1f} dy={rr[1]:6.1f}")
    if label == "f fixed":
        P_FIXED = p
    else:
        P_FREE = p

# --- knob measurements -------------------------------------------------------------------
DIAL = ((1450, 1850), 1.0625)
base_px = crop2full(*DIAL, [(85, 1075), (150, 1240), (300, 1383), (500, 1480), (700, 1540),
                            (900, 1565), (1100, 1562), (1300, 1515), (1450, 1420), (1530, 1290)])
rim_px = crop2full(*DIAL, [(120, 905), (200, 1020), (300, 1075), (450, 1115), (560, 1130),
                           (1290, 1165), (1400, 1150), (1500, 1080), (1530, 1010)])
ridge_px = crop2full(*DIAL, [(905, 432), (1205, 440)])

def ray_plane(p, px, z):
    R, C, f = cam(p)
    out = []
    for u, v in px:
        d = R.T @ np.array([(u - PP[0]) / f, (v - PP[1]) / f, 1.0])
        t = (z - C[2]) / d[2]
        out.append(C + t * d)
    return np.array(out)

def circle_fit(P):
    A = np.c_[2 * P[:, 0], 2 * P[:, 1], np.ones(len(P))]
    b = (P[:, :2] ** 2).sum(1)
    cx, cy, c = np.linalg.lstsq(A, b, rcond=None)[0]
    return np.array([cx, cy]), np.sqrt(c + cx * cx + cy * cy)

def measure(p, label):
    print(f"\n=== knob, pose [{label}] ===")
    G = ray_plane(p, base_px, 0.0)
    c, Rb = circle_fit(G)
    print(f"base circle on panel: centre {np.round(c,1)}, diameter {2*Rb:.1f} mm "
          f"(radial rms {np.sqrt(np.mean((np.linalg.norm(G[:, :2]-c,axis=1)-Rb)**2)):.2f} mm)")
    # skirt height: plane height at which the rim points sit on a circle of the same centre/radius
    best = None
    for hs in np.arange(2.0, 12.01, 0.1):
        Q = ray_plane(p, rim_px, hs)
        e = np.linalg.norm(Q[:, :2] - c, axis=1) - Rb
        s = np.sqrt(np.mean(e ** 2))
        if best is None or s < best[1]:
            best = (hs, s)
    print(f"skirt (base disc) height: {best[0]:.1f} mm (rim-fit rms {best[1]:.2f} mm)")
    # ridge top height from (a) top-face width and (b) end distance from the axis
    for ht in np.arange(17.0, 23.01, 0.5):
        Q = ray_plane(p, ridge_px, ht)
        w = np.linalg.norm(Q[0] - Q[1])
        mid = (Q[0] + Q[1]) / 2
        dist = np.linalg.norm(mid[:2] - c)
        print(f"   h_top={ht:5.1f}: near-edge width {w:5.2f} mm, near-edge distance from axis {dist:5.2f} mm")
    return c, Rb

measure(P_FIXED, "f fixed")
measure(P_FREE, "f free")


# --- joint fit: pose + knob base circle of known diameter (28.0 mm from the top-down photo) -----
R_KNOWN = 14.0
bp = np.array(base_px)
def res_joint(q):
    p, c = q[:6], q[6:8]
    r1 = (project(p, mdl) - obs).ravel()
    G = ray_plane(p, base_px, 0.0)
    r2 = (np.linalg.norm(G[:, :2] - c, axis=1) - R_KNOWN) * 55.0   # mm -> px-equivalent
    return np.concatenate([r1, r2])
q, r = lm(res_joint, np.concatenate([P_FIXED, [30.0, 3.0]]))
Rm, C, f = cam(q[:6])
print(f"\n[joint] C = {np.round(C,1)}, pitch = {np.degrees(np.arcsin(-Rm[2][2])):.1f} deg, "
      f"rms = {np.sqrt(np.mean(r**2)):.1f} px, knob centre {np.round(q[6:8],1)}")
for n, rr in zip(names, r[:2*len(names)].reshape(-1, 2)):
    print(f"   {n:16s} dx={rr[0]:6.1f} dy={rr[1]:6.1f}")
c = q[6:8]
for hs in np.arange(4.0, 9.01, 0.5):
    Q = ray_plane(q[:6], rim_px, hs)
    e = np.linalg.norm(Q[:, :2] - c, axis=1) - R_KNOWN
    print(f"   skirt h={hs:.1f}: rim radial error mean {e.mean():+.2f} mm, rms {np.sqrt(np.mean(e**2)):.2f}")
for ht in np.arange(17.0, 23.01, 0.5):
    Q = ray_plane(q[:6], ridge_px, ht)
    print(f"   h_top={ht:5.1f}: near-edge width {np.linalg.norm(Q[0]-Q[1]):5.2f} mm, "
          f"distance from axis {np.linalg.norm(((Q[0]+Q[1])/2)[:2]-c):5.2f} mm")
