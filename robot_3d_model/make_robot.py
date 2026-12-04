"""Generate a printable toy-robot STL for import into Tinkercad.

Every part is a convex solid; parts overlap so Tinkercad / slicers merge them.
Designed to print standing up with no supports: flat feet, and every
overhang (head underside, arm undersides, torso flare) is kept at <= 45 deg.

Units: millimetres. Z is up, the robot faces -Y.
Run:  python make_robot.py   ->  robot.stl (+ robot_preview.png)
"""
import struct
import numpy as np
from scipy.spatial import ConvexHull

parts = []  # list of (N,3) point clouds, each one convex solid


def box(x0, x1, y0, y1, z0, z1):
    parts.append(np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float))


def hull(*pts):
    parts.append(np.array(pts, float))


def frustum(cx, cy, w0, d0, z0, w1, d1, z1):
    """Rectangle w0 x d0 at z0 blended to w1 x d1 at z1."""
    pts = []
    for w, d, z in ((w0, d0, z0), (w1, d1, z1)):
        for sx in (-1, 1):
            for sy in (-1, 1):
                pts.append([cx + sx * w / 2, cy + sy * d / 2, z])
    parts.append(np.array(pts, float))


def cylinder(c, axis, r, h, n=48):
    c = np.array(c, float)
    a = np.array(axis, float); a /= np.linalg.norm(a)
    u = np.cross(a, [0, 0, 1] if abs(a[2]) < 0.9 else [1, 0, 0]); u /= np.linalg.norm(u)
    v = np.cross(a, u)
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.outer(np.cos(t), u) * r + np.outer(np.sin(t), v) * r
    parts.append(np.vstack([c + ring, c + ring + a * h]))


def sphere(c, r, n=24):
    pts = []
    for i in range(1, n):
        th = np.pi * i / n
        for j in range(2 * n):
            ph = np.pi * j / n
            pts.append([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)])
    pts += [[0, 0, 1], [0, 0, -1]]
    parts.append(np.array(c, float) + r * np.array(pts))


# ---------------- robot geometry ----------------
for s in (-1, 1):
    # feet (flat on the bed, slightly chamfered top)
    frustum(s * 11, -2, 18, 26, 0, 14, 22, 7)
    # legs
    box(s * 11 - 5, s * 11 + 5, -5, 5, 5, 32)
    # knee pads
    box(s * 11 - 6, s * 11 + 6, -6.5, -4, 16, 22)

# pelvis, then torso flaring out at 45 deg
box(-17, 17, -9, 9, 30, 38)
frustum(0, 0, 34, 18, 36, 42, 24, 41)
box(-21, 21, -12, 12, 40, 72)
# shoulders bevel into neck
frustum(0, 0, 42, 24, 71, 30, 18, 76)

# chest panel + buttons + vent bars
box(-12, 12, -14, -11, 50, 66)
for x in (-6, 0, 6):
    cylinder((x, -13.5, 61), (0, -1, 0), 2.2, 2.5)
for z in (53, 55.5):
    box(-9, 9, -15, -13, z, z + 1.2)

# backpack (battery pack)
box(-14, 14, 11, 18, 44, 68)

# arms: hug the torso, undersides sloped 45 deg so no supports needed
for s in (-1, 1):
    xi, xo = s * 20, s * 30
    hull([xi, -6, 70], [xo, -6, 70], [xi, 6, 70], [xo, 6, 70],
         [xi, -6, 40], [xi, 6, 40], [xo, -6, 50], [xo, 6, 50])
    # shoulder cap
    hull([xi, -7, 74], [s * 26, -7, 74], [xi, 7, 74], [s * 26, 7, 74],
         [xi, -7, 64], [xi, 7, 64], [s * 32, -7, 70], [s * 32, 7, 70], [s * 32, -7, 60], [s * 32, 7, 60])
    # claw hands (sloped wedges)
    hull([xi, -5, 44], [s * 31, -5, 51], [xi, 5, 44], [s * 31, 5, 51],
         [xi, -5, 34], [xi, 5, 34])

# neck
box(-7, 7, -7, 7, 74, 82)

# head: 45 deg chin bevel, then block
frustum(0, 0, 14, 14, 80, 36, 30, 91)
box(-18, 18, -15, 15, 90, 114)
# brow / visor
box(-16, 16, -17, -14, 104, 109)

# eyes (raised discs with pupils)
for s in (-1, 1):
    cylinder((s * 8, -14.5, 98), (0, -1, 0), 5, 2.5)
    cylinder((s * 8, -16.5, 98), (0, -1, 0), 2.2, 1.5)
# mouth grille
box(-9, 9, -16.5, -14.5, 92.5, 94)

# ear bolts
for s in (-1, 1):
    cylinder((s * 17.5, 0, 102), (s, 0, 0), 5, 3)
    cylinder((s * 20, 0, 102), (s, 0, 0), 2.5, 2.5)

# antenna
cylinder((0, 0, 113.5), (0, 0, 1), 1.8, 12, n=24)
sphere((0, 0, 127), 4)


# ---------------- export ----------------
def triangles(pts):
    h = ConvexHull(pts)
    centre = pts.mean(axis=0)
    out = []
    for simplex in h.simplices:
        a, b, c = pts[simplex]
        n = np.cross(b - a, c - a)
        if np.dot(n, a - centre) < 0:
            b, c = c, b
            n = -n
        out.append((n / np.linalg.norm(n), a, b, c))
    return out


tris = [t for p in parts for t in triangles(p)]

with open("robot.stl", "wb") as f:
    f.write(b"Printable toy robot".ljust(80, b" "))
    f.write(struct.pack("<I", len(tris)))
    for n, a, b, c in tris:
        f.write(struct.pack("<12fH", *n, *a, *b, *c, 0))

allpts = np.vstack(parts)
print(f"{len(parts)} parts, {len(tris)} triangles")
print("size (mm):", np.round(allpts.max(0) - allpts.min(0), 1), "min z:", allpts[:, 2].min())

# preview
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

fig = plt.figure(figsize=(10, 6))
for i, (elev, azim) in enumerate(((15, -60), (15, -120))):
    ax = fig.add_subplot(1, 2, i + 1, projection="3d")
    light = np.array([0.4, -0.6, 0.7]); light /= np.linalg.norm(light)
    shade = [0.35 + 0.65 * max(0, np.dot(n, light)) for n, *_ in tris]
    pc = Poly3DCollection([[a, b, c] for _, a, b, c in tris],
                          facecolors=[(0.3 * s, 0.55 * s, 0.85 * s) for s in shade], edgecolor="none")
    ax.add_collection3d(pc)
    ax.set_xlim(-45, 45); ax.set_ylim(-45, 45); ax.set_zlim(0, 130)
    ax.set_box_aspect((90, 90, 130))
    ax.view_init(elev, azim)
    ax.set_axis_off()
plt.tight_layout()
plt.savefig("robot_preview.png", dpi=110)
