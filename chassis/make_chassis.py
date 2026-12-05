"""3D-printable chassis for the final_robot_8s build, for import into Tinkercad.

Robot frame as in Webots (protos/FinalRobot.proto): x forward, y left, z up,
millimetres, origin under the robot centre. Axle at x = 8 mm, 20 mm up
(40 mm wheels).

Version 2: wide and low. The body uses the room the rules and the arena allow
(see README): a 112 mm base with the wheels outside it (125 mm track), the
battery and power modules inside the base, and one flat 144 mm top deck for
the controller boards. No board stack.

Printed parts (each STL is laid flat, ready to slice):
  base_<L>.stl          floor plate, walls with the 8 VL53L0X mounts, line-bar
                        crossbar; inside: battery and power modules (layout L)
  electronics_deck_<L>.stl  top deck: holes for the chosen electronics layout,
                        camera tower, claw masts
  motor_cradle.stl      x2, clamps an N20 motor under the floor plate
  caster.stl            rear ball caster for a 1/2" (12.7 mm) ball
<L> is the electronics layout (layouts.py): A = low centre of gravity,
B = everything on the deck.

Run:  python make_chassis.py   (needs numpy, matplotlib, manifold3d)
"""
import math
import struct
from pathlib import Path

import numpy as np
from manifold3d import Manifold as M

OUT = Path(__file__).resolve().parent
SEG = 48

# ------------------------------------------------------------------ dimensions
WHEEL_R, WHEEL_W = 20.0, 10.0
AXLE_X, AXLE_Z = 8.0, 20.0
MOTOR_W, MOTOR_H = 12.0, 10.0      # N20 cross-section (flats top and bottom)
MOTOR_LEN = 31.0                   # gearbox face to back of the encoder: measure yours

DECK_Z0, DECK_T = 25.0, 3.0        # floor plate: underside sits on the motors
DECK_Z1 = DECK_Z0 + DECK_T
WALL_T = 2.0
BX_F, BX_R, BY = 42.0, -60.0, 56.0  # base front x, rear x, half width
CHAMFER = 80.0                     # front corners cut at x + |y| = CHAMFER (the 45 / 70 deg sensors sit there)
WALL_TOP = 58.0
TOP_T = 3.0                        # electronics deck thickness
TOF_Z = 45.0                       # VL53L0X sensor centre height
M3, M3_TAP, M2, M2_TAP = 3.4, 2.8, 2.3, 1.8   # clearance / self-tap

WHEEL_GAP = 1.5                    # gearbox face to wheel
GEARBOX_Y = BY                     # motors under the floor plate, gearbox at its edge
WHEEL_Y = GEARBOX_Y + WHEEL_GAP + WHEEL_W / 2   # wheel centre, = track / 2

# Top deck: straight front at x = 44 (claw masts), rounded rear corners so
# every point stays inside a 95 mm circle round the axle (turns in a maze cell).
DECK2_X = (-66.0, 44.0)
DECK2_Y = 72.0
DECK2_REAR_R = 24.0

# VL53L0X positions on the real chassis (x, y, yaw deg): module front face.
# The angled ones sit on the chamfers, the side ones behind the wheels.
TOF = [('ds_f', 44.1, 0.0, 0), ('ds_fl45', 39.0, 44.0, 45), ('ds_fr45', 39.0, -44.0, -45),
       ('ds_fl70', 29.7, 53.0, 70), ('ds_fr70', 29.7, -53.0, -70),
       ('ds_l', -30.0, 58.1, 90), ('ds_r', -30.0, -58.1, -90), ('ds_b', -62.1, 0.0, 180)]
TOF_PAD = (14.0, 24.0, 3.0)        # pad width, height, thickness
TOF_MOD_T = 2.0                    # module board + chip in front of the pad
TOF_HOLES = 20.0                   # M2 hole spacing (vertical) - GY-530 style module

CASTER_X, BALL_D = -48.0, 12.7

# Tilting camera (make_camera.py): the whole ESP32-CAM turns about a y axis
# on an SG90 held by a tower at the front right of the deck.
CAM_AXIS_X, CAM_AXIS_Z = 34.0, 79.0
CAM_Y = 6.0                        # ESP32-CAM centre, lying sideways; the lens ends up at y = -3.75
CAM_TOWER_HOLES = [(24.0, -26.0), (35.0, -26.0)]

LUG_X = (-48.0, 14.0)
LUG_Y = BY + 3.0
CRADLE_Y = (GEARBOX_Y - 22.0, GEARBOX_Y - 4.0)
CRADLE_HOLES = [(AXLE_X + sx, s * sum(CRADLE_Y) / 2) for sx in (-10, 10) for s in (1, -1)]
CASTER_HOLES = [(CASTER_X, s * 11.0) for s in (1, -1)]
MAST_HOLES = [(x, s * 42.0) for x in (24.0, 40.0) for s in (1, -1)]


# ------------------------------------------------------------------ helpers
def box(x0, x1, y0, y1, z0, z1):
    return M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl(x, y, z0, z1, r, n=SEG):
    return M.cylinder(z1 - z0, r, r, n).translate([x, y, z0])


def cone(x, y, z0, z1, r0, r1, n=SEG):
    return M.cylinder(z1 - z0, r0, r1, n).translate([x, y, z0])


def cyl_axis(p, axis, r, length, n=SEG):
    """Cylinder starting at p along a unit axis in the xy plane or along y."""
    c = M.cylinder(length, r, r, n)
    ax = np.array(axis, float)
    if abs(ax[1]) > 0.99:
        c = c.rotate([-90 if ax[1] > 0 else 90, 0, 0])
    else:
        yaw = math.degrees(math.atan2(ax[1], ax[0]))
        c = c.rotate([0, 90, 0]).rotate([0, 0, yaw])
    return c.translate(p)


def hull(pts):
    return M.hull_points([list(map(float, p)) for p in pts])


def rplate(x0, x1, y0, y1, z0, z1, r):
    return M.batch_hull([cyl(x, y, z0, z1, r) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)])


def slot(x0, y0, x1, y1, z0, z1, r):
    return M.batch_hull([cyl(x0, y0, z0, z1, r), cyl(x1, y1, z0, z1, r)])


def union(parts):
    return M.batch_boolean(parts, 0) if len(parts) > 1 else parts[0]


def csk(x, y, ztop):
    """M3 countersunk hole, head flush with the top face at ztop."""
    return union([cyl(x, y, ztop - 20, ztop + 1, M3 / 2), cone(x, y, ztop - 1.8, ztop + 0.01, M3 / 2, 3.2)])


def nut_trap(x, y, z0, depth):
    return M.cylinder(depth, 3.2, 3.2, 6).translate([x, y, z0])   # M3 nut, 5.5 mm flats


def frame(yaw):
    a = math.radians(yaw)
    return np.array([math.cos(a), math.sin(a), 0.0]), np.array([-math.sin(a), math.cos(a), 0.0])


# ------------------------------------------------------------------ base
def outline(inset=0.0):
    """Base footprint: rectangle with the two front corners chamfered."""
    bx, rx, by, k = BX_F - inset, BX_R + inset, BY - inset, CHAMFER - inset * math.sqrt(2)
    return [(rx, -by), (rx, by), (k - by, by), (bx, k - bx), (bx, bx - k), (k - by, -by)]


def prism(pts, z0, z1):
    return hull([(x, y, z) for x, y in pts for z in (z0, z1)])


def tof_pad(sx, sy, yaw):
    d, t = frame(yaw)
    w, h, th = TOF_PAD
    c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T            # outer face centre
    z0, z1 = TOF_Z - h / 2, TOF_Z + h / 2
    face = [c + t * u + np.array([0, 0, z - TOF_Z]) for u in (-w / 2, w / 2) for z in (z0, z1)]
    pts = face + [p - d * th for p in face]
    # brace back to the wall: project each point onto the nearest wall face,
    # dropping 45 deg below so nothing overhangs when printed upright
    brace = []
    for p in pts:
        q = p.copy()
        xw = BX_F if p[0] > 0 else -BX_R
        dx, dy = xw - abs(p[0]), BY - abs(p[1])
        if dx < dy:
            q[0] = math.copysign(xw - WALL_T, p[0]); off = abs(p[0]) - (xw - WALL_T)
        else:
            q[1] = math.copysign(BY - WALL_T, p[1]); off = abs(p[1]) - (BY - WALL_T)
        if off > 0:
            q[2] = max(DECK_Z1, p[2] - off)
        brace.append(q)
    pad = hull(pts + brace)
    # trim: nothing in front of the module face, nothing inside the base
    front = hull([c + d * a + t * u + np.array([0, 0, v]) for a in (0, 60) for u in (-60, 60) for v in (-60, 60)])
    bay = prism(outline(WALL_T), DECK_Z0, WALL_TOP + 1)
    pad = pad - front - bay
    # wire window through pad and wall, M2 holes
    win = hull([c + d * 1 + t * u + np.array([0, 0, dz]) for u in (-3.5, 3.5) for dz in (-5, 5)]
               + [c - d * 9 + t * u + np.array([0, 0, dz]) for u in (-3.5, 3.5) for dz in (-5, 5)])
    holes = [cyl_axis(c + d * 1 + np.array([0, 0, dz]), -d, M2 / 2, 8, 16)
             for dz in (-TOF_HOLES / 2, TOF_HOLES / 2)]
    return pad, union([win] + holes)


def make_base(layout='A'):
    from layouts import base_cuts
    solid = [
        prism(outline(), DECK_Z0, DECK_Z1),
        rplate(30, 44, -40, 40, DECK_Z0, DECK_Z1, 3),        # line sensor crossbar
    ]
    walls = prism(outline(), DECK_Z1 - 0.01, WALL_TOP) - prism(outline(WALL_T), DECK_Z0, WALL_TOP + 1)
    solid.append(walls)
    cuts = []
    for _, sx, sy, yaw in TOF:
        pad, cut = tof_pad(sx, sy, yaw)
        solid.append(pad)
        cuts.append(cut)
    for _, sx, sy, yaw in TOF:                       # keep every module and its beam clear of the other pads
        d, t = frame(yaw)
        c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T
        cuts.append(hull([c + d * a + t * u + np.array([0, 0, v]) for a in (0, 40) for u in (-5.6, 5.6) for v in (-12.8, 12.8)]))
    # lugs for the electronics deck: outside the side walls, 45 deg underside
    for lx in LUG_X:
        for s in (1, -1):
            y0 = s * BY
            solid.append(hull([[lx + u, y0, WALL_TOP] for u in (-4, 4)] + [[lx + u, s * (BY + 6), WALL_TOP] for u in (-4, 4)]
                              + [[lx + u, s * (BY + 6), WALL_TOP - 3] for u in (-4, 4)]
                              + [[lx + u, y0, WALL_TOP - 9] for u in (-4, 4)]))
            cuts.append(cyl(lx, s * LUG_Y, WALL_TOP - 12, WALL_TOP + 1, M3_TAP / 2))
    # motor cradles and caster: countersunk from inside, nuts underneath
    for x, y in CRADLE_HOLES + CASTER_HOLES:
        cuts.append(csk(x, y, DECK_Z1))
    # line sensor board: M3 slots in the crossbar
    for s in (1, -1):
        cuts.append(slot(37, s * 26.5, 37, s * 36, DECK_Z0 - 1, DECK_Z1 + 1, M3 / 2))
    # motor cables, beside the battery
    for s in (1, -1):
        y0, y1 = sorted((s * 22, s * 30))
        cuts.append(box(-8, 0, y0, y1, DECK_Z0 - 1, DECK_Z1 + 1))
    # rear wall: power switch (6.5 mm toggle) and DC charge jack (8 mm)
    cuts.append(cyl_axis([BX_R - 1, -14, 52], [1, 0, 0], 3.25, 4))
    cuts.append(cyl_axis([BX_R - 1, 14, 52], [1, 0, 0], 4.0, 4))
    cuts += base_cuts(layout)
    return union(solid) - union(cuts)


# ------------------------------------------------------------------ motor cradle
def make_cradle():
    """In robot coordinates for the left motor (y > 0)."""
    y0, y1 = CRADLE_Y
    yh = (y0 + y1) / 2
    zb = AXLE_Z - MOTOR_H / 2 - 2.8
    body = box(AXLE_X - 14, AXLE_X + 14, y0, y1, zb, DECK_Z0)
    nuts = [nut_trap(AXLE_X + sx, yh, zb - 0.01, 2.6) for sx in (-10, 10)]
    channel = box(AXLE_X - MOTOR_W / 2 - 0.15, AXLE_X + MOTOR_W / 2 + 0.15, y0 - 1, y1 + 1,
                  AXLE_Z - MOTOR_H / 2 - 0.1, DECK_Z0 + 1)
    holes = [cyl(AXLE_X + sx, yh, zb - 1, DECK_Z0 + 1, M3 / 2) for sx in (-10, 10)]
    return body - union([channel] + holes + nuts)


# ------------------------------------------------------------------ caster
def make_caster():
    r_ball = BALL_D / 2
    zc = r_ball                       # ball touches the floor
    r_cav, r_open = r_ball + 0.2, r_ball - 0.35
    z_bot = zc - math.sqrt(r_cav ** 2 - r_open ** 2)
    fl_z0 = DECK_Z0 - 4
    body = union([cyl(CASTER_X, 0, z_bot, DECK_Z0, 9.0),
                  rplate(CASTER_X - 7, CASTER_X + 7, -15, 15, fl_z0, DECK_Z0, 3)])
    cuts = [M.sphere(r_cav, 64).translate([CASTER_X, 0, zc]),
            cyl(CASTER_X, 0, z_bot - 1, zc, r_open)]
    for a in (0, 90):                  # 4 flex slits so the ball snaps in
        sl = box(-12, 12, -0.6, 0.6, z_bot - 1, zc + 1.5).rotate([0, 0, a + 45])
        cuts.append(sl.translate([CASTER_X, 0, 0]))
    for x, y in CASTER_HOLES:
        cuts.append(cyl(x, y, fl_z0 - 1, DECK_Z0 + 1, M3 / 2))
        cuts.append(nut_trap(x, y, fl_z0 - 0.01, 2.6))
    return body - union(cuts)


# ------------------------------------------------------------------ electronics deck
def deck_outline(z0, z1):
    r = DECK2_REAR_R
    return M.batch_hull([cyl(DECK2_X[0] + r, s * (DECK2_Y - r), z0, z1, r, 64) for s in (1, -1)]
                        + [cyl(DECK2_X[1] - 6, s * (DECK2_Y - 6), z0, z1, 6) for s in (1, -1)])


def make_deck2(layout='A'):
    from layouts import deck_cuts
    z0, z1 = WALL_TOP, WALL_TOP + TOP_T
    solid = deck_outline(z0, z1)
    cuts = [cyl(x, y, z0 - 1, z1 + 1, M3 / 2) for x, y in CAM_TOWER_HOLES + MAST_HOLES]
    for lx in LUG_X:
        for s in (1, -1):
            cuts.append(cyl(lx, s * LUG_Y, z0 - 1, z1 + 1, M3 / 2))
    # wire openings: centre (base -> deck), sides (ToF, motors), camera cable
    cuts.append(slot(-18, 0, 0, 0, z0 - 1, z1 + 1, 7))
    for s in (1, -1):
        cuts.append(slot(-40, s * 48, -26, s * 48, z0 - 1, z1 + 1, 3))
        cuts.append(slot(0, s * 48, 8, s * 48, z0 - 1, z1 + 1, 3))
    cuts += deck_cuts(layout)
    return solid - union(cuts)


# ------------------------------------------------------------------ bought parts (preview / fit checks)
def bought_parts():
    """[(name, solid)] of the drive, battery-free chassis parts."""
    parts = []
    for s, side in ((1, 'L'), (-1, 'R')):
        wy = s * WHEEL_Y
        parts.append((f'wheel {side}', cyl_axis([AXLE_X, wy - WHEEL_W / 2, AXLE_Z], [0, 1, 0], WHEEL_R, WHEEL_W)))
        y0, y1 = sorted((s * (GEARBOX_Y - MOTOR_LEN), s * GEARBOX_Y))
        parts.append((f'motor {side}', box(AXLE_X - MOTOR_W / 2, AXLE_X + MOTOR_W / 2, y0, y1,
                                            AXLE_Z - MOTOR_H / 2, AXLE_Z + MOTOR_H / 2)))
    parts.append(('caster ball', M.sphere(BALL_D / 2, 32).translate([CASTER_X, 0, BALL_D / 2])))
    for name, sx, sy, yaw in TOF:                   # module boards, 10.7 x 25 mm, standing up
        d, t = frame(yaw)
        c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T
        parts.append((f'ToF {name}', hull([c + t * u + np.array([0, 0, v]) + d * th
                                           for u in (-5.35, 5.35) for v in (-12.5, 12.5) for th in (0, 1.6)])))
    parts.append(('line sensor board', box(30, 44, -37.5, 37.5, 9, 10.6)))
    return parts


# ------------------------------------------------------------------ export
def stl(man, path):
    mesh = man.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    n = np.cross(b - a, c - a)
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    with open(path, 'wb') as fh:
        fh.write(b'final_robot_8s chassis'.ljust(80, b' '))
        fh.write(struct.pack('<I', len(f)))
        for i in range(len(f)):
            fh.write(struct.pack('<12fH', *n[i], *a[i], *b[i], *c[i], 0))


def to_bed(man, flip=False):
    """Lay a part flat for printing: optionally upside down, min corner at 0."""
    if flip:
        man = man.rotate([180, 0, 0])
    lo = np.array(man.bounding_box()[:3])
    return man.translate(list(-lo))


def printed_parts(layout='A'):
    cradle = make_cradle()
    return {'base': make_base(layout), 'electronics deck': make_deck2(layout), 'motor cradle L': cradle,
            'motor cradle R': cradle.mirror([0, 1, 0]), 'caster': make_caster()}


def main():
    from layouts import LAYOUTS, layout_parts
    for L in LAYOUTS:
        printed = printed_parts(L)
        for k, m in printed.items():
            assert m.status().name == 'NoError' and not m.is_empty(), k
        problems = []
        others = bought_parts() + [(n, m) for n, m, _ in layout_parts(L)]
        for pn, pm in printed.items():
            for bn, bm in others:
                if (bn == 'caster ball' and pn == 'caster') or (bn.startswith('motor') and pn.startswith('motor cradle')):
                    continue
                v = (pm ^ bm).volume()
                if v > 0.5:
                    problems.append(f'{pn} overlaps {bn}: {v:.1f} mm3')
        # electronics against each other
        lp = layout_parts(L)
        for i, (an, am, _) in enumerate(lp):
            for bn, bm, _ in lp[i + 1:]:
                if an.split(' (')[0] == bn.split(' (')[0]:
                    continue
                v = (am ^ bm).volume()
                if v > 0.5:
                    problems.append(f'{an} overlaps {bn}: {v:.1f} mm3')
        print(f'layout {L} fit check:', 'OK' if not problems else '\n  ' + '\n  '.join(problems))
        stl(to_bed(printed['base']), OUT / f'base_{L}.stl')
        stl(to_bed(printed['electronics deck']), OUT / f'electronics_deck_{L}.stl')
    printed = printed_parts('A')
    stl(to_bed(printed['motor cradle L']), OUT / 'motor_cradle.stl')     # channel up, nuts on the bed side
    stl(to_bed(printed['caster'], flip=True), OUT / 'caster.stl')         # flange down
    stl(union(list(printed.values())), OUT / 'chassis_assembly.stl')

    bp = [m for _, m in bought_parts()]
    allp = union(list(printed.values()) + bp)
    lo, hi = np.array(allp.bounding_box()[:3]), np.array(allp.bounding_box()[3:])
    print(f'track {2 * WHEEL_Y:.1f} mm (AXLE_TRACK = {2 * WHEEL_Y / 1000:.4f})')
    print('overall size (no claw) x/y/z mm:', np.round(hi - lo, 1), 'x from', round(lo[0], 1), 'to', round(hi[0], 1))
    for k, m in printed.items():
        b = np.array(m.bounding_box())
        print(f'  {k:18s} {np.round(b[3:] - b[:3], 1)} mm  {m.volume() / 1000 * 1.24:.0f} g PLA (solid)')
    render(printed, bp)


def shade(m, col, light):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    tri = v[np.asarray(mesh.tri_verts)]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    return tri, np.outer(0.35 + 0.65 * np.clip(n @ light, 0, 1), col)


def render(printed, bp):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    groups = [(m, (0.25, 0.45, 0.80)) for m in printed.values()] + [(m, (0.62, 0.62, 0.62)) for m in bp]
    light = np.array([0.3, -0.5, 0.8]); light /= np.linalg.norm(light)
    fig = plt.figure(figsize=(14, 7))
    for i, (elev, azim, title) in enumerate(((22, -55, 'front left'), (28, 140, 'rear right'))):
        ax = fig.add_subplot(1, 2, i + 1, projection='3d')
        polys, cols = zip(*[shade(m, col, light) for m, col in groups])
        ax.add_collection3d(Poly3DCollection(np.concatenate(polys), facecolors=np.concatenate(cols), edgecolor='none'))
        ax.set_xlim(-80, 80); ax.set_ylim(-80, 80); ax.set_zlim(0, 160)
        ax.set_box_aspect((1, 1, 1)); ax.view_init(elev, azim); ax.set_axis_off()
        ax.set_title(title)
    fig.subplots_adjust(0, 0, 1, 0.95, 0, 0)
    plt.savefig(OUT / 'chassis_preview.png', dpi=100)


if __name__ == '__main__':
    main()
