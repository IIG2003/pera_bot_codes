"""3D-printable chassis for the final_robot_8s build, for import into Tinkercad.

Robot frame as in Webots (protos/FinalRobot.proto): x forward, y left, z up,
millimetres, origin under the robot centre. Axle at x = 8 mm, 20 mm up
(40 mm wheels).

Printed parts (each STL is laid flat, ready to slice):
  base.stl            lower deck + sensor walls with the 8 VL53L0X mounts,
                      line-sensor crossbar; the 2 x 18650 holder sits inside
  electronics_deck.stl  top deck: M3 holes for the power, sensor and main
                      boards (pcb_final), camera mount, claw-lift holes
  motor_cradle.stl    x2, clamps an N20 motor under the base deck
  caster.stl          rear ball caster for a 1/2" (12.7 mm) ball
Also:
  chassis_assembly.stl  every printed part in its place (to look at, not print)
  chassis_preview.png   render with the bought parts shown in grey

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
GAP_CENTRE = 1.0                   # between the two encoders
WHEEL_GAP = 1.5                    # gearbox face to wheel
GEARBOX_Y = GAP_CENTRE / 2 + MOTOR_LEN
WHEEL_Y = GEARBOX_Y + WHEEL_GAP + WHEEL_W / 2   # wheel centre, = track / 2

DECK_Z0, DECK_T = 25.0, 3.0        # base deck underside sits on the motors
DECK_Z1 = DECK_Z0 + DECK_T
WALL_T = 2.0
BX, BY = 42.0, 24.0                # base outer half-length / half-width
CHAMFER = 62.5                     # front corners cut at x + |y| = CHAMFER (the 45 deg sensors sit there)
WALL_TOP = 58.0
TOP_T = 3.0                        # electronics deck thickness
TOF_Z = 45.0                       # VL53L0X sensor centre height
M3, M3_TAP, M2 = 3.4, 2.8, 2.3     # clearance / self-tap / M2 clearance

BATT = (77.0, 41.0, 20.0)          # 2 x 18650 holder (x, y, z)

# Board stack on the electronics deck, all centred at x = BOARD_X.
# KiCad x of each board runs along robot y. Hole patterns from pcb_final.
BOARD_X = -21.0                    # 6 mm back so the claw lift clears the main board
BOARDS = {   # name: (size along robot x, along y, hole half-spacing x, y, standoff length)
    'power':  (50.0, 76.0, 20.8, 33.8, 10.0),
    'sensor': (72.0, 78.0, 31.8, 34.8, 30.0),
    'main':   (90.0, 96.0, 40.8, 43.8, 55.0),
}

# VL53L0X positions on the real chassis (x, y, yaw deg). The sim/config
# values are in config.DISTANCE_SENSORS. Here front and rear move out 3 mm
# (the base is 84 mm long to fit the 18650 holder) and the angled modules sit
# far enough out that their boards clear the walls.
TOF = [('ds_f', 44.0, 0.0, 0), ('ds_fl45', 43.5, 22.0, 45), ('ds_fr45', 43.5, -22.0, -45),
       ('ds_fl70', 30.0, 27.9, 70), ('ds_fr70', 30.0, -27.9, -70),
       ('ds_l', 0.0, 26.0, 90), ('ds_r', 0.0, -26.0, -90), ('ds_b', -44.0, 0.0, 180)]
TOF_PAD = (14.0, 24.0, 3.0)        # pad width, height, thickness
TOF_MOD_T = 2.0                    # module board + chip in front of the pad
TOF_HOLES = 20.0                   # M2 hole spacing (vertical) - GY-530 style module

CASTER_X, BALL_D = -30.0, 12.7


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
        dx, dy = BX - abs(p[0]), BY - abs(p[1])
        if dx < dy:
            q[0] = math.copysign(BX - WALL_T, p[0]); off = abs(p[0]) - (BX - WALL_T)
        else:
            q[1] = math.copysign(BY - WALL_T, p[1]); off = abs(p[1]) - (BY - WALL_T)
        if off > 0:
            q[2] = max(DECK_Z1, p[2] - off)
        brace.append(q)
    pad = hull(pts + brace)
    # trim: nothing in front of the module face, nothing inside the battery bay
    front = hull([c + d * a + t * u + np.array([0, 0, v]) for a in (0, 60) for u in (-60, 60) for v in (-60, 60)])
    bay = prism(outline(WALL_T), DECK_Z0, WALL_TOP + 1)
    pad = pad - front - bay
    # wire window through pad and wall, M2 holes
    win = hull([c + d * 1 + t * u + np.array([0, 0, dz]) for u in (-3.5, 3.5) for dz in (-5, 5)]
               + [c - d * 9 + t * u + np.array([0, 0, dz]) for u in (-3.5, 3.5) for dz in (-5, 5)])
    holes = [cyl_axis(c + d * 1 + np.array([0, 0, dz]), -d, M2 / 2, 8, 16)
             for dz in (-TOF_HOLES / 2, TOF_HOLES / 2)]
    return pad, union([win] + holes)


def outline(inset=0.0):
    """Base footprint: rectangle with the two front corners chamfered."""
    bx, by, k = BX - inset, BY - inset, CHAMFER - inset * math.sqrt(2)
    return [(-bx, -by), (-bx, by), (k - by, by), (bx, k - bx), (bx, bx - k), (k - by, -by)]


def prism(pts, z0, z1):
    return hull([(x, y, z) for x, y in pts for z in (z0, z1)])


def make_base():
    solid = [
        prism(outline(), DECK_Z0, DECK_Z1),
        # line sensor crossbar, in front of the wheels
        rplate(30, 44, -40, 40, DECK_Z0, DECK_Z1, 3),
    ]
    walls = prism(outline(), DECK_Z1 - 0.01, WALL_TOP) - prism(outline(WALL_T), DECK_Z0, WALL_TOP + 1)
    solid.append(walls)
    cuts = []
    for _, sx, sy, yaw in TOF:
        pad, cut = tof_pad(sx, sy, yaw)
        solid.append(pad)
        cuts.append(cut)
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
    # line sensor board: M3 slots in the crossbar outside the walls
    for s in (1, -1):
        cuts.append(slot(37, s * 26.5, 37, s * 36, DECK_Z0 - 1, DECK_Z1 + 1, M3 / 2))
    # zip-tie slots for the battery holder
    for x in (-20, 20):
        for s in (1, -1):
            cuts.append(box(x - 1.5, x + 1.5, s * 17 - 2, s * 17 + 2, DECK_Z0 - 1, DECK_Z1 + 1))
    # motor cable holes, beside the battery holder
    for s in (1, -1):
        y0, y1 = sorted((s * (BY - 8), s * (BY - WALL_T - 1)))
        cuts.append(box(-6, 4, y0, y1, DECK_Z0 - 1, DECK_Z1 + 1))
    # rear wall: power switch (6.5 mm toggle) and DC charge jack (8 mm)
    cuts.append(cyl_axis([-BX - 1, -14, 52], [1, 0, 0], 3.25, 4))
    cuts.append(cyl_axis([-BX - 1, 14, 52], [1, 0, 0], 4.0, 4))
    return union(solid) - union(cuts)


LUG_X = (-22.0, 14.0)
LUG_Y = BY + 3.0
CRADLE_HOLES = [(AXLE_X + sx, s * 13.0) for sx in (-10, 10) for s in (1, -1)]
CASTER_HOLES = [(CASTER_X, s * 11.0) for s in (1, -1)]


# ------------------------------------------------------------------ motor cradle
def make_cradle():
    """In robot coordinates for the left motor (y > 0)."""
    y0, y1 = 4.0, 22.0
    zb = AXLE_Z - MOTOR_H / 2 - 2.8
    body = box(AXLE_X - 14, AXLE_X + 14, y0, y1, zb, DECK_Z0)
    nuts = [nut_trap(AXLE_X + sx, 13.0, zb - 0.01, 2.6) for sx in (-10, 10)]
    channel = box(AXLE_X - MOTOR_W / 2 - 0.15, AXLE_X + MOTOR_W / 2 + 0.15, y0 - 1, y1 + 1,
                  AXLE_Z - MOTOR_H / 2 - 0.1, DECK_Z0 + 1)
    holes = [cyl(AXLE_X + sx, 13.0, zb - 1, DECK_Z0 + 1, M3 / 2) for sx in (-10, 10)]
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
DECK2_X = (-66.0, 44.0)
DECK2_Y = 48.0
MAST_HOLES = [(x, s * 26.0) for x in (24.0, 40.0) for s in (1, -1)]


def board_holes(name):
    _, _, hx, hy, _ = BOARDS[name]
    return [(BOARD_X + sx * hx, sy * hy) for sx in (1, -1) for sy in (1, -1)]


def make_deck2():
    z0, z1 = WALL_TOP, WALL_TOP + TOP_T
    plate = rplate(DECK2_X[0], DECK2_X[1], -DECK2_Y, DECK2_Y, z0, z1, 5)
    # camera mount: plate tilted back 34 deg (camera looks 0.6 rad down)
    tilt = 0.6
    n = np.array([math.cos(tilt), 0, -math.sin(tilt)])    # camera axis
    up = np.array([math.sin(tilt), 0, math.cos(tilt)])
    cc = np.array([39.0, 0, z1 + 11])
    cam_pts = []
    for u in (-11, 11):
        for v in (-11, 11):
            for th in (0, -2.5):
                cam_pts.append(cc + np.array([0, u, 0]) + up * v + n * th)
    cam_plate = hull(cam_pts)
    cam_foot = hull([p for p in cam_pts] + [[p[0] - 4, p[1], z1 - 0.5] for p in cam_pts if p[2] < cc[2]])
    cam_win = hull([cc + np.array([0, u, 0]) + up * v + n * th
                    for u in (-4.4, 4.4) for v in (-4.4, 4.4) for th in (2, -6)])
    fpc = hull([cc + np.array([0, u, 0]) + up * v + n * th
                for u in (-5, 5) for v in (-11.5, -4.4) for th in (1, -1.2)])   # ribbon notch
    solid = union([plate, cam_plate, cam_foot])

    cuts = [cam_win, fpc]
    for lx in LUG_X:
        for s in (1, -1):
            cuts.append(cyl(lx, s * LUG_Y, z0 - 1, z1 + 1, M3 / 2))
    for name in BOARDS:
        for x, y in board_holes(name):
            cuts.append(cyl(x, y, z0 - 1, z1 + 1, M3 / 2))
    # claw-lift mast feet (make_claw.py)
    for x, y in MAST_HOLES:
        cuts.append(cyl(x, y, z0 - 1, z1 + 1, M3 / 2))
    # wire openings: centre (from the base bay), sides (motors, ToF), rear
    cuts.append(slot(-30, 0, -4, 0, z0 - 1, z1 + 1, 9))
    for s in (1, -1):
        cuts.append(slot(-16, s * 31, -8, s * 31, z0 - 1, z1 + 1, 3))
        cuts.append(slot(-36, s * 31, -30, s * 31, z0 - 1, z1 + 1, 3))
        cuts.append(slot(-60, s * 26, -48, s * 26, z0 - 1, z1 + 1, 3))
    return solid - union(cuts)


# ------------------------------------------------------------------ bought parts (preview only)
def bought_parts():
    parts = []
    for s in (1, -1):
        wy = s * WHEEL_Y
        parts.append(cyl_axis([AXLE_X, wy - WHEEL_W / 2, AXLE_Z], [0, 1, 0], WHEEL_R, WHEEL_W))
        parts.append(box(AXLE_X - MOTOR_W / 2, AXLE_X + MOTOR_W / 2, min(s * GAP_CENTRE / 2, s * GEARBOX_Y),
                         max(s * GAP_CENTRE / 2, s * GEARBOX_Y), AXLE_Z - MOTOR_H / 2, AXLE_Z + MOTOR_H / 2))
    bx, by, bz = BATT
    parts.append(box(-bx / 2, bx / 2, -by / 2, by / 2, DECK_Z1, DECK_Z1 + bz))
    parts.append(M.sphere(BALL_D / 2, 32).translate([CASTER_X, 0, BALL_D / 2]))
    for _, sx, sy, yaw in TOF:                      # module boards, 10.7 x 25 mm, standing up
        d, t = frame(yaw)
        c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T
        parts.append(hull([c + t * u + np.array([0, 0, v]) + d * th
                           for u in (-5.35, 5.35) for v in (-12.5, 12.5) for th in (0, 1.6)]))
    parts.append(box(30, 44, -34, 34, 9, 10.6))     # line sensor board
    ztop = WALL_TOP + TOP_T
    for name, (lx, ly, _, _, so) in BOARDS.items():
        z = ztop + so
        parts.append(box(BOARD_X - lx / 2, BOARD_X + lx / 2, -ly / 2, ly / 2, z, z + 1.6))
        for x, y in board_holes(name):
            parts.append(cyl(x, y, ztop, z, 2.75, 6))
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


def main():
    base, deck2, cradle, caster = make_base(), make_deck2(), make_cradle(), make_caster()
    cradle_r = cradle.mirror([0, 1, 0])
    printed = {'base': base, 'electronics_deck': deck2, 'cradle_L': cradle, 'cradle_R': cradle_r, 'caster': caster}
    for k, m in printed.items():
        assert m.status().name == 'NoError' and not m.is_empty(), k

    # fit checks against the bought parts
    bp = bought_parts()
    names = ['wheel L', 'motor L', 'wheel R', 'motor R', '18650 holder', 'caster ball'] + \
            [f'ToF {t[0]}' for t in TOF] + ['line board'] + [f'{n} board' for n in BOARDS for _ in range(5)]
    problems = []
    for pn, pm in printed.items():
        for bn, bm in zip(names, bp):
            if bn == 'caster ball' and pn == 'caster':
                continue
            if bn.startswith('motor') and pn.startswith('cradle'):
                continue
            v = (pm ^ bm).volume()
            if v > 0.5:
                problems.append(f'{pn} overlaps {bn}: {v:.1f} mm3')
    print('fit check:', 'OK' if not problems else '\n  ' + '\n  '.join(problems))

    stl(to_bed(base), OUT / 'base.stl')
    stl(to_bed(deck2), OUT / 'electronics_deck.stl')
    stl(to_bed(cradle), OUT / 'motor_cradle.stl')                 # channel up, nuts on the bed side
    stl(to_bed(caster, flip=True), OUT / 'caster.stl')            # flange down
    stl(union(list(printed.values())), OUT / 'chassis_assembly.stl')

    allp = union(list(printed.values()) + bp)
    lo, hi = np.array(allp.bounding_box()[:3]), np.array(allp.bounding_box()[3:])
    print(f'track {2 * WHEEL_Y:.1f} mm (AXLE_TRACK = {2 * WHEEL_Y / 1000:.4f})')
    print('overall size (no claw) x/y/z mm:', np.round(hi - lo, 1), 'x from', lo[0], 'to', hi[0])
    for k, m in printed.items():
        b = np.array(m.bounding_box())
        print(f'  {k:18s} {np.round(b[3:] - b[:3], 1)} mm  {m.volume() / 1000 * 1.24:.0f} g PLA (solid)')

    render(printed, bp)
    render_parts({'base': to_bed(base), 'electronics deck': to_bed(deck2),
                  'motor cradle (x2)': to_bed(cradle), 'caster': to_bed(caster, flip=True)})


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
        polys, cols = [], []
        for m, col in groups:
            mesh = m.to_mesh()
            v = np.asarray(mesh.vert_properties)[:, :3]
            f = np.asarray(mesh.tri_verts)
            tri = v[f]
            n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
            s = 0.35 + 0.65 * np.clip(n @ light, 0, 1)
            polys.append(tri); cols.append(np.outer(s, col))
        ax.add_collection3d(Poly3DCollection(np.concatenate(polys), facecolors=np.concatenate(cols),
                                             edgecolor='none'))
        ax.set_xlim(-70, 70); ax.set_ylim(-70, 70); ax.set_zlim(0, 140)
        ax.set_box_aspect((1, 1, 1)); ax.view_init(elev, azim); ax.set_axis_off()
        ax.set_title(title)
    fig.subplots_adjust(0, 0, 1, 0.95, 0, 0)
    plt.savefig(OUT / 'chassis_preview.png', dpi=100)


def shade(m, col, light):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    tri = v[np.asarray(mesh.tri_verts)]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    return tri, np.outer(0.35 + 0.65 * np.clip(n @ light, 0, 1), col)


def render_parts(parts):
    """Each printed part as it sits on the print bed."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    light = np.array([0.3, -0.5, 0.8]); light /= np.linalg.norm(light)
    fig = plt.figure(figsize=(14, 10))
    for i, (name, m) in enumerate(parts.items()):
        ax = fig.add_subplot(2, 2, i + 1, projection='3d')
        tri, cols = shade(m, (0.25, 0.45, 0.80), light)
        ax.add_collection3d(Poly3DCollection(tri, facecolors=cols, edgecolor='none'))
        hi = np.array(m.bounding_box()[3:]); r = hi.max() / 2
        c = hi / 2
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
        ax.set_box_aspect((1, 1, 1)); ax.view_init(35, -60); ax.set_axis_off()
        b = np.round(hi, 1)
        ax.set_title(f'{name}  {b[0]:g} x {b[1]:g} x {b[2]:g} mm')
    fig.subplots_adjust(0, 0, 1, 0.96, 0, 0.05)
    plt.savefig(OUT / 'parts_preview.png', dpi=90)


if __name__ == '__main__':
    main()
