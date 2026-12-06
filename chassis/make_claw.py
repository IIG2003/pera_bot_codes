"""Claw and lift for the printed chassis (low-cost build: MG90S lift, 2 x SG90 fingers).

The lift is a parallelogram: two links per side, pivoting on masts at the
front of the electronics deck. The carriage stays level and moves on an arc
from lowered (theta = -45 deg) to raised (+45 deg). At both ends the claw is
where the simulated slider puts it: back bar at x = 45..49 mm, fingers
8..33 mm above the floor when lowered, 105 mm and up when raised.
The MG90S drives the left lower link directly; the other three pivots are M3
bolts.

Same frame as make_chassis.py: x forward, y left, z up, mm.
Run:  python make_claw.py   (after make_chassis.py's dimensions are final)
"""
import math

import numpy as np

from make_chassis import (M, OUT, box, cyl, cyl_axis, hull, union, stl, to_bed, frame,
                          make_base, make_deck2, bought_parts,
                          WALL_TOP, TOP_T, TOF, TOF_Z, TOF_MOD_T, MAST_HOLES, M3)

# ------------------------------------------------------------------ lift geometry
PIV_X, PIV_Z = 29.0, 88.0          # lower mast pivot (= lift servo shaft)
LINK_H = 12.0                      # upper pivots this far above the lower ones
THETA_D, THETA_U = -45.0, 45.0     # link angle lowered / raised
BAR_LOW = (47.0, 21.0)             # bar centre when lowered (front face x = 49)
RAISE = 97.0                       # bar travel: fingers from 8 mm up to 105 mm above the floor
LINK_L = RAISE / (math.sin(math.radians(THETA_U)) - math.sin(math.radians(THETA_D)))
C_OFF = (PIV_X + LINK_L * math.cos(math.radians(THETA_D)) - BAR_LOW[0],
         PIV_Z + LINK_L * math.sin(math.radians(THETA_D)) - BAR_LOW[1])   # carriage pivot rel. bar

MAST_Y = (51.0, 54.0)              # mast plate (inner, outer face); 16 mm out from v1 so the camera fits between
FRAME_Y = (58.0, 61.0)             # carriage side frames
LINK_Y = (61.5, 64.5)              # links, outside the frames
LINK_W = 7.0

# servos (MG90S and SG90 share the body size)
SV_L, SV_W, SV_H = 22.8, 12.2, 22.7    # body length, width, height (bottom to shaft face)
SV_SHAFT = 5.9                         # shaft centre from the body end
SV_TAB_HOLES = 27.8
SV_TAB_TOP = 4.3                       # shaft face to the top of the mounting tabs

# claw (carriage frame: origin at the bar centre)
HINGE = (10.0, 31.0)               # finger pivots (servo shafts)
FINGER_LEN, FINGER_T = 56.0, 4.0
FINGER_Z = (-13.0, 12.0)
HOOK = 16.0                        # hook length, inward from the finger's inner face
SERVO_FACE_Z = 32.0                # finger-servo shaft face (above a 50 mm piece when lowered)
FINGER_OPEN, FINGER_CLOSED = math.radians(40), math.radians(-3.4)   # config: 0.70 / -0.06 rad


def bar_pos(theta):
    t = math.radians(theta)
    return np.array([PIV_X + LINK_L * math.cos(t) - C_OFF[0], PIV_Z + LINK_L * math.sin(t) - C_OFF[1]])


def at(m, r):
    return m.translate([float(r[0]), 0.0, float(r[1])])


# ------------------------------------------------------------------ carriage
def make_carriage():
    """Carriage in its own frame (bar centre at the origin)."""
    hx, hy = HINGE
    body_y = (hy + SV_SHAFT - SV_L, hy + SV_SHAFT)          # finger servo lies along y, inward
    tab_y = sum(body_y) / 2
    pz = SERVO_FACE_Z + SV_TAB_TOP                          # top of the servo plate
    parts = [box(-2, 2, -hy, hy, -11, 11)]                  # back bar
    cuts = []
    for s in (1, -1):
        def Y(a, b):
            return (min(s * a, s * b), max(s * a, s * b))
        parts.append(box(-2, 2, *Y(25, FRAME_Y[1]), 11, pz))                       # web
        parts.append(box(1, 19, *Y(9, FRAME_Y[0]), pz - 3, pz))                     # servo plate
        parts.append(box(-2, C_OFF[0] + 5.5, *Y(*FRAME_Y), C_OFF[1] - 5, pz))      # side frame
        cuts.append(box(hx - SV_W / 2 - 0.3, hx + SV_W / 2 + 0.3, *Y(body_y[0] - 0.3, body_y[1] + 0.3), pz - 5, pz + 1))
        for dy in (-SV_TAB_HOLES / 2, SV_TAB_HOLES / 2):
            cuts.append(cyl(hx, s * (tab_y + dy), pz - 5, pz + 1, 1.0, 16))
        for dz in (0, LINK_H):
            cuts.append(cyl_axis([C_OFF[0], s * (FRAME_Y[0] - 1) if s > 0 else -FRAME_Y[1] - 1, C_OFF[1] + dz],
                                 [0, 1, 0], M3 / 2 - 0.1, 6, 24))
    return union(parts) - union(cuts)


def make_finger(side=1):
    """Finger in its own frame: hinge at the origin, pointing +x, closed."""
    zb, zt = FINGER_Z
    horn_z = SERVO_FACE_Z - 5.5                    # horn face below the servo
    plate = box(0, FINGER_LEN, -FINGER_T / 2, FINGER_T / 2, zb, zt)
    hook = box(FINGER_LEN - 4, FINGER_LEN, -FINGER_T / 2 - HOOK, FINGER_T / 2, zb, zt)
    root = cyl(0, 0, zb, horn_z, 5.0)
    horn_block = hull([[x, y, z] for x in (0, 16) for y in (-3.5, 3.5) for z in (zt, horn_z)])
    cuts = [cyl(0, 0, zb - 1, horn_z + 1, 2.75)]                     # centre screw access
    cuts += [cyl(x, 0, horn_z - 8, horn_z + 1, 0.75, 12) for x in (7, 10, 13)]   # horn screws
    f = union([plate, hook, root, horn_block]) - union(cuts)
    return f if side > 0 else f.mirror([0, 1, 0])


def finger_world(side, phi, r):
    f = make_finger(side).rotate([0, 0, side * math.degrees(phi)])
    return at(f.translate([HINGE[0], side * HINGE[1], 0]), r)


# ------------------------------------------------------------------ links, masts, spacers
def make_link(servo=False):
    """Link lying along +x from its first pivot, thickness along +y."""
    r = LINK_W / 2
    t = LINK_Y[1] - LINK_Y[0]
    a = cyl_axis([0, 0, 0], [0, 1, 0], r, t, 32)
    b = cyl_axis([LINK_L, 0, 0], [0, 1, 0], r, t, 32)
    link = M.batch_hull([a, b])
    cuts = [cyl_axis([LINK_L, -1, 0], [0, 1, 0], M3 / 2, t + 2, 24)]
    if servo:
        cuts.append(cyl_axis([0, -1, 0], [0, 1, 0], 2.75, t + 2, 24))   # horn centre screw
        cuts += [cyl_axis([x, -1, 0], [0, 1, 0], 0.75, t + 2, 12) for x in (7, 10, 13)]
    else:
        cuts.append(cyl_axis([0, -1, 0], [0, 1, 0], M3 / 2, t + 2, 24))
    return link - union(cuts)


def link_world(link, side, theta, upper):
    m = link if side > 0 else link.mirror([0, 1, 0])
    m = m.rotate([0, -theta, 0])
    y = LINK_Y[0] if side > 0 else -LINK_Y[0]
    return m.translate([PIV_X, y, PIV_Z + (LINK_H if upper else 0)])


def make_mast(side=1):
    z0 = WALL_TOP + TOP_T
    plate = hull([(x, y, z) for x, z in ((17, z0), (44, z0), (50.5, 75), (50.5, PIV_Z + LINK_H + 5),
                                        (17, PIV_Z + LINK_H + 5)) for y in MAST_Y])
    fy_rear = MAST_Y[0] - 13                                 # y = 38.0 (rear bolt at y = 42.5)
    fy_front = MAST_Y[0] - 10 if side > 0 else fy_rear       # notch mast L front to y = 41.0 for camera_pivot nut room
    flange = union([box(17, 29, fy_rear, MAST_Y[1], z0, z0 + 3),
                    box(28.5, 44, fy_front, MAST_Y[1], z0, z0 + 3)])
    gussets = [hull([(x, y, z) for x in (gx, gx + 3) for y, z in ((MAST_Y[0], z0 + 3), (MAST_Y[0], z0 + 17), (fy, z0 + 3))])
               for gx, fy in ((17, fy_rear), (30, fy_front))]
    cuts = [cyl(x, abs(y), z0 - 1, z0 + 4, M3 / 2) for x, y in MAST_HOLES if y > 0]
    cuts.append(cyl_axis([PIV_X, MAST_Y[0] - 1, PIV_Z + LINK_H], [0, 1, 0], M3 / 2, 5, 24))
    if side > 0:      # lift servo pokes through, tabs on the inner face
        x0 = PIV_X - SV_SHAFT
        cuts.append(box(x0 - 0.3, x0 + SV_L + 0.3, MAST_Y[0] - 1, MAST_Y[1] + 1,
                        PIV_Z - SV_W / 2 - 0.3, PIV_Z + SV_W / 2 + 0.3))
        xc = x0 + SV_L / 2
        cuts += [cyl_axis([xc + d, MAST_Y[0] - 1, PIV_Z], [0, 1, 0], 1.0, 5, 16) for d in (-SV_TAB_HOLES / 2, SV_TAB_HOLES / 2)]
    else:
        cuts.append(cyl_axis([PIV_X, MAST_Y[0] - 1, PIV_Z], [0, 1, 0], M3 / 2, 5, 24))
    m = union([plate, flange] + gussets) - union(cuts)
    return m if side > 0 else m.mirror([0, 1, 0])


def make_spacer():
    length = LINK_Y[0] - MAST_Y[1]
    return cyl(0, 0, 0, length, 3.5) - cyl(0, 0, -1, length + 1, M3 / 2)


# ------------------------------------------------------------------ bought parts
SPLINE_H = 3.7                         # MG90S output spline above the shaft face
HORN_HUB = (3.5, 4.2)                  # single-arm horn: hub radius, hub height (spline to link face)
HORN_ARM = (15.0, 1.6)                 # arm length (screw holes at 7 / 10 / 13 mm), arm thickness


def lift_servo():
    """MG90S on the left mast: body through the mast, tabs on the inner face, output spline towards the link."""
    x0 = PIV_X - SV_SHAFT
    top = MAST_Y[0] + SV_TAB_TOP                                     # shaft face
    body = box(x0, x0 + SV_L, top - SV_H, top, PIV_Z - SV_W / 2, PIV_Z + SV_W / 2)
    xc, ext = x0 + SV_L / 2, (32.2 - SV_L) / 2
    tabs = box(x0 - ext, x0 + SV_L + ext, MAST_Y[0] - 2.5, MAST_Y[0], PIV_Z - SV_W / 2, PIV_Z + SV_W / 2)
    spline = cyl_axis([PIV_X, top, PIV_Z], [0, 1, 0], 2.4, SPLINE_H, 24)
    return union([body, tabs, spline])


def lift_horn_screws():
    """[(label, solid)] in the servo link's frame: the centre screw goes through the link's 5.5 mm access hole
    into the spline; 2 small screws go from the horn side through the horn arm and self-tap into the link's
    1.5 mm pilot holes (put them in before pushing the horn onto the spline). All from the MG90S bag."""
    from fasteners import screw
    length, t_arm = HORN_ARM
    out = [('M2 x 5 mm horn centre screw (servo bag)', screw((0, 0, 0), (0, -1, 0), 'M2', 5))]
    out += [('M2 x 5 mm self-tapping horn screw (servo bag)', screw((x, -t_arm, 0), (0, 1, 0), 'M2', 5)) for x in (7, 13)]
    return out


def lift_horn():
    """Single-arm servo horn in the servo link's own frame (pivot at the origin, link along +x, link inner
    face at y = 0): hub on the spline, arm under the link's three horn-screw holes. Turns with the link."""
    r, h = HORN_HUB
    length, t = HORN_ARM
    hub = cyl_axis([0, -h, 0], [0, 1, 0], r, h, 32) - cyl_axis([0, -h - 1, 0], [0, 1, 0], 2.45, h + 2, 24)
    arm = M.batch_hull([cyl_axis([0, -t, 0], [0, 1, 0], r, t, 32), cyl_axis([length, -t, 0], [0, 1, 0], 2.0, t, 24)])
    holes = [cyl_axis([x, -t - 1, 0], [0, 1, 0], 1.1, t + 2, 12) for x in (7, 10, 13)]   # M2 clearance
    return union([hub, arm]) - union(holes + [cyl_axis([0, -t - 1, 0], [0, 1, 0], 1.1, t + 2, 16)])


def finger_servos(r):
    hx, hy = HINGE
    out = []
    for s in (1, -1):
        y0, y1 = sorted((s * (hy + SV_SHAFT), s * (hy + SV_SHAFT - SV_L)))
        out.append(at(box(hx - SV_W / 2, hx + SV_W / 2, y0, y1, SERVO_FACE_Z, SERVO_FACE_Z + SV_H), r))
    return out


def static_scene(layout='C'):
    """Everything that doesn't move with the lift, with names."""
    scene = list(bought_parts())
    from layouts import layout_parts
    scene += [(n, m) for n, m, _ in layout_parts(layout)]
    from make_camera import make_tower, make_pivot, tilt_servo, camera_swept
    scene.append(('camera tower', make_tower()))
    scene.append(('camera pivot', make_pivot()))
    scene.append(('camera tilt servo', tilt_servo()))
    scene.append(('camera (any tilt)', camera_swept()))
    scene.append(('base', make_base(layout)))
    scene.append(('electronics deck', make_deck2(layout)))
    scene.append(('mast L', make_mast(1)))
    scene.append(('mast R', make_mast(-1)))
    scene.append(('lift servo', lift_servo()))
    return scene


def moving_scene(theta, phi=FINGER_CLOSED):
    r = bar_pos(theta)
    link, slink = make_link(), make_link(servo=True)
    parts = [('carriage', at(make_carriage(), r)),
             ('finger L', finger_world(1, phi, r)), ('finger R', finger_world(-1, phi, r))]
    fs = finger_servos(r)
    parts += [('finger servo L', fs[0]), ('finger servo R', fs[1])]
    for s in (1, -1):
        for up in (False, True):
            parts.append((f'link {"L" if s > 0 else "R"}{" upper" if up else " lower"}',
                          link_world(slink if (s > 0 and not up) else link, s, theta, up)))
    return parts


def check():
    scene = static_scene()
    worst = {}
    lo, hi = np.full(3, 1e9), np.full(3, -1e9)
    for theta in np.arange(THETA_D, THETA_U + 0.1, 5.0):
        for mn, mm in moving_scene(theta):
            b = np.array(mm.bounding_box())
            lo, hi = np.minimum(lo, b[:3]), np.maximum(hi, b[3:])
            for sn, sm in scene:
                v = (mm ^ sm).volume()
                if v > 0.5:
                    k = (mn, sn)
                    worst[k] = max(worst.get(k, (0, 0)), (v, theta))
    print('lift sweep -45..+45 deg:', 'no collisions' if not worst else '')
    for (mn, sn), (v, th) in sorted(worst.items()):
        print(f'  {mn} hits {sn}: {v:.1f} mm3 at {th:+.0f} deg')
    print('  swept volume x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f' % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))

    # lowered, with a 50 mm cube in the claw: fingers open must clear it
    r = bar_pos(THETA_D)
    piece = box(r[0] + 2, r[0] + 52, -25, 25, 0, 50)
    for phi, label in ((FINGER_OPEN, 'open'), (0.0, 'straight')):
        hits = [(n, (m ^ piece).volume()) for n, m in moving_scene(THETA_D, phi)]
        hits = [f'{n} {v:.0f} mm3' for n, v in hits if v > 0.5]
        print(f'  fingers {label} vs 50 mm piece:', ', '.join(hits) or 'clear')
    for theta in (THETA_D, THETA_U):
        r = bar_pos(theta)
        f = finger_world(1, 0, r)
        b = f.bounding_box()
        print(f'  theta {theta:+.0f}: bar centre x {r[0]:.1f} z {r[1]:.1f}, fingers z {b[2]:.1f}..{b[5]:.1f}')


def main():
    print(f'link length {LINK_L:.1f} mm, carriage pivot offset {C_OFF[0]:.1f}, {C_OFF[1]:.1f}')
    carriage, link, slink = make_carriage(), make_link(), make_link(servo=True)
    parts = {
        'claw_carriage': to_bed(carriage, flip=True),                 # servo plates on the bed
        'claw_finger_left': to_bed(make_finger(1)),
        'claw_finger_right': to_bed(make_finger(-1)),
        'lift_link': to_bed(link.rotate([90, 0, 0])),
        'lift_link_servo': to_bed(slink.rotate([90, 0, 0])),
        'lift_mast_left': to_bed(make_mast(1).rotate([-90, 0, 0])),
        'lift_mast_right': to_bed(make_mast(-1).rotate([90, 0, 0])),
        'lift_spacer': to_bed(make_spacer()),
    }
    for k, m in parts.items():
        assert m.status().name == 'NoError' and not m.is_empty(), k
        b = np.array(m.bounding_box())          # STLs: chassis_optimized/make_optimized.py (one printable set)
        print(f'  {k:20s} {np.round(b[3:] - b[:3], 1)} mm  {m.volume() / 1000 * 1.24:.1f} g')
    check()
    render()


def render():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    light = np.array([0.3, -0.5, 0.8]); light /= np.linalg.norm(light)
    printed = {'base', 'electronics deck', 'mast L', 'mast R', 'camera tower', 'camera pivot'}
    stat = static_scene()
    fig = plt.figure(figsize=(15, 7.5))
    for i, (theta, phi, title) in enumerate(((THETA_D, FINGER_OPEN, 'lowered, fingers open'),
                                             (THETA_U, FINGER_CLOSED, 'raised (stowed)'))):
        ax = fig.add_subplot(1, 2, i + 1, projection='3d')
        polys, cols = [], []
        items = [(m, (0.25, 0.45, 0.80) if n in printed else (0.62, 0.62, 0.62)) for n, m in stat
                 if not n.endswith('board + parts') and n != 'camera (any tilt)']
        from make_camera import camera_at, TILT_LINE
        items += [(m, (0.95, 0.55, 0.15) if n == 'cradle' else (0.62, 0.62, 0.62)) for n, m in camera_at(TILT_LINE)]
        items += [(m, (0.95, 0.55, 0.15) if 'servo' not in n else (0.62, 0.62, 0.62))
                  for n, m in moving_scene(theta, phi)]
        if theta == THETA_D:
            r = bar_pos(theta)
            items.append((box(r[0] + 2, r[0] + 52, -25, 25, 0, 50), (0.2, 0.35, 0.9)))
        for m, col in items:
            mesh = m.to_mesh()
            v = np.asarray(mesh.vert_properties)[:, :3]
            tri = v[np.asarray(mesh.tri_verts)]
            n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
            polys.append(tri); cols.append(np.outer(0.35 + 0.65 * np.clip(n @ light, 0, 1), col))
        ax.add_collection3d(Poly3DCollection(np.concatenate(polys), facecolors=np.concatenate(cols), edgecolor='none'))
        ax.set_xlim(-60, 120); ax.set_ylim(-90, 90); ax.set_zlim(0, 180)
        ax.set_box_aspect((1, 1, 1)); ax.view_init(18, -50); ax.set_axis_off(); ax.set_title(title)
    fig.subplots_adjust(0, 0, 1, 0.95, 0, 0)
    plt.savefig(OUT / 'claw_preview.png', dpi=100)


if __name__ == '__main__':
    main()
