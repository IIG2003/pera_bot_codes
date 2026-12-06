"""Tilting camera: the whole ESP32-CAM (OV3660) turns on an SG90 tilt servo.

The camera ribbon on the ESP32-CAM is short, so the board moves with the
camera. The board has no screw holes. Like the Mini Pan-Tilt ESP32-CAM case
(printables 459191, CC BY-SA 4.0), it sits in a two-piece case with rounded
corners that snaps together without screws: the board drops into the back shell
from the front, and the front shell clips over it with four latch fingers that
hook into a groove along both long sides of the back shell. Lever a finger out
with a fingernail to open it. The back shell's right wall screws to the SG90
horn and its left wall carries the pivot pin. The header pins point out of the
open lower half of the back, so the wires (Dupont or soldered) leave backwards
over the deck.

  camera_pocket.stl  back shell: tray for the ESP32-CAM, horn plate, pivot pin, snap groove
  camera_cover.stl   front shell: lens opening, flash window, vents, 4 snap fingers
  camera_tower.stl   bolts to the deck (2 x M3), holds the SG90 on its tabs
  camera_preview.png mount, tilt range and the floor the camera sees

Tilt is measured down from horizontal: 0 = straight ahead, 90 = straight down.
Use a standard 180 deg SG90 (a continuous-rotation one can't hold an angle).
Same frame as make_chassis.py: x forward, y left, z up, mm.
Run:  python make_camera.py   (after make_chassis.py and make_claw.py)
"""
import functools
import math

import numpy as np

from make_chassis import (M, OUT, box, cyl, cyl_axis, hull, union, stl, nut_trap, to_bed,
                          WALL_TOP, TOP_T, M3, M2_TAP, CAM_AXIS_X as AX, CAM_AXIS_Z as AZ, CAM_Y,
                          CAM_TOWER_HOLES, CAM_PIVOT_HOLES)
from make_claw import SV_L, SV_W, SV_H, SV_SHAFT, SV_TAB_HOLES, SV_TAB_TOP

# ------------------------------------------------------------------ dimensions
TILT_MIN, TILT_MAX = 0.0, 85.0     # mechanical range checked for collisions (deg down)
TILT_FAR = math.degrees(0.6)       # 34.4 deg: same view as the simulated camera
TILT_LINE = 50.0                   # floor view for line following (steeper and the deck edge gets in the way)
HFOV = 1.0                         # rad, horizontal (as in the sim; OV3660 stock lens about the same)
ASPECT = 4 / 3

# ESP32-CAM (AI-Thinker form factor), in the cradle frame: tilt axis at the
# origin, camera looking +X, Z up at tilt 0. The board lies sideways: its long
# side runs along Y with the antenna end towards the servo (-Y), so the pocket
# is only 32 mm tall and stays clear of the raised claw as it tilts.
ESP_L, ESP_W, ESP_T = 40.5, 27.0, 1.0
LENS_LX = 30.0                     # camera centre from the flash end of the board
LENS = (10.5, 0.0)                 # lens tip (X) and centre height (Z) in the cradle frame
LENS_Y = CAM_Y + ESP_L / 2 - LENS_LX
ROWS_Z = (-22.86 / 2, 22.86 / 2)   # header rows
PIN_Y = [CAM_Y + ESP_L / 2 - (2.77 + k * 2.54) for k in range(8)]

GAP = 0.3                          # board to pocket
END_T = 4.0                        # right end wall (horn plate)
END_T_L = 3.2                      # left end wall (coaxial pivot pin)
SIDE_T = 2.0
Y_IN = (CAM_Y - ESP_L / 2 - GAP, CAM_Y + ESP_L / 2 + GAP)
Y_OUT = (Y_IN[0] - END_T, Y_IN[1] + END_T_L)
Z_IN = ESP_W / 2 + GAP
Z_OUT = Z_IN + SIDE_T
BACK_X = (-6.0, -4.0)              # back plate, behind the ESP32-S shield only
COVER_X = (4.5, 6.3)
CASE_R = 2.0                       # rounded case corners (edges along the camera axis)
SNAP_X = (1.2, 2.4)                # snap groove in the back shell's long sides (through, prints as a slot)
SNAP_D = 0.6                       # groove depth = finger hook depth
FINGER_T = 1.2                     # latch finger thickness, outside the back shell
FINGER_W = 8.0                     # finger width along the board
FINGER_DY = (-10.0, 10.0)          # finger centres from the board centre
COVER_CHAMFER = 2.0                # 45 deg chamfer on the front shell's long front edges, +y end
HORN_H = 4.0                       # SG90 shaft face to the top of the horn arm
HORN_ARM = 15.0
SHAFT_Y = Y_OUT[0] - HORN_H        # SG90 shaft face (shaft points +y, to the robot centre)

TAB_T = 2.5                        # SG90 mounting tab thickness
MOUNT_T = 3.5                      # tower plate
TAB_Y1 = SHAFT_Y - SV_TAB_TOP
MOUNT_Y = (TAB_Y1 - TAB_T - MOUNT_T, TAB_Y1 - TAB_T)
SV_Z = (AZ - SV_SHAFT, AZ - SV_SHAFT + SV_L)    # servo body standing up, shaft at its lower end
FOOT = (15.0, 43.5, MOUNT_Y[0], -20.0, 5.0)     # x0, x1, y0, y1, thickness (wide for comfy M3 nut traps)
PIVOT_GAP = 0.45                                # running clearance between pocket left face and pivot support
PIVOT_T = 2.8                                   # left pivot support upright plate thickness
PIVOT_Y = (Y_OUT[1] + PIVOT_GAP, Y_OUT[1] + PIVOT_GAP + PIVOT_T)
PIVOT_PIN_R, PIVOT_BORE_R = 3.0, 3.25           # 6.0 mm printed trunnion pin in 6.5 mm bore
PIVOT_FOOT = (15.0, 43.5, PIVOT_Y[0], 40.7, 5.0)


# ------------------------------------------------------------------ ESP32-CAM model (cradle frame)
def esp_model():
    """{part: solid}: PCB, camera, SD holder, ESP32-S shield, headers and pins."""
    def b(lx0, lx1, ly0, ly1, X0, X1):          # board-local x (0 = flash end) / y -> cradle frame
        return box(X0, X1, CAM_Y + ESP_L / 2 - lx1, CAM_Y + ESP_L / 2 - lx0, ly0 - ESP_W / 2, ly1 - ESP_W / 2)
    pcb = b(0, ESP_L, 0, ESP_W, -ESP_T / 2, ESP_T / 2)
    f = ESP_T / 2
    metal = [b(24, 39, 6.5, 20.5, f, f + 2.0),                 # microSD holder (front)
             b(16, 33, 4.5, 22.5, -f - 3.2, -f)]               # ESP32-S shield (back)
    chips = [b(15, 18.5, 7, 20, f, f + 1.5),                   # camera FPC connector
             b(3, 6, 20, 23, f, f + 1.0),                      # flash LED
             b(33, 40.5, 4.5, 22.5, -f - 0.8, -f),             # antenna end of the module
             b(4, 14, 6, 21, -f - 1.5, -f)]                    # PSRAM, regulator, reset (back)
    cam = union([box(f + 2.0, f + 7.0, LENS_Y - 4.25, LENS_Y + 4.25, -4.25, 4.25),
                 cyl_axis([f + 7.0, LENS_Y, 0], [1, 0, 0], 3.9, LENS[0] - f - 7.0)])
    black, gold = [], []
    for z in ROWS_Z:
        black.append(box(-f - 2.5, -f, PIN_Y[-1] - 1.27, PIN_Y[0] + 1.27, z - 1.27, z + 1.27))
        gold += [box(-f - 8.5, f + 1.5, y - 0.32, y + 0.32, z - 0.32, z + 0.32) for y in PIN_Y]
    return {'pcb': pcb, 'camera': cam, 'metal': union(metal), 'chips': union(chips),
            'headers': union(black), 'pins': union(gold)}


def esp_cables():
    """Dupont housings on the header pins (for the swept-volume check)."""
    f = ESP_T / 2
    return union([box(-f - 2.5 - 14.0, -f - 2.5, PIN_Y[-1] - 1.3, PIN_Y[0] + 1.3, z - 1.3, z + 1.3) for z in ROWS_Z])


# ------------------------------------------------------------------ printed parts (cradle frame)
def rbox_x(x0, x1, y0, y1, z0, z1, r):
    """Box with its four edges along X rounded (case outline seen from the front)."""
    return M.batch_hull([cyl_axis([x0, y, z], [1, 0, 0], r, x1 - x0, 24)
                         for y in (y0 + r, y1 - r) for z in (z0 + r, z1 - r)])


def make_pocket():
    """Back shell (cradle frame)."""
    shell = rbox_x(BACK_X[0], COVER_X[0], Y_OUT[0], Y_OUT[1], -Z_OUT, Z_OUT, CASE_R)
    shell = shell - box(BACK_X[0] - 1, COVER_X[0] + 1, Y_IN[0], Y_IN[1], -Z_IN, Z_IN)     # board well
    left_low = box(BACK_X[0] - 1, -3.0, Y_IN[1] - 0.01, Y_OUT[1] + 1, -Z_OUT - 1, Z_OUT + 1)
    shell = shell - left_low                                                            # left wall starts at x = -3
    back = box(BACK_X[0], BACK_X[1], Y_IN[0], min(PIN_Y) - 3.0, -Z_IN, Z_IN)          # behind the ESP32-S shield, clear of pins
    ledge = box(-2.0, -ESP_T / 2, PIN_Y[0] + 1.5, Y_IN[1], -9, 9)                    # holds the board's left end
    lug = M.batch_hull([cyl_axis([0, Y_OUT[0], 0], [0, 1, 0], 5.5, END_T),
                        cyl_axis([-HORN_ARM, Y_OUT[0], 0], [0, 1, 0], 3.5, END_T)])
    lug = lug - box(COVER_X[0], 10, Y_OUT[0] - 1, Y_IN[0] + 1, -Z_OUT, Z_OUT)          # flush with front cover face
    pivot_pin = cyl_axis([0, Y_OUT[1], 0], [0, 1, 0], PIVOT_PIN_R, PIVOT_Y[1] - Y_OUT[1], 32)
    pivot_collar = cyl_axis([0, Y_OUT[1], 0], [0, 1, 0], 4.2, PIVOT_GAP - 0.05, 32)
    cuts = [cyl_axis([-r, Y_OUT[0] - 1, 0], [0, 1, 0], 0.75, END_T + 2, 12) for r in (7, 10, 13)]   # horn screws
    cuts += [box(SNAP_X[0], SNAP_X[1], Y_OUT[0] - 1, Y_OUT[1] + 1, s * Z_OUT - SNAP_D, s * Z_OUT + 1) if s > 0 else
             box(SNAP_X[0], SNAP_X[1], Y_OUT[0] - 1, Y_OUT[1] + 1, -Z_OUT - 1, -Z_OUT + SNAP_D) for s in (1, -1)]
    return union([shell, back, ledge, lug, pivot_pin, pivot_collar]) - union(cuts)


def make_cover():
    """Front shell (cradle frame): snaps over the back shell, no screws."""
    plate = rbox_x(COVER_X[0], COVER_X[1], Y_OUT[0], Y_OUT[1], -Z_OUT, Z_OUT, CASE_R)
    y0, y1 = CAM_Y - ESP_L / 2, CAM_Y + ESP_L / 2
    ribs = [box(ESP_T / 2, COVER_X[0], y0 + GAP, y0 + 1.4, -12, 12),          # clamp the antenna-end strip
            box(ESP_T / 2, COVER_X[0], y1 - 1.4, y1 - GAP, -9, 9)]            # and the flash-end strip
    fingers = []
    for dy in FINGER_DY:
        yc = CAM_Y + dy
        for s in (1, -1):
            zo = s * Z_OUT
            arm = box(SNAP_X[0] - 0.3, COVER_X[1], yc - FINGER_W / 2, yc + FINGER_W / 2,
                      *sorted((zo, zo + s * FINGER_T)))
            hook = hull([(x, y, z) for y in (yc - FINGER_W / 2, yc + FINGER_W / 2)
                         for x, z in ((SNAP_X[0] + 0.1, zo), (SNAP_X[1] - 0.1, zo), (SNAP_X[0] + 0.1, zo - s * (SNAP_D - 0.1)),
                                      (SNAP_X[1] - 0.5, zo - s * (SNAP_D - 0.1)))])   # ramped on the back side, flat to latch
            fingers += [arm, hook]
    lens = rbox_x(COVER_X[0] - 1, COVER_X[1] + 1, LENS_Y - 5.0, LENS_Y + 5.0, -5.0, 5.0, 1.5)   # 10 mm camera opening
    flash = cyl_axis([COVER_X[0] - 1, y1 - 4.5, 8.0], [1, 0, 0], 2.2, 4, 24)          # flash LED window
    vents = [rbox_x(COVER_X[0] - 1, COVER_X[1] + 1, LENS_Y + 8.5, y1 - 8.0, z - 0.8, z + 0.8, 0.79)
             for z in (-9.0, -4.5, 0.0, 4.5, 9.0)]                                    # air slots between lens and flash
    c = COVER_CHAMFER                     # front long edges past the last finger (+y end): clears the grip servo
    yc0 = CAM_Y + FINGER_DY[1] + FINGER_W / 2 + 0.5                  # when the arm is fully down and the camera tilted
    chamfers = [hull([(x, y, s * z) for y in (yc0, Y_OUT[1] + 1)
                      for x, z in ((COVER_X[1] - c - 1, Z_OUT + 1), (COVER_X[1] + 1, Z_OUT + 1), (COVER_X[1] + 1, Z_OUT - c - 1))])
                for s in (1, -1)]
    zf = Z_OUT + FINGER_T                     # 1 mm chamfer on the fingers' outer front corners: at 20 deg tilt the
    chamfers += [hull([(x, y, s * z) for y in (Y_OUT[0] - 1, Y_OUT[1] + 1)          # lower ones grazed the deck by 0.13 mm
                       for x, z in ((COVER_X[1] - 2.0, zf + 1), (COVER_X[1] + 1, zf + 1), (COVER_X[1] + 1, zf - 2.0))])
                 for s in (1, -1)]
    return union([plate] + ribs + fingers) - union([lens, flash] + vents + chamfers)


def make_tower():
    """Tower in robot coordinates: foot on the deck, plate carrying the servo tabs."""
    z0 = WALL_TOP + TOP_T
    zc = sum(SV_Z) / 2
    y0, y1 = MOUNT_Y
    fx0, fx1, fy0, fy1, ft = FOOT
    zt = zc + SV_TAB_HOLES / 2 + 5.2
    plate = hull([(x, y, z) for x, z in ((AX - 9.5, z0), (AX + 9.5, z0), (AX + 9.5, zt - 9), (AX + 4.5, zt), (AX - 9.5, zt))
                  for y in (y0, y1)])
    foot = box(fx0, fx1, fy0, fy1, z0, z0 + ft)
    gussets = [hull([(x, y, z) for x in (gx, gx + 3) for y, z in ((y1, z0 + ft), (y1, z0 + 12), (fy1 - 1, z0 + ft))])
               for gx in (AX - 9.5, AX + 6.5)]
    cuts = [box(AX - SV_W / 2 - 0.3, AX + SV_W / 2 + 0.3, y0 - 1, y1 + 1, SV_Z[0] - 0.3, SV_Z[1] + 0.3)]
    cuts += [cyl_axis([AX, y0 - 1, zc + dz], [0, 1, 0], 0.9, MOUNT_T + 2, 16)
             for dz in (-SV_TAB_HOLES / 2, SV_TAB_HOLES / 2)]
    for x, y in CAM_TOWER_HOLES:
        cuts.append(cyl(x, y, z0 - 1, z0 + ft + 1, M3 / 2))
        cuts.append(nut_trap(x, y, z0 + ft - 2.6, 3))             # nut on top, bolt from under the deck
    return union([plate, foot] + gussets) - union(cuts)


def make_pivot():
    """Left-side coaxial pivot support in robot coordinates: bolts to deck, captures pocket pin."""
    z0 = WALL_TOP + TOP_T
    y0, y1 = PIVOT_Y
    fx0, fx1, fy0, fy1, ft = PIVOT_FOOT
    plate = M.batch_hull([
        box(AX - 9.5, AX + 9.5, y0, y1, z0, z0 + ft),
        cyl_axis([AX, y0, AZ], [0, 1, 0], 6.2, y1 - y0, 32),
    ])
    # Stepped foot: y = 29.2..37.7 behind x=29 (clears mast L rear flange at 38.0),
    # and y = 29.2..40.7 ahead of x=29 (fits into mast L front notch at 41.0 for comfy nut clearance)
    foot = union([box(fx0, 29.2, fy0, 37.7, z0, z0 + ft),
                  box(29.0, fx1, fy0, fy1, z0, z0 + ft)])
    gussets = [hull([(x, y, z) for x in (gx, gx + 3) for y, z in ((y1, z0 + ft), (y1, z0 + 12), (gy, z0 + ft))])
               for gx, gy in ((AX - 9.5, 37.2), (AX + 6.5, fy1 - 0.5))]
    cuts = [cyl_axis([AX, y0 - 1, AZ], [0, 1, 0], PIVOT_BORE_R, y1 - y0 + 2, 32)]
    for x, y in CAM_PIVOT_HOLES:
        cuts.append(cyl(x, y, z0 - 1, z0 + ft + 1, M3 / 2))
        cuts.append(nut_trap(x, y, z0 + ft - 2.6, 3))             # nut on top, bolt from under the deck
    return union([plate, foot] + gussets) - union(cuts)


# ------------------------------------------------------------------ bought parts
def tilt_servo():
    body = box(AX - SV_W / 2, AX + SV_W / 2, SHAFT_Y - SV_H, SHAFT_Y, *SV_Z)
    tabs = box(AX - SV_W / 2, AX + SV_W / 2, TAB_Y1 - TAB_T, TAB_Y1,
               SV_Z[0] - (32.2 - SV_L) / 2, SV_Z[1] + (32.2 - SV_L) / 2)
    return union([body, tabs])


def horn():
    return M.batch_hull([cyl_axis([0, SHAFT_Y, 0], [0, 1, 0], 3.6, HORN_H),
                         cyl_axis([-HORN_ARM + 1, Y_OUT[0] - 1.6, 0], [0, 1, 0], 2.4, 1.6)])


def pose(m, tilt):
    return m.rotate([0, tilt, 0]).translate([AX, 0, AZ])


ESP_COL = {'pcb': '#1d1d1d', 'camera': '#0d0d0d', 'metal': '#c8ccd2', 'chips': '#3a3a3a',
           'headers': '#2b2b2b', 'pins': '#d9b44a'}


def tilt_parts():
    """[(name, solid in cradle frame, colour)]: everything that turns with the servo."""
    out = [('camera pocket', make_pocket(), '#e05a2a'), ('camera cover', make_cover(), '#f39a5c'),
           ('tilt servo horn', horn(), '#f2f2f2')]
    out += [(f'ESP32-CAM ({k})', m, ESP_COL[k]) for k, m in esp_model().items()]
    return out


def camera_at(tilt, cables=False):
    parts = [(n, pose(m, tilt)) for n, m, _ in tilt_parts()]
    if cables:
        parts.append(('ESP32-CAM cables', pose(esp_cables(), tilt)))
    return parts


@functools.lru_cache(maxsize=None)
def camera_swept():
    return union([m for t in np.arange(TILT_MIN, TILT_MAX + 0.1, 5.0) for _, m in camera_at(t, cables=True)])


def camera_fasteners(kit):
    """Tower bolts, left pivot support bolts and servo tab screws (static)."""
    from fasteners import screw, nut
    z0 = WALL_TOP + TOP_T
    for x, y in CAM_TOWER_HOLES:
        kit.add('camera tower', 'M3 x 10 mm screw', screw((x, y, WALL_TOP), (0, 0, 1), 'M3', 10))
        kit.add('camera tower', 'M3 nut', nut((x, y, z0 + FOOT[4] - 2.4), (0, 0, 1)))
    for x, y in CAM_PIVOT_HOLES:
        kit.add('camera pivot', 'M3 x 10 mm screw', screw((x, y, WALL_TOP), (0, 0, 1), 'M3', 10))
        kit.add('camera pivot', 'M3 nut', nut((x, y, z0 + PIVOT_FOOT[4] - 2.4), (0, 0, 1)))
    zc = sum(SV_Z) / 2
    for dz in (-SV_TAB_HOLES / 2, SV_TAB_HOLES / 2):
        kit.add('camera tilt servo', 'M2 x 8 mm self-tapping screw (servo bag)', screw((AX, TAB_Y1, zc + dz), (0, -1, 0), 'M2', 8))


def tilt_fasteners():
    """Screws that turn with the camera, cradle frame: [(label, solid)]. The case itself snaps shut."""
    from fasteners import screw
    return [('M2 x 6 mm self-tapping screw (servo bag / horn)', screw((-r, Y_OUT[0] - 1.6, 0), (0, 1, 0), 'M2', 6)) for r in (7, 13)]


# ------------------------------------------------------------------ view
def lens_pos(tilt):
    t = math.radians(tilt)
    X, Z = LENS
    return np.array([AX + X * math.cos(t) + Z * math.sin(t), LENS_Y, AZ - X * math.sin(t) + Z * math.cos(t)])


def ray_dir(tilt, u, v):
    """Image point (u, v) in -1..1 (u right, v up) -> unit direction."""
    t = math.radians(tilt)
    th, tv = math.tan(HFOV / 2), math.tan(HFOV / 2) / ASPECT
    x, y, z = 1.0, -u * th, v * tv
    d = np.array([x * math.cos(t) + z * math.sin(t), y, -x * math.sin(t) + z * math.cos(t)])
    return d / np.linalg.norm(d)


def floor_hit(tilt, u, v, far=400.0):
    """Where the ray meets the floor; rays that don't within `far` (mm, along
    the floor) are cut there. -> (point, reached the floor)"""
    p, d = lens_pos(tilt), ray_dir(tilt, u, v)
    hz = np.hypot(d[0], d[1])
    if d[2] < -1e-6 and -p[2] / d[2] * hz <= far:
        return p + d * (-p[2] / d[2]), True
    q = p + d * far / hz
    q[2] = 0.0
    return q, False


def blocked(p, q, obstacles):
    """Does the segment p-q pass through any obstacle? (thin prism test)"""
    lo, hi = np.minimum(p, q) - 0.5, np.maximum(p, q) + 0.5
    ray = None
    for m in obstacles:
        b = np.array(m.bounding_box())
        if np.any(b[3:] < lo) or np.any(b[:3] > hi):
            continue
        if ray is None:
            a = p + (q - p) * 0.02           # start just ahead of the lens
            ray = hull([a + np.array(o) for o in ((0.2, 0, 0), (-0.2, 0, 0), (0, 0.2, 0), (0, -0.2, 0), (0, 0, 0.2))]
                       + [q + np.array([0, 0, 0.3]) + np.array(o) for o in ((0.2, 0, 0), (-0.2, 0, 0), (0, 0.2, 0), (0, -0.2, 0))])
        if (ray ^ m).volume() > 1e-3:
            return True
    return False


def view_report(tilt, obstacles, n=(9, 7)):
    hits, seen = [], 0
    for v in np.linspace(-1, 1, n[1]):
        for u in np.linspace(-1, 1, n[0]):
            q, on_floor = floor_hit(tilt, u, v)
            if on_floor and not blocked(lens_pos(tilt), q, obstacles):
                seen += 1
                hits.append((u, v, q))
    c = [q for u, v, q in hits if abs(u) < 1e-9]
    near = min(q[0] for q in c) if c else float('nan')
    far = max(q[0] for q in c) if c else float('nan')
    mid, _ = floor_hit(tilt, 0, 0)
    left, _ = floor_hit(tilt, -1, 0)
    right, _ = floor_hit(tilt, 1, 0)
    return seen / (n[0] * n[1]), near, far, mid[0], abs(left[1] - right[1])


# ------------------------------------------------------------------ checks
def check(layout='C'):
    from make_claw import static_scene
    scene = [(n, m) for n, m in static_scene(layout) if not n.startswith('camera')]
    tower, pivot, servo = make_tower(), make_pivot(), tilt_servo()
    probs = []
    # internal fit check inside the cradle (pocket/cover vs each other and ESP32-CAM + cables)
    cam_local = [(n, m) for n, m, _ in tilt_parts()] + [('ESP32-CAM cables', esp_cables())]
    for i, (an, am) in enumerate(cam_local):
        for bn, bm in cam_local[i + 1:]:
            if an.startswith('ESP32-CAM') and bn.startswith('ESP32-CAM'):
                continue
            v = (am ^ bm).volume()
            if v > 0.5:
                probs.append(f'{an} hits {bn}: {v:.1f} mm3')
    for sn, sm in scene:
        for pn, pm in (('camera tower', tower), ('camera pivot', pivot), ('tilt servo', servo)):
            v = (pm ^ sm).volume()
            if v > 0.5:
                probs.append(f'{pn} hits {sn}: {v:.1f} mm3')
    others = scene + [('camera tower', tower), ('camera pivot', pivot), ('tilt servo', servo)]
    for t in np.arange(TILT_MIN, TILT_MAX + 0.1, 5.0):
        cam = camera_at(t, cables=True)
        cb = np.array(union([m for _, m in cam]).bounding_box())
        for cn, cm in cam:
            for sn, sm in others:
                b = np.array(sm.bounding_box())
                if np.any(b[3:] < cb[:3]) or np.any(b[:3] > cb[3:]):
                    continue
                if cn == 'tilt servo horn' and sn == 'tilt servo':
                    continue
                v = (cm ^ sm).volume()
                if v > 0.5:
                    probs.append(f'{cn} at {t:.0f} deg hits {sn}: {v:.1f} mm3')
    # the gripper moving past the camera is checked in check_collisions.py (Optimus Hand)
    print(f'camera fit check, layout {layout} (tilt {TILT_MIN:g}..{TILT_MAX:g} deg with cables):',
          'OK' if not probs else '\n  ' + '\n  '.join(probs))
    return scene, tower, pivot, servo


def view_check(scene, tower, pivot, servo):
    from make_claw import moving_scene, THETA_D, THETA_U
    obst = [m for n, m in scene if 'ToF' in n or n in ('base', 'electronics deck', 'mast L', 'mast R', 'lift servo',
                                                         'line sensor board', 'wheel L', 'wheel R')] + [tower, pivot, servo]
    for claw, theta in (('raised', THETA_U), ('lowered', THETA_D)):
        obs = obst + [m for _, m in moving_scene(theta)]
        for name, tilt in (('far', TILT_FAR), ('line', TILT_LINE), ('down', 80.0)):
            frac, near, far, mid, width = view_report(tilt, obs)
            print(f'  claw {claw:7s} tilt {tilt:4.1f} ({name:4s}): {frac * 100:3.0f}% of the image on open floor, '
                  f'centre column x {near:.0f}..{far:.0f} mm, image centre x {mid:.0f} mm, {width:.0f} mm wide there')
    lp = lens_pos(TILT_LINE)
    print(f'  lens at line tilt: x {lp[0]:.1f}, z {lp[2]:.1f} mm; at 0 deg: z {lens_pos(0)[2]:.1f} mm (IR bar at x 36)')


# ------------------------------------------------------------------ output
def main():
    parts = {'camera_pocket': make_pocket().rotate([90, 0, 0]),     # horn wall on the bed
             'camera_cover': make_cover().rotate([0, -90, 0]),      # front face on the bed
             'camera_tower': make_tower().rotate([90, 0, 0]),       # servo plate on the bed
             'camera_pivot': make_pivot().rotate([90, 0, 0])}       # pivot plate on the bed
    for k, m in parts.items():
        assert m.status().name == 'NoError' and not m.is_empty(), k
        m = to_bed(m)
        b = np.array(m.bounding_box())          # STLs: chassis_optimized/make_optimized.py (one printable set)
        print(f'  {k:14s} {np.round(b[3:] - b[:3], 1)} mm  {m.volume() / 1000 * 1.24:.1f} g')
    print(f'tilt axis x {AX}, y {CAM_Y}, z {AZ} mm; servo shaft face y {SHAFT_Y:.2f}, body y {SHAFT_Y - SV_H:.2f}..{SHAFT_Y:.2f}')
    from layouts import LAYOUTS
    for L in LAYOUTS:
        res = check(L)
    view_check(*res)
    render()


def render():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from make_claw import static_scene, moving_scene, THETA_U

    light = np.array([0.3, -0.5, 0.8]); light /= np.linalg.norm(light)
    blue, grey, orange = (0.25, 0.45, 0.80), (0.62, 0.62, 0.62), (0.95, 0.55, 0.15)

    def tris(items):
        polys, cols = [], []
        for m, col in items:
            mesh = m.to_mesh()
            v = np.asarray(mesh.vert_properties)[:, :3]
            tri = v[np.asarray(mesh.tri_verts)]
            if not len(tri):
                continue
            n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
            polys.append(tri); cols.append(np.outer(0.35 + 0.65 * np.clip(n @ light, 0, 1), col))
        return np.concatenate(polys), np.concatenate(cols)

    stat = [(n, m) for n, m in static_scene('C') if not n.startswith('camera')]
    printed = {'base', 'electronics deck', 'mast L', 'mast R'}
    robot = [(m, blue if n in printed else grey) for n, m in stat]
    robot += [(m, orange if 'servo' not in n else grey) for n, m in moving_scene(THETA_U)]
    robot += [(make_tower(), blue), (make_pivot(), blue), (tilt_servo(), grey)]

    def cam_items(t):
        return [(m, orange if n.startswith('camera') else (0.15, 0.15, 0.15)) for n, m in camera_at(t)]

    fig = plt.figure(figsize=(21, 7.5))
    ax = fig.add_subplot(1, 3, 1, projection='3d')
    p, c = tris(robot + cam_items(TILT_LINE))
    ax.add_collection3d(Poly3DCollection(p, facecolors=c, edgecolor='none'))
    for tilt, col in ((TILT_FAR, (0.2, 0.4, 1.0)), (TILT_LINE, (0.1, 0.75, 0.3))):
        k = 12
        edge = ([(u, -1) for u in np.linspace(-1, 1, k)] + [(1, v) for v in np.linspace(-1, 1, k)]
                + [(u, 1) for u in np.linspace(1, -1, k)] + [(-1, v) for v in np.linspace(1, -1, k)])
        fp = np.array([floor_hit(tilt, u, v, far=260)[0] for u, v in edge]) + np.array([0, 0, 0.3])
        ax.add_collection3d(Poly3DCollection([fp], facecolors=[(*col, 0.25)], edgecolors=[col], linewidths=1.2))
    ax.set_xlim(-80, 220); ax.set_ylim(-150, 150); ax.set_zlim(0, 300)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(24, -58); ax.set_axis_off()
    ax.set_title('ESP32-CAM tilted down for line following (claw raised)')

    ax = fig.add_subplot(1, 3, 2, projection='3d')
    clip = box(0, 70, -50, 30, 55, 125)
    near = [(m ^ clip, col) for m, col in robot[:len(stat)] + robot[-3:]]
    near = [(m, col) for m, col in near if not m.is_empty()]
    p, c = tris(near + cam_items(TILT_FAR))
    ax.add_collection3d(Poly3DCollection(p, facecolors=c, edgecolor='none'))
    ax.set_xlim(0, 70); ax.set_ylim(-50, 30); ax.set_zlim(55, 125)
    ax.set_box_aspect((70, 80, 70)); ax.view_init(18, -30); ax.set_axis_off()
    ax.set_title('pocket, cover and SG90 at %.0f deg (claw hidden)' % TILT_FAR)

    ax = fig.add_subplot(1, 3, 3)

    def section(m, y=LENS_Y):
        return [np.array(q) * [1, -1] for q in m.rotate([90, 0, 0]).slice(y).to_polygons()]

    for m, col in robot:
        for q in section(m):
            ax.fill(q[:, 0], q[:, 1], color=col, lw=0)
    for t, col in ((0.0, (0.98, 0.80, 0.55)), (TILT_FAR, (0.95, 0.65, 0.30)), (TILT_LINE, orange), (85.0, (0.75, 0.38, 0.10))):
        for n, m in camera_at(t):
            for q in section(m):
                ax.fill(q[:, 0], q[:, 1], color=col if n.startswith('camera') else '0.25', lw=0, alpha=0.85)
    for t, col in ((TILT_FAR, (0.2, 0.4, 1.0)), (TILT_LINE, (0.1, 0.7, 0.3))):
        lp = lens_pos(t)
        for v in (-1, 0, 1):
            q, _ = floor_hit(t, 0, v, far=300)
            ax.plot([lp[0], q[0]], [lp[2], q[2]], color=col, lw=1.6 if v == 0 else 0.8, ls='-' if v == 0 else '--')
        ax.annotate('%.0f deg' % t, floor_hit(t, 0, 0, far=300)[0][[0, 2]], xytext=(0, -14),
                    textcoords='offset points', ha='center', color=col, fontsize=9)
    ax.plot([-80, 300], [0, 0], color='k', lw=1)
    ax.plot([26, 46], [-3, -3], color='k', lw=4)
    ax.text(36, -9, 'IR bar', ha='center', fontsize=8)
    ax.set_xlim(-80, 240); ax.set_ylim(-20, 190); ax.set_aspect('equal')
    ax.set_title('section through the lens (y = %.1f mm): tilt 0 / %.0f / %.0f / 85 deg' % (LENS_Y, TILT_FAR, TILT_LINE))
    ax.set_xlabel('x (mm, forward)'); ax.set_ylabel('z (mm)')
    fig.subplots_adjust(0.01, 0.07, 0.99, 0.94, 0.05, 0)
    plt.savefig(OUT / 'camera_preview.png', dpi=100)


if __name__ == '__main__':
    main()
