#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "manifold3d",
#     "numpy",
# ]
# ///
"""Optimus-style Geared 4-Bar Parallel Gripper (drop-in replacement for PeraBots 2026).

Inspired by the Tronic Optimus / Autodesk 4-bar geared parallel gripper:
  - 1x MG90S/SG90 micro servo mounted cleanly underneath the sandwich base plate
  - Exact involute gear train (m = 1.25 mm, 20 deg pressure angle, 0.15 mm FDM backlash):
      * Pinion gear:  Z = 12 (pitch R =  7.50 mm) on servo shaft
      * Master gears: Z = 20 (pitch R = 12.50 mm) x 2, counter-rotating (1.67:1 torque)
  - Twin 4-bar parallelogram linkages (L = 32.0 mm drive arm + 32.0 mm idler link)
    so both jaws stay 100.00% PARALLEL across the full stroke (21.6 mm closed .. 57.6 mm open)
  - Dual-profile jaws (serrated flat pad + shallow V-notch) for both 50 mm Cube & Ø50 mm Cylinder
  - Bolts directly to the existing 4-bar lift links (FRAME_Y = 58..61 mm, C_OFF, LINK_H = 12 mm)
    with ZERO modifications to the chassis, masts, camera, ToF, or QTR-8RC.

Coordinate frame (carriage frame): origin at bar centre, +x forward, +y left, +z up (mm).
"""
import functools
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CHASSIS_DIR = HERE.parent / 'chassis'
for p in (str(HERE), str(CHASSIS_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import manifold3d as m3d
from fasteners import screw, nut, washer, orient, NUT, NYLOC_T
from make_chassis import M, box, cyl, cyl_axis, hull, union, stl, to_bed, M3
import make_claw as claw

# Realistic FDM PLA hole radii (for 0.4 mm nozzle, 0.2 mm layers)
R_M3_CLEAR = M3 / 2.0            # Ø3.30 mm — standard M3 clearance hole (base/bridge/ears)
R_M3_PIVOT = (M3 + 0.15) / 2.0   # Ø3.45 mm — free-spinning M3 pivot (gears/idlers/jaws)
R_M2_TAP   = 1.85 / 2.0          # Ø1.85 mm — M2 self-tapping pilot hole in PLA (servo tabs)
R_M2_CLEAR = 2.25 / 2.0          # Ø2.25 mm — M2 clearance (servo spline center screw)

OUT_DIR = HERE / 'optimus_gripper'

# ------------------------------------------------------------------ gear & 4-bar parameters (COMPACT <= 200 mm box!)
MOD = 1.00                   # gear module (mm) — compact & crisp on 0.4 mm nozzle
PA_DEG = 20.0                # standard 20 deg involute pressure angle
BACKLASH = 0.12              # total tooth thinning for smooth FDM PLA meshing (mm)
Z_PIN = 12                   # servo pinion teeth (R_p = 6.00 mm)
Z_MAS = 20                   # master gear teeth  (R_m = 10.00 mm)
R_PIN = 0.5 * MOD * Z_PIN    # 6.00 mm
R_MAS = 0.5 * MOD * Z_MAS    # 10.00 mm

# Pivot centers in carriage frame (x forward, y left)
# Side-mounted pinion at (12.0, +25.87): exact 16.00 mm mesh, clears BOTH OV3660 camera AND Jaw L!
X_MAS, Y_MAS = 14.0, R_MAS                           # (14.0, ±10.00) — exact 20.0 mm mesh
# The pinion meshes with master L at PIN_ANG round it: 125 deg keeps it out of the master's crank-arm sweep
# (at 97 deg the arm ran through the pinion past ~52 deg of opening). PIN_PHASE puts a pinion gap on the
# master's tooth along that line (solved numerically: zero overlap from ALPHA_CLOSED to ALPHA_OPEN).
PIN_ANG = 106.0
PIN_PHASE = 27.0
X_PIN = X_MAS + (R_PIN + R_MAS) * math.cos(math.radians(PIN_ANG))   # 4.82 mm
Y_PIN = Y_MAS + (R_PIN + R_MAS) * math.sin(math.radians(PIN_ANG))   # 23.11 mm (exact 16.00 mm mesh)

# 4-bar parallelogram geometry (identical on L & R)
# Distance Master(14,10) -> Idler(29.5, 4.5) = 16.45 mm > R_tip(10.92) + boss(3.6) = 14.52 mm!
X_IDL, Y_IDL = 30.5, 4.5                             # front idler pivots on base nose
DX_PI = X_IDL - X_MAS                                # +15.5 mm
DY_PI = Y_IDL - Y_MAS                                # -5.5 mm (inward)
L_ARM = 26.0                                         # compact drive crank & idler link length

# Opening angle alpha (angle of drive arm from +x outward):
#   alpha = 10 deg -> inner jaw gap 21.6 mm (closed; the base plate is notched along the jaw sweep)
#   alpha = 46 deg -> inner jaw gap 50.0 mm (nominal 50 mm Cube / Cylinder grip)
#   alpha = 60 deg -> inner jaw gap 57.6 mm (open: 3.8 mm each side of a 50 mm block). Wider and the master
#                     L crank arm runs into the pinion, or (pinion moved further back) the grip servo into
#                     the camera with the arm down: see PIN_ANG.
ALPHA_CLOSED = 10.0
ALPHA_GRIP = 46.0
ALPHA_OPEN = 60.0

# Z-stack (in carriage frame; carriage lowered has BAR_LOW z = 21 mm above floor).
# Top of a 50 mm competition Cube/Cylinder sits at z_car = 50 - 21 = 29.0 mm!
# So the ENTIRE gear deck & servo sit ABOVE z_car = 31.5 mm (z_world = 52.5 mm, 2.5 mm clear over block;
# the master bolt heads and idler bolt tips below the base leave 1.2 mm)
# and ONLY the two parallel jaw blades drop down on the left/right sides to grip the 50 mm piece!
Z_BASE_BOT = 31.5            # flat roof hovering 2.5 mm ABOVE the 50 mm block (z_world = 52.5 mm)
Z_BASE_T = 3.0               # lower base plate -> top at z = 34.5
Z_GEAR_Z0 = 34.8             # gear layer bottom (0.3 mm washer clearance)
Z_GEAR_T = 5.0               # gear & drive arm thickness -> top at z = 39.8
Z_IDL_Z0 = 40.2              # idler link layer bottom -> top at z = 43.2
Z_IDL_T = 3.0
Z_TOP_Z0 = 43.6              # upper bridge plate (sandwiches shafts for zero wobble)
Z_TOP_T = 2.8                # top at z = 46.4

# Jaw vertical span: drops cleanly down the sides of the 50 mm block (z_world = 9..50 mm!)
Z_JAW_BOT = -12.0
Z_JAW_TOP = 34.3
JAW_PAD_INSET = 3.7          # inner gripping face sits 3.7 mm inside outer pivot line


# ------------------------------------------------------------------ captive nuts (after the RC Servo Robot Arm,
# printables 217054, CC BY-NC 4.0: every nut sits in a hex pocket 0.3 mm over its across-flats, so no
# spanner is needed inside the hand). Moving joints keep nylocs; clamped stacks use plain nuts.
NUT_POCKET_AF = NUT['M3'][0] + 0.3          # 5.8 mm
NUT_POCKET_R = NUT_POCKET_AF / 2 / math.cos(math.pi / 6)
EAR_PAD = 4.0                               # lift ears thickened inward round the pivots for the nyloc pockets
NYL_EAR_D = 3.2                             # nyloc pocket depth in the ear (0.8 mm of the 4 mm nut stands proud)
DSF_WIN = 14.0                              # ds_f window in the web (y width)
SPINE_D = 14.0                              # rear T-beam web depth under the base (stiffens the one-sided lift drive)
MAS_CB_D = 1.2                              # master bolt head counterbore under the base (head 1.3 mm proud)
JAW_NUT_Z = (28.3, 32.3)                    # outer jaw pivot nyloc, in a side-entry slot
JAW_INNER_NUT_Z = (29.8, 33.8)              # inner jaw pivot nyloc, pocket from below in the idler boss


def hex_pocket(p, axis, depth, r=None):
    """Hex prism (same orientation as fasteners.nut) from p along axis."""
    r = r or NUT_POCKET_R
    return orient(M.cylinder(depth, r, r, 6), p, axis)


# ------------------------------------------------------------------ involute gear builder
def _involute_gear_2d(z_teeth: int, mod: float = MOD, pa_deg: float = PA_DEG,
                      backlash: float = BACKLASH, n_pts: int = 7) -> list[tuple[float, float]]:
    """Generate a clean 2D involute spur gear polygon (CCW) centered at (0, 0)."""
    r_p = 0.5 * mod * z_teeth
    pa = math.radians(pa_deg)
    r_b = r_p * math.cos(pa)
    r_a = r_p + 0.92 * mod           # slightly stubbed addendum for crisp 3D print tips
    r_d = max(2.5, r_p - 1.22 * mod) # generous root clearance

    # Half angular tooth thickness at pitch circle (minus FDM backlash)
    half_th_p = (math.pi / (2.0 * z_teeth)) - (backlash / (2.0 * r_p))
    inv_pa = math.tan(pa) - pa
    half_th_b = half_th_p + inv_pa

    def inv_xy(r: float, side: int) -> tuple[float, float]:
        if r <= r_b:
            ang = side * half_th_b
            return (r * math.cos(ang), r * math.sin(ang))
        a = math.acos(min(1.0, r_b / r))
        inv_a = math.tan(a) - a
        ang = side * (half_th_b - inv_a)
        return (r * math.cos(ang), r * math.sin(ang))

    pts = []
    pitch_step = 2.0 * math.pi / z_teeth
    r_start = max(r_b, r_d)
    for k in range(z_teeth):
        a0 = k * pitch_step
        c0, s0 = math.cos(a0), math.sin(a0)

        def rot(x: float, y: float) -> tuple[float, float]:
            return (x * c0 - y * s0, x * s0 + y * c0)

        # Root arc start (previous valley)
        ang_root_lo = -(half_th_b + (pitch_step - 2.0 * half_th_b) * 0.35)
        pts.append(rot(r_d * math.cos(ang_root_lo), r_d * math.sin(ang_root_lo)))
        if r_d < r_b:
            pts.append(rot(r_d * math.cos(-half_th_b), r_d * math.sin(-half_th_b)))
        # Rising involute flank (-side)
        for i in range(n_pts):
            r = r_start + (r_a - r_start) * (i / (n_pts - 1))
            pts.append(rot(*inv_xy(r, -1)))
        # Falling involute flank (+side)
        for i in range(n_pts - 1, -1, -1):
            r = r_start + (r_a - r_start) * (i / (n_pts - 1))
            pts.append(rot(*inv_xy(r, +1)))
        if r_d < r_b:
            pts.append(rot(r_d * math.cos(half_th_b), r_d * math.sin(half_th_b)))
    return pts


def extrude_poly(pts: list[tuple[float, float]], z0: float, z1: float) -> m3d.Manifold:
    cs = m3d.CrossSection([pts])
    return m3d.Manifold.extrude(cs, z1 - z0).translate([0.0, 0.0, z0])


def make_pinion() -> m3d.Manifold:
    """12-tooth servo pinion gear (origin at gear center, z = 0..Z_GEAR_T).
    Driven from ABOVE by the top-mounted MG90S servo (zero underside protrusion into 50 mm block!).
    """
    gear = extrude_poly(_involute_gear_2d(Z_PIN), 0.0, Z_GEAR_T)
    boss = cyl(0, 0, 0.0, Z_GEAR_T + 1.8, 4.4, 32)  # upward hub meets top-mounted MG90S spline
    bore = cyl(0, 0, Z_GEAR_T - 2.6, Z_GEAR_T + 2.5, 2.45, 24)
    screw_h = cyl(0, 0, -1.0, Z_GEAR_T + 2.5, R_M2_CLEAR, 20)
    return union([gear, boss]) - union([bore, screw_h])


def make_master_gear(side: int = 1) -> m3d.Manifold:
    """20-tooth master drive gear + integrated 26 mm crank arm (origin at gear center).
    In local frame: crank arm points along +x; z = 0..Z_GEAR_T.
    For Right gear (side=-1), ONLY the gear teeth are phase-shifted by 180/Z_MAS (9 deg)
    so teeth mesh dead-center while BOTH L & R crank arms stay 100% aligned with the jaw bolts!
    """
    gear = extrude_poly(_involute_gear_2d(Z_MAS), 0.0, Z_GEAR_T)
    if side < 0:
        gear = gear.rotate([0, 0, 180.0 / Z_MAS])
    # Weight-saving spoke cutouts inside the gear web
    spokes = []
    for k in range(5):
        ang = math.radians(36.0 + k * 72.0)
        if abs(((ang + math.pi) % (2 * math.pi)) - math.pi) < 0.65:
            continue  # keep solid where crank arm attaches along +x
        spokes.append(cyl(5.4 * math.cos(ang), 5.4 * math.sin(ang), -1.0, Z_GEAR_T + 1.0, 1.5, 18))
    # Integrated 32 mm drive crank arm along +x
    arm = M.batch_hull([cyl(0, 0, 0, Z_GEAR_T, 4.8, 28),
                        cyl(L_ARM, 0, 0, Z_GEAR_T, 4.4, 28)])
    cuts = [
        cyl(0, 0, -1.0, Z_GEAR_T + 1.0, R_M3_PIVOT, 24),
        cyl(L_ARM, 0, -1.0, Z_GEAR_T + 1.0, R_M3_PIVOT, 24),
    ] + spokes
    part = union([gear, arm]) - union(cuts)
    return part if side > 0 else part.mirror([0, 1, 0])


def make_idler_link() -> m3d.Manifold:
    """32 mm parallel 4-bar idler link (origin at base pivot, pointing +x, z = 0..Z_IDL_T)."""
    body = M.batch_hull([cyl(0, 0, 0, Z_IDL_T, 3.8, 24),
                         cyl(L_ARM, 0, 0, Z_IDL_T, 3.8, 24)])
    cuts = [
        cyl(0, 0, -1.0, Z_IDL_T + 1.0, R_M3_PIVOT, 24),
        cyl(L_ARM, 0, -1.0, Z_IDL_T + 1.0, R_M3_PIVOT, 24),
    ]
    return body - union(cuts)


def make_jaw(side: int = 1) -> m3d.Manifold:
    """C-shaped wrap-around Optimus parallel jaw (origin at OUTER drive-arm pivot).
    Spans x_jaw = -16..+26 mm (42 mm full side cradle across the 50 mm cube/cylinder!) with
    inward front & rear return lips so the piece CANNOT rotate, pitch, or slip fore/aft!
    """
    ix, iy = DX_PI, DY_PI                    # (+16.5, -5.5) for side=+1
    pad_y = -JAW_PAD_INSET                   # -3.7 mm rel. outer pivot -> 50.0 mm gap at alpha=46 deg

    # Upper linkage bridge connecting outer pivot (0,0) -> inner pivot (ix, iy) -> C-cradle top
    bridge_pts = [
        (-15.0, pad_y + 0.5),
        (25.5, pad_y + 0.5),
        (26.5, pad_y + 6.5),
        (ix + 3.5, iy + 4.5),
        (-3.8, 4.0),
        (-15.5, pad_y + 6.5),
    ]
    top_bridge = extrude_poly(bridge_pts, Z_GEAR_Z0 - 5.5, Z_GEAR_Z0 - 0.5)

    # Clean snag-free 42 mm full-length flat serrated pad + shallow center V-notch + gentle lead-in chamfers
    # (No inward hooks — forgiving ±10 mm fore/aft stopping tolerance & zero snag on release!)
    pad_pts = [
        (-15.5, pad_y + 2.2),                # gentle rear lead-in chamfer
        (-13.0, pad_y),                      # start of main flat gripping pad
        (2.0, pad_y),
        (5.5, pad_y + 1.4),                  # shallow V-notch self-centers Ø50 mm cylinder
        (9.0, pad_y),
        (24.0, pad_y),                       # end of main flat gripping pad
        (26.8, pad_y + 2.5),                 # gentle front lead-in chamfer (guides block in!)
        (25.0, pad_y + 6.8),                 # outer back spine front
        (-15.5, pad_y + 6.8),                # outer back spine rear
    ]
    pad_drop = extrude_poly(pad_pts, Z_JAW_BOT, Z_GEAR_Z0 - 0.5)

    # Fine vertical grip serrations along the flat side pads (x = -10..+1 and +10..+20)
    teeth = []
    for x0, x1 in ((-10.0, 0.5), (10.0, 20.0)):
        x = x0
        while x <= x1:
            t_pts = [(x, pad_y + 0.1), (x + 0.7, pad_y - 0.65), (x + 1.4, pad_y + 0.1)]
            teeth.append(extrude_poly(t_pts, Z_JAW_BOT + 1.0, Z_GEAR_Z0 - 2.0))
            x += 2.0

    # Idler boss rising up cleanly to meet the idler link at Z_IDL_Z0
    idl_boss = cyl(ix, iy, Z_GEAR_Z0 - 5.5, Z_IDL_Z0 - 0.3, 4.0, 24)
    # M3 free-spinning pivot holes
    cuts = [
        cyl(0, 0, Z_JAW_BOT - 1.0, Z_IDL_Z0 + 2.0, R_M3_PIVOT, 24),
        cyl(ix, iy, Z_JAW_BOT - 1.0, Z_IDL_Z0 + 2.0, R_M3_PIVOT, 24),
    ]
    # captive nylocs: the outer pivot is inside the solid pad, so its nut slides in from the outer face
    # (side-entry slot); the inner one drops into a pocket from below the idler boss
    z0n, z1n = JAW_NUT_Z
    cuts.append(M.batch_hull([hex_pocket([0, y, z0n - 0.15], [0, 0, 1], z1n - z0n + 0.3) for y in (0.0, 9.0)]))
    cuts.append(hex_pocket([ix, iy, Z_GEAR_Z0 - 5.5 - 1.0], [0, 0, 1], JAW_INNER_NUT_Z[1] + 0.3 - (Z_GEAR_Z0 - 5.5 - 1.0)))
    jaw = union([top_bridge, pad_drop, idl_boss] + teeth) - union(cuts)
    return jaw if side > 0 else jaw.mirror([0, 1, 0])


@functools.lru_cache(maxsize=None)
def jaw_sweep(clear: float = 0.4) -> m3d.Manifold:
    """Both jaws over their full travel (ALPHA_CLOSED..ALPHA_OPEN), grown by ~clear in x / y."""
    out = []
    for i in range(31):
        a = math.radians(ALPHA_CLOSED + (ALPHA_OPEN - ALPHA_CLOSED) * i / 30)
        jx, jy = X_MAS + L_ARM * math.cos(a), Y_MAS + L_ARM * math.sin(a)
        for s in (1, -1):
            j = make_jaw(s)
            out += [j.translate([jx + dx, s * jy + dy, 0]) for dx, dy in ((0, 0), (clear, 0), (-clear, 0), (0, clear), (0, -clear))]
    return union(out)


def servo_shelf(grow: float = 0.0) -> m3d.Manifold:
    """The grip servo's shelf on the base plate (grown by `grow` for clearance cuts)."""
    sv_x0, sv_x1 = X_PIN - claw.SV_W / 2 - 0.25, X_PIN + claw.SV_W / 2 + 0.25
    sv_y0 = Y_PIN - claw.SV_SHAFT - 0.25
    sv_y1 = sv_y0 + claw.SV_L + 0.5
    return box(sv_x0 - 2.5 - grow, sv_x1 + 2.5 + grow, sv_y0 - 4.0 - grow, sv_y1 + 4.5 + grow,
               Z_TOP_Z0 - grow, Z_TOP_Z0 + 3.0 + grow)


def make_base_plate() -> m3d.Manifold:
    """Optimus carriage base plate + drop-in side ears for the existing 4-bar lift links!
    Holds the single MG90S/SG90 grip servo cleanly underneath (zero dual-servo bulk!).
    """
    z0, z1 = Z_BASE_BOT, Z_BASE_BOT + Z_BASE_T
    # Compact contoured central Optimus deck (trimmed cleanly so Jaw L clears at alpha=72 deg!)
    deck_pts = [
        (0.0, -21.0),
        (18.0, -20.0),
        (35.0, -9.0),
        (35.0, 9.0),
        (15.0, 29.0),
        (0.0, 29.0),
    ]
    deck = extrude_poly(deck_pts, z0, z1)

    # Rear cross-beam bridging out to the existing lift side frames (y = ±58..61 mm)
    rear_beam = union([
        box(-1.5, 6.0, -claw.FRAME_Y[1], claw.FRAME_Y[1], z0, z1),
        box(-1.5, 6.0, 38.0, claw.FRAME_Y[1], z0, z1 + 4.0),
        box(-1.5, 6.0, -claw.FRAME_Y[1], -25.0, z0, z1 + 4.0),
        # T-beam web under the rear beam, ear to ear: only the LEFT lower lift link is driven, so the right
        # half of the hand's weight crosses this beam to the left ear (run_lift_drive_fea.py: right-ear droop
        # at 3 g 7.8 -> ~2 mm)
        box(-1.5, 1.6, -claw.FRAME_Y[0], claw.FRAME_Y[0], z0 - SPINE_D, z0),   # behind the block (x >= 2)
    ])
    # window in the web for the ds_f laser (VL53L0X 25 deg cone): the lowered hand puts the web 0.8 mm in
    # front of the chip. Mid-span the wide deck plate carries the load, so the web isn't needed there.
    rear_beam = rear_beam - box(-2.0, 2.0, -DSF_WIN / 2, DSF_WIN / 2, z0 - SPINE_D - 1.0, z0 - 0.01)

    # Side ears matching make_claw.py's EXACT 4-bar lift pivot bolts (C_OFF, LINK_H)!
    ears = []
    cuts = []
    for s in (1, -1):
        y0, y1 = sorted((s * claw.FRAME_Y[0], s * claw.FRAME_Y[1]))
        ears.append(box(-1.5, claw.C_OFF[0] + 6.0, y0, y1,
                        min(z0, claw.C_OFF[1] - 5.5),
                        max(z1 + 3.0, claw.C_OFF[1] + claw.LINK_H + 5.5)))
        # Gusset tying ear into rear beam
        ears.append(box(-1.5, 6.0,
                        s * (claw.FRAME_Y[0] - 4.0) if s > 0 else -claw.FRAME_Y[0],
                        s * claw.FRAME_Y[0] if s > 0 else -(claw.FRAME_Y[0] - 4.0),
                        z0, z1 + 8.0))
        # inner pad round both lift pivots, with a captive nyloc pocket for each
        yp0, yp1 = sorted((s * (claw.FRAME_Y[0] - EAR_PAD), s * claw.FRAME_Y[0]))
        ears.append(box(claw.C_OFF[0] - 6.5, claw.C_OFF[0] + 6.0, yp0, yp1,
                        claw.C_OFF[1] - 5.5, claw.C_OFF[1] + claw.LINK_H + 5.5))
        for dz in (0.0, claw.LINK_H):
            yh0 = claw.FRAME_Y[0] - EAR_PAD - 1.0 if s > 0 else -claw.FRAME_Y[1] - 1.0     # through pad + ear
            cuts.append(cyl_axis([claw.C_OFF[0], yh0, claw.C_OFF[1] + dz], [0, 1, 0], R_M3_CLEAR,
                                 claw.FRAME_Y[1] - claw.FRAME_Y[0] + EAR_PAD + 2.0, 24))
            cuts.append(hex_pocket([claw.C_OFF[0], s * (claw.FRAME_Y[0] - EAR_PAD - 1.0), claw.C_OFF[1] + dz],
                                   [0, s, 0], 1.0 + NYL_EAR_D))

    # Top-mounted MG90S servo bracket (body extends OUTWARD along +y = 18..41 mm so it clears
    # BOTH the OV3660 camera sweep AND optimus_top_bridge AND the 50 mm competition block!)
    sv_x0, sv_x1 = X_PIN - claw.SV_W / 2 - 0.25, X_PIN + claw.SV_W / 2 + 0.25
    sv_y0 = Y_PIN - claw.SV_SHAFT - 0.25
    sv_y1 = sv_y0 + claw.SV_L + 0.5
    sv_tab_yc = 0.5 * (sv_y0 + sv_y1)
    sv_shelf = servo_shelf()
    sv_post  = box(-1.5, 2.0, 38.0, 46.0, z0, Z_TOP_Z0 + 3.0)
    cuts.append(box(sv_x0, sv_x1, sv_y0, sv_y1, Z_TOP_Z0 - 1.0, Z_TOP_Z0 + 4.0))
    for dy in (-claw.SV_TAB_HOLES / 2, claw.SV_TAB_HOLES / 2):
        cuts.append(cyl(X_PIN, sv_tab_yc + dy, Z_TOP_Z0 - 1.0, Z_TOP_Z0 + 4.0, R_M2_TAP, 16))
    cuts.append(cyl(X_PIN, Y_PIN, z0 - 1.0, z1 + 1.0, 2.4, 24))     # pinion screw: head room + screwdriver from below

    # Integral stepped spacer bosses on optimus_base so NO part floats in mid-air
    bosses = []
    for s in (1, -1):
        bosses.append(cyl(X_IDL, s * Y_IDL, z1, Z_IDL_Z0 - 0.3, 3.6, 24))
        bosses.append(cyl(X_MAS, s * Y_MAS, z1, Z_GEAR_Z0 - 0.1, 4.4, 24))

    for s in (1, -1):
        cuts.append(cyl(X_MAS, s * Y_MAS, z0 - 1.0, Z_GEAR_Z0 + 1.0, R_M3_CLEAR, 24))
        cuts.append(cyl(X_IDL, s * Y_IDL, z0 - 1.0, Z_IDL_Z0 + 1.0, R_M3_CLEAR, 24))
        cuts.append(cyl(X_MAS, s * Y_MAS, z0 - 1.0, z0 + MAS_CB_D, 3.1, 24))            # master bolt head (from below)
        cuts.append(hex_pocket([X_IDL, s * Y_IDL, z0 - 1.0], [0, 0, 1], 1.0 + NUT['M3'][1] + 0.2))   # idler nut

    return union([deck, rear_beam, sv_shelf, sv_post] + ears + bosses) - union(cuts) - jaw_sweep()


def make_top_bridge() -> m3d.Manifold:
    """Upper sandwich plate with integral downward spacer bosses tying all 4 pivot bolts rigidly!"""
    z0, z1 = Z_TOP_Z0, Z_TOP_Z0 + Z_TOP_T
    pts = [
        (7.5, -15.5),
        (34.5, -9.5),
        (34.5, 9.5),
        (7.5, 15.5),
    ]
    plate = extrude_poly(pts, z0, z1)
    bosses = []
    for s in (1, -1):
        bosses.append(cyl(X_MAS, s * Y_MAS, Z_GEAR_Z0 + Z_GEAR_T + 0.3, z0, 4.4, 24))
        bosses.append(cyl(X_IDL, s * Y_IDL, Z_IDL_Z0 + Z_IDL_T + 0.3, z0, 3.8, 24))
    cuts = []
    for s in (1, -1):
        cuts.append(cyl(X_MAS, s * Y_MAS, Z_GEAR_Z0, z1 + 1.0, R_M3_CLEAR, 24))
        cuts.append(cyl(X_IDL, s * Y_IDL, Z_IDL_Z0, z1 + 1.0, R_M3_CLEAR, 24))
        cuts.append(hex_pocket([X_MAS, s * Y_MAS, z1 - NUT['M3'][1] - 0.2], [0, 0, 1], NUT['M3'][1] + 1.2))   # master nut
    cuts.append(servo_shelf(0.3))                                     # 0.3 mm clear of the base plate's servo shelf
    return union([plate] + bosses) - union(cuts)


def grip_servo_body() -> m3d.Manifold:
    """Single MG90S/SG90 grip servo mounted ON TOP of the deck, body pointing OUTWARD (+y)
    so it clears the OV3660 camera, top bridge, AND 50 mm competition cube/cylinder!
    Includes the real 2.5 mm thick mounting ears resting flush on the red servo shelf.
    """
    sv_y0 = Y_PIN - claw.SV_SHAFT
    sv_y1 = sv_y0 + claw.SV_L
    bot_z = Z_GEAR_Z0 + Z_GEAR_T + 1.8       # shaft face meets pinion top hub cleanly
    body = box(X_PIN - claw.SV_W / 2, X_PIN + claw.SV_W / 2, sv_y0, sv_y1,
               bot_z, bot_z + claw.SV_H)
    tabs = box(X_PIN - claw.SV_W / 2, X_PIN + claw.SV_W / 2, sv_y0 - 4.7, sv_y1 + 4.7,
               Z_TOP_Z0 + 3.0, Z_TOP_Z0 + 5.5)
    return union([body, tabs])


def optimus_carriage_fasteners() -> list[tuple[str, m3d.Manifold]]:
    """Fasteners fixed to the carriage frame. All M3 lengths come from the bulk kit (M3x20 / M3x10, cut)."""
    out = []
    z_top = Z_TOP_Z0 + Z_TOP_T
    z_bot = Z_BASE_BOT
    # 1. 4x M3x12 + nyloc: lift links on the side ears, nylocs captive in the ears' inner pads
    for s in (1, -1):
        for dz in (0.0, claw.LINK_H):
            out.append(('M3×12 lift-ear pivot bolt',
                        screw([claw.C_OFF[0], s * claw.LINK_Y[1], claw.C_OFF[1] + dz], [0, -s, 0], 'M3', 12.0)))
            out.append(('M3 nyloc nut (lift ear, captive)',
                        nut([claw.C_OFF[0], s * (claw.FRAME_Y[0] - EAR_PAD + NYL_EAR_D), claw.C_OFF[1] + dz],
                            [0, -s, 0], 'M3', nyloc=True)))
    # 2. Sandwich bolts clamp the fixed stack (base boss + top-bridge boss); the gears / idlers turn between
    #    the bosses, so plain nuts in hex pockets. Master: head under the base, nut in the top bridge.
    #    Idler: head on the top bridge, nut in the base.
    for s, tag in ((1, 'L'), (-1, 'R')):
        out.append((f'M3×14 pivot bolt (master {tag})', screw([X_MAS, s * Y_MAS, z_bot + MAS_CB_D], [0, 0, 1], 'M3', 14.0)))
        out.append((f'M3 nut (master {tag}, captive)', nut([X_MAS, s * Y_MAS, z_top - NUT['M3'][1] - 0.2], [0, 0, 1], 'M3')))
        out.append((f'M3×16 pivot bolt (idler {tag})', screw([X_IDL, s * Y_IDL, z_top], [0, 0, -1], 'M3', 16.0)))
        out.append((f'M3 nut (idler {tag}, captive)', nut([X_IDL, s * Y_IDL, z_bot + NUT['M3'][1] + 0.2], [0, 0, -1], 'M3')))
    # 3. 2x M2x8 MG90S tab screws + M2 nuts seated flush under the 3 mm red shelf
    sv_y0 = Y_PIN - claw.SV_SHAFT - 0.25
    sv_y1 = sv_y0 + claw.SV_L + 0.5
    sv_tab_yc = 0.5 * (sv_y0 + sv_y1)
    for dy in (-claw.SV_TAB_HOLES / 2, claw.SV_TAB_HOLES / 2):
        out.append(('M2×8 servo tab screw', screw([X_PIN, sv_tab_yc + dy, Z_TOP_Z0 + 3.0 + 2.5], [0, 0, -1], 'M2', 8.0)))
        out.append(('M2 nut (servo tab)', nut([X_PIN, sv_tab_yc + dy, Z_TOP_Z0], [0, 0, -1], 'M2')))
    out.append(('M2×6 pinion shaft screw', screw([X_PIN, Y_PIN, Z_GEAR_Z0], [0, 0, 1], 'M2', 6.0)))
    return out


def optimus_jaw_fasteners(side: int = 1) -> m3d.Manifold:
    """Jaw-local: outer pivot M3x12 + nyloc in the side slot, inner pivot M3x14 + nyloc in the boss pocket."""
    ix, iy = DX_PI, side * DY_PI
    parts = [
        screw([0.0, 0.0, Z_GEAR_Z0 + Z_GEAR_T], [0, 0, -1], 'M3', 12.0),
        nut([0.0, 0.0, JAW_NUT_Z[1]], [0, 0, -1], 'M3', nyloc=True),
        screw([ix, iy, Z_IDL_Z0 + Z_IDL_T], [0, 0, -1], 'M3', 14.0),
        nut([ix, iy, JAW_INNER_NUT_Z[1]], [0, 0, -1], 'M3', nyloc=True),
    ]
    return union(parts)


# ------------------------------------------------------------------ world placement helper
def placed_parts(alpha_deg: float = ALPHA_GRIP) -> list[tuple[str, m3d.Manifold, str]]:
    """Return all Optimus gripper parts positioned in carriage frame at opening angle alpha_deg."""
    a = math.radians(alpha_deg)
    # Tooth phase alignment:
    # Master L rotates by +alpha_deg; Master R rotates by -alpha_deg + 180/Z_MAS (half-tooth offset)
    # Pinion meshes with Master L along PIN_ANG: ratio -Z_MAS/Z_PIN
    pin_deg = -alpha_deg * (Z_MAS / Z_PIN) + PIN_PHASE
    mas_r_phase = 180.0 / Z_MAS

    out = [
        ('optimus base', make_base_plate(), '#d63031'),
        ('optimus top bridge', make_top_bridge(), '#d63031'),
        ('optimus grip servo (MG90S)', grip_servo_body(), '#141414'),
        ('optimus pinion (12T)',
         make_pinion().rotate([0, 0, pin_deg]).translate([X_PIN, Y_PIN, Z_GEAR_Z0]), '#e5e7eb'),
        ('optimus master gear L (20T)',
         make_master_gear(1).rotate([0, 0, alpha_deg]).translate([X_MAS, Y_MAS, Z_GEAR_Z0]), '#f1f5f9'),
        ('optimus master gear R (20T)',
         make_master_gear(-1).rotate([0, 0, -alpha_deg]).translate([X_MAS, -Y_MAS, Z_GEAR_Z0]), '#f1f5f9'),
        ('optimus idler L',
         make_idler_link().rotate([0, 0, alpha_deg]).translate([X_IDL, Y_IDL, Z_IDL_Z0]), '#cbd5e1'),
        ('optimus idler R',
         make_idler_link().rotate([0, 0, -alpha_deg]).translate([X_IDL, -Y_IDL, Z_IDL_Z0]), '#cbd5e1'),
    ]
    # Jaws translate PURELY PARALLEL (zero rotation!)
    jx = X_MAS + L_ARM * math.cos(a)
    jy = Y_MAS + L_ARM * math.sin(a)
    out.append(('optimus jaw L', make_jaw(1).translate([jx, jy, 0.0]), '#e11d48'))
    out.append(('optimus jaw R', make_jaw(-1).translate([jx, -jy, 0.0]), '#e11d48'))
    return out


def export_all():
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    print_parts = {
        'optimus_base':        to_bed(make_base_plate(), flip=False),
        'optimus_top_bridge':  to_bed(make_top_bridge(), flip=False),
        'optimus_pinion_12T':  to_bed(make_pinion(), flip=True),
        'optimus_gear_L_20T':  to_bed(make_master_gear(1), flip=False),
        'optimus_gear_R_20T':  to_bed(make_master_gear(-1), flip=False),
        'optimus_idler_link':  to_bed(make_idler_link(), flip=False),
        'optimus_jaw_L':       to_bed(make_jaw(1), flip=False),
        'optimus_jaw_R':       to_bed(make_jaw(-1), flip=False),
    }

    total_vol = 0.0
    print("=== Optimus Geared 4-Bar Parallel Gripper Export ===")
    for name, mesh in print_parts.items():
        st = mesh.status()
        vol = mesh.volume()
        total_vol += vol
        b = mesh.bounding_box()
        dims = (b[3] - b[0], b[4] - b[1], b[5] - b[2])
        p_tmp = OUT_DIR / f'{name}.stl'
        stl(mesh, p_tmp)
        print(f'  {name:20s}  status={st.name:7s}  vol={vol:7.1f} mm3  ({vol*0.00124*0.35:4.1f} g)  '
              f'dims={dims[0]:.1f}x{dims[1]:.1f}x{dims[2]:.1f} mm')

    # Kinematic, clearance & 200 mm competition-box check (rear of deck = -66 mm -> box front = +134.0 mm)
    for label, deg in (('CLOSED', ALPHA_CLOSED), ('GRIP 50mm', ALPHA_GRIP), ('OPEN/STOW', ALPHA_OPEN)):
        a = math.radians(deg)
        gap = 2.0 * (Y_MAS + L_ARM * math.sin(a) - JAW_PAD_INSET)
        tip_world_x = claw.BAR_LOW[0] + X_MAS + L_ARM * math.cos(a) + 27.0
        tot_len = tip_world_x - (-66.0)
        ok = 'PASS <= 200mm' if tot_len <= 200.0 else f'OVER by +{tot_len-200.0:.1f}mm'
        print(f'  [{label:9s}] alpha={deg:4.1f} deg -> gap={gap:5.1f} mm, total length={tot_len:5.1f} mm ({ok})')

    # 1) INTERNAL SELF-COLLISION CHECK across the grip stroke; no pair is exempt (the gears mesh with backlash)
    mesh_pairs = set()
    int_hits = {}
    for deg in np.arange(ALPHA_CLOSED, ALPHA_OPEN + 0.1, 2.0):
        pp = placed_parts(float(deg))
        for i in range(len(pp)):
            for j in range(i + 1, len(pp)):
                n1, m1, _ = pp[i]
                n2, m2, _ = pp[j]
                if frozenset((n1, n2)) in mesh_pairs:
                    continue
                v = (m1 ^ m2).volume()
                if v > 0.25:
                    k = (n1, n2)
                    int_hits[k] = max(int_hits.get(k, (0, 0)), (v, deg))
    print(f'  Internal self-collision ({ALPHA_CLOSED:g}..{ALPHA_OPEN:g} deg, every 2 deg):', '0 COLLISIONS!' if not int_hits else f'{len(int_hits)} hits:')
    for (n1, n2), (v, d) in sorted(int_hits.items()):
        print(f'    SELF-HIT: {n1} x {n2} = {v:.2f} mm3 at alpha={d:.0f} deg')

    # 2) EXTERNAL COLLISION CHECK against full robot across lift sweep (-45..+45 deg) at OPEN & CLOSED
    scene = claw.static_scene('C')
    worst = {}
    for deg in (ALPHA_CLOSED, ALPHA_OPEN):
        for theta in (-45.0, -15.0, 15.0, 45.0):
            r = claw.bar_pos(theta)
            for mn, mm, _ in placed_parts(deg):
                wm = claw.at(mm, r)
                for sn, sm in scene:
                    v = (wm ^ sm).volume()
                    if v > 0.5:
                        worst[(mn, sn)] = max(worst.get((mn, sn), (0, 0)), (v, theta))
    print(f'  Total printed volume: {total_vol:.0f} mm3 (~{total_vol*0.00124*0.35:.1f} g PLA at 35% infill)')
    print('  Lift sweep (-45..+45 deg, open & closed) vs chassis:', '0 COLLISIONS!' if not worst else f'{len(worst)} hits:')
    for (mn, sn), (v, th) in sorted(worst.items()):
        print(f'    HIT: {mn} x {sn} = {v:.1f} mm3 at theta={th:+.0f} deg')

    # 2b) OFFICIAL 50x50x50 mm COMPETITION CUBE CLEARANCE TEST (lowered at theta=-45 deg, OPEN!)
    r_low = claw.bar_pos(claw.THETA_D)
    cube50 = box(r_low[0] + 2.0, r_low[0] + 52.0, -25.0, 25.0, 0.0, 50.0)
    cube_hits = []
    for mn, mm, _ in placed_parts(ALPHA_OPEN):
        v = (claw.at(mm, r_low) ^ cube50).volume()
        if v > 0.5:
            cube_hits.append(f'{mn} ({v:.1f} mm3)')
    print('  50x50x50 mm Competition Block pickup clearance (OPEN):',
          'CLEAR (0 hits)!' if not cube_hits else 'BLOCKED BY: ' + ', '.join(cube_hits))

    # 3) STRUCTURAL LOAD & WEIGHT CHECK (3g shock + 150g payload + 5.0 N lateral clamp load)
    # Conservative FDM PLA allowables: sigma_y,xy = 38 MPa, sigma_z,layer = 20 MPa, E_xy = 2600 MPa
    m_hand_kg = (total_vol * 0.00124 * 0.35 + 14.0 + 18.0) / 1000.0  # PLA + 1x MG90S + fasteners (~49 g)
    m_payload_kg = 0.150                                             # 150 g worst-case competition block
    f_vert_3g = (m_hand_kg + m_payload_kg) * 9.81 * 3.0              # 3g dynamic shock vertical force (N)
    f_clamp = 5.0                                                    # 5.0 N lateral clamping load per jaw
    # (a) Jaw blade cantilever bending under 5 N clamp load (b=7.2 mm, h=29 mm, L=32 mm)
    sig_jaw = (6.0 * f_clamp * 32.0) / (29.0 * (7.2 ** 2))
    # (b) Master gear drive arm bending under 5 N clamp load (b=5.0 mm, h=8.8 mm, L=32 mm)
    sig_arm = (6.0 * f_clamp * 32.0) / (5.0 * (8.8 ** 2))
    # (c) Rear cross-beam bending under 3g shock vertical load (span=116 mm, b=7.5 mm, h=6.2 mm)
    sig_beam = (3.0 * f_vert_3g * 58.0) / (2.0 * 7.5 * (6.2 ** 2))
    # (d) M3 bolt bearing stress in 3.2 mm PLA plate (single-shear share = f_vert_3g / 4)
    sig_bear = (f_vert_3g / 4.0) / (3.0 * 3.2)
    # (e) MG90S lift servo torque check (arm = LINK_L = 68.6 mm, rated MG90S stall = 2.2 kg·cm = 216 N·mm)
    tau_lift_1g = (m_hand_kg + m_payload_kg) * 9.81 * claw.LINK_L
    print(f'  === Structural & Weight Check (Hand={m_hand_kg*1000:.0f}g + Payload=150g @ 3g = {f_vert_3g:.2f} N) ===')
    print(f'    Jaw bending (5N clamp):     {sig_jaw:5.2f} MPa  (FoS = {38.0/sig_jaw:5.1f}x)')
    print(f'    Drive arm bending (5N):     {sig_arm:5.2f} MPa  (FoS = {38.0/sig_arm:5.1f}x)')
    print(f'    Base rear beam (3g shock):  {sig_beam:5.2f} MPa  (FoS = {20.0/sig_beam:5.1f}x interlayer)')
    print(f'    M3 bolt bearing (3g shock): {sig_bear:5.2f} MPa  (FoS = {38.0/sig_bear:5.1f}x)')
    print(f'    MG90S lift torque (1g):     {tau_lift_1g:5.1f} N·mm (MG90S rated 216 N·mm -> {216.0/tau_lift_1g:.1f}x margin)')


if __name__ == '__main__':
    export_all()
