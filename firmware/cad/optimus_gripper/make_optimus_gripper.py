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
    so both jaws stay 100.00% PARALLEL across the full stroke (34 mm closed .. 78 mm open)
  - Dual-profile jaws (serrated flat pad + shallow V-notch) for both 50 mm Cube & Ø50 mm Cylinder
  - Bolts directly to the existing 4-bar lift links (FRAME_Y = 58..61 mm, C_OFF, LINK_H = 12 mm)
    with ZERO modifications to the chassis, masts, camera, ToF, or QTR-8RC.

Coordinate frame (carriage frame): origin at bar centre, +x forward, +y left, +z up (mm).
"""
import math
import shutil
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CHASSIS_DIR = HERE.parent / 'chassis'
for p in (str(HERE), str(CHASSIS_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import manifold3d as m3d
from fasteners import screw, nut, washer
from make_chassis import M, box, cyl, cyl_axis, hull, union, stl, to_bed, M3
import make_claw as claw

# Realistic FDM PLA hole radii (for 0.4 mm nozzle, 0.2 mm layers)
R_M3_CLEAR = M3 / 2.0            # Ø3.30 mm — standard M3 clearance hole (base/bridge/ears)
R_M3_PIVOT = (M3 + 0.15) / 2.0   # Ø3.45 mm — free-spinning M3 pivot (gears/idlers/jaws)
R_M2_TAP   = 1.85 / 2.0          # Ø1.85 mm — M2 self-tapping pilot hole in PLA (servo tabs)
R_M2_CLEAR = 2.25 / 2.0          # Ø2.25 mm — M2 clearance (servo spline center screw)

OUT_DIR = HERE / 'optimus_gripper'
PERM_DIR = Path('/Users/kenura/projects/perabots/cad/optimus_gripper')

# ------------------------------------------------------------------ gear & 4-bar parameters
MOD = 1.25                   # gear module (mm) — crisp & strong on 0.4 mm nozzle
PA_DEG = 20.0                # standard 20 deg involute pressure angle
BACKLASH = 0.14              # total tooth thinning for smooth FDM PLA meshing (mm)
Z_PIN = 12                   # servo pinion teeth (R_p = 7.50 mm)
Z_MAS = 20                   # master gear teeth  (R_m = 12.50 mm)
R_PIN = 0.5 * MOD * Z_PIN    # 7.50 mm
R_MAS = 0.5 * MOD * Z_MAS    # 12.50 mm

# Pivot centers in carriage frame (x forward, y left)
X_MAS, Y_MAS = 29.0, R_MAS                           # (29.0, ±12.50) — exact 25.0 mm mesh
# Pinion meshes with Left Master (s=+1) at exact center distance R_PIN + R_MAS = 20.00 mm
PIN_ANG = math.radians(11.5)                         # slight inward offset behind Left Master
X_PIN = X_MAS - (R_PIN + R_MAS) * math.cos(PIN_ANG)  # 9.40 mm (completely clear of base!)
Y_PIN = Y_MAS - (R_PIN + R_MAS) * math.sin(PIN_ANG)  # 8.51 mm

# 4-bar parallelogram geometry (identical on L & R)
# Placed at x=46.5 so distance to Master center (29, 12.5) is 18.85 mm > R_tip(13.65) + boss(3.8) = 17.45 mm!
X_IDL, Y_IDL = 46.5, 5.5                             # front idler pivots on base nose
DX_PI = X_IDL - X_MAS                                # +17.5 mm
DY_PI = Y_IDL - Y_MAS                                # -7.0 mm (inward)
L_ARM = 32.0                                         # drive crank & idler link length

# Opening angle alpha (angle of drive arm from +x outward):
#   alpha = 16 deg -> inner jaw gap ~ 34 mm (tightly closed)
#   alpha = 32 deg -> inner jaw gap = 50.0 mm (nominal 50 mm Cube / Cylinder grip!)
#   alpha = 70 deg -> inner jaw gap ~ 77 mm (+27 mm clearance for easy approach!)
ALPHA_CLOSED = 16.0
ALPHA_GRIP = 32.0
ALPHA_OPEN = 70.0

# Z-stack (in carriage frame; carriage lowered has BAR_LOW z = 21 mm above floor)
# Placed at z = 14..30 mm so the underside MG90S clears the QTR-8RC line sensor cleanly!
Z_BASE_BOT = 14.0            # bottom of lower base plate (35 mm above floor when lowered)
Z_BASE_T = 3.2               # lower base plate thickness -> top at z = 17.2
Z_GEAR_Z0 = 17.5             # gear layer bottom (0.3 mm washer clearance)
Z_GEAR_T = 5.0               # gear & drive arm thickness -> top at z = 22.5
Z_IDL_Z0 = 23.0              # idler link layer bottom -> top at z = 26.2
Z_IDL_T = 3.2
Z_TOP_Z0 = 26.8              # upper bridge plate (sandwiches shafts for zero wobble)
Z_TOP_T = 3.0                # top at z = 29.8

# Jaw vertical span (hangs cleanly down to z = -12 mm => 9 mm above floor when lowered!)
Z_JAW_BOT = -12.0
Z_JAW_TOP = 17.0
JAW_PAD_INSET = 4.5          # inner gripping face sits 4.5 mm inside outer pivot line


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
    """12-tooth servo pinion gear (origin at gear center, z = 0..Z_GEAR_T)."""
    gear = extrude_poly(_involute_gear_2d(Z_PIN), 0.0, Z_GEAR_T)
    boss = cyl(0, 0, -1.8, Z_GEAR_T, 4.4, 32)  # hub for MG90S servo horn screw
    # MG90S spline press-fit bore + M2 center screw hole
    bore = cyl(0, 0, -2.5, 2.6, 2.45, 24)
    screw_h = cyl(0, 0, -2.5, Z_GEAR_T + 1.0, R_M2_CLEAR, 20)
    return union([gear, boss]) - union([bore, screw_h])


def make_master_gear(side: int = 1) -> m3d.Manifold:
    """20-tooth master drive gear + integrated 32 mm crank arm (origin at gear center).
    In local frame: crank arm points along +x; z = 0..Z_GEAR_T.
    """
    gear = extrude_poly(_involute_gear_2d(Z_MAS), 0.0, Z_GEAR_T)
    # Weight-saving spoke cutouts inside the gear web
    spokes = []
    for k in range(5):
        ang = math.radians(36.0 + k * 72.0)
        if abs(((ang + math.pi) % (2 * math.pi)) - math.pi) < 0.55:
            continue  # keep solid where crank arm attaches along +x
        spokes.append(cyl(6.6 * math.cos(ang), 6.6 * math.sin(ang), -1.0, Z_GEAR_T + 1.0, 2.1, 20))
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
    """Contoured Optimus parallel jaw (origin at OUTER drive-arm pivot, z = Z_JAW_BOT..Z_IDL_Z0).
    Inner gripping face is parallel to the x-axis with serrations + shallow V-notch for cylinders.
    """
    ix, iy = DX_PI, DY_PI                    # (+14.0, -7.0) for side=+1
    pad_y = -JAW_PAD_INSET                   # -4.5 mm rel. outer pivot

    # Clean CCW polygon for the jaw blade (contoured Optimus profile + shallow cylinder V-notch)
    # Bottom edge (inner gripping face along y = pad_y, left-to-right), then top edge (right-to-left)
    blade_pts = [
        (ix - 2.0, iy - 3.5),                # inner pivot rear-bottom
        (20.0, pad_y),                       # start of gripping pad
        (28.0, pad_y),
        (32.0, pad_y + 1.8),                 # shallow V-notch cradles Ø50 mm cylinder
        (36.0, pad_y),
        (44.0, pad_y),                       # pad tip bottom
        (45.5, pad_y + 3.0),                 # rounded nose
        (43.5, pad_y + 7.2),                 # pad tip top
        (20.0, pad_y + 7.5),                 # jaw shoulder top
        (ix + 1.0, iy + 4.5),                # inner pivot top
        (-3.5, 4.0),                         # outer pivot top
        (-3.5, -4.0),                        # outer pivot bottom
    ]
    # Top linkage bridge connecting outer pivot -> inner pivot -> jaw shoulder (sits just under gear arm)
    top_bridge = extrude_poly(blade_pts, Z_GEAR_Z0 - 5.5, Z_GEAR_Z0 - 0.5)
    # Lower gripping finger pad dropping down to Z_JAW_BOT (9 mm above floor when lowered!)
    pad_pts = [
        (19.0, pad_y),
        (28.0, pad_y),
        (32.0, pad_y + 1.8),
        (36.0, pad_y),
        (44.0, pad_y),
        (45.5, pad_y + 3.0),
        (43.5, pad_y + 7.2),
        (19.0, pad_y + 7.5),
    ]
    pad_drop = extrude_poly(pad_pts, Z_JAW_BOT, Z_GEAR_Z0 - 0.5)

    # Fine grip serrations along flat pad zones (CCW triangles)
    teeth = []
    for x0, x1 in ((20.0, 27.0), (36.5, 43.0)):
        x = x0
        while x <= x1:
            t_pts = [(x, pad_y + 0.1), (x + 0.8, pad_y - 0.7), (x + 1.6, pad_y + 0.1)]
            teeth.append(extrude_poly(t_pts, Z_JAW_BOT + 1.0, Z_GEAR_Z0 - 2.0))
            x += 2.0

    # Idler boss rising up cleanly to meet the idler link at Z_IDL_Z0
    idl_boss = cyl(ix, iy, Z_GEAR_Z0 - 5.5, Z_IDL_Z0 - 0.3, 4.2, 24)
    # M3 free-spinning pivot holes
    cuts = [
        cyl(0, 0, Z_JAW_BOT - 1.0, Z_IDL_Z0 + 2.0, R_M3_PIVOT, 24),
        cyl(ix, iy, Z_JAW_BOT - 1.0, Z_IDL_Z0 + 2.0, R_M3_PIVOT, 24),
    ]
    jaw = union([top_bridge, pad_drop, idl_boss] + teeth) - union(cuts)
    return jaw if side > 0 else jaw.mirror([0, 1, 0])


def make_base_plate() -> m3d.Manifold:
    """Optimus carriage base plate + drop-in side ears for the existing 4-bar lift links!
    Holds the single MG90S/SG90 grip servo cleanly underneath (zero dual-servo bulk!).
    """
    z0, z1 = Z_BASE_BOT, Z_BASE_BOT + Z_BASE_T
    # Contoured central Optimus deck (CCW, starts at x = 0.0 so it clears chassis base!)
    deck_pts = [
        (0.0, -24.0),
        (31.0, -23.0),
        (52.0, -10.0),
        (52.0, 10.0),
        (31.0, 23.0),
        (0.0, 24.0),
    ]
    deck = extrude_poly(deck_pts, z0, z1)

    # Rear cross-beam bridging out to the existing lift side frames (y = ±58..61 mm)
    # Kept flush at z0..z1 (14.0..17.2 mm) in the center so pinion/gears spin completely clear above it,
    # with stepped stiffening ribs outside y = ±24 mm!
    rear_beam = union([
        box(-1.5, 6.0, -claw.FRAME_Y[1], claw.FRAME_Y[1], z0, z1),
        box(-1.5, 6.0, 24.0, claw.FRAME_Y[1], z0, z1 + 4.0),
        box(-1.5, 6.0, -claw.FRAME_Y[1], -24.0, z0, z1 + 4.0),
    ])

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
        for dz in (0.0, claw.LINK_H):
            cuts.append(cyl_axis([claw.C_OFF[0], s * (claw.FRAME_Y[0] - 1.5) if s > 0 else -claw.FRAME_Y[1] - 1.5,
                                  claw.C_OFF[1] + dz], [0, 1, 0], R_M3_CLEAR, 7.0, 24))

    # MG90S / SG90 servo pocket underneath, shaft aligned at (X_PIN, Y_PIN)
    sv_x0, sv_x1 = X_PIN - claw.SV_W / 2 - 0.25, X_PIN + claw.SV_W / 2 + 0.25
    sv_y1 = Y_PIN + claw.SV_SHAFT + 0.25
    sv_y0 = sv_y1 - claw.SV_L - 0.5
    collar = box(sv_x0 - 2.5, sv_x1 + 2.5, sv_y0 - 4.5, sv_y1 + 4.5, z0 - 4.0, z1)
    cuts.append(box(sv_x0, sv_x1, sv_y0, sv_y1, z0 - 5.0, z1 + 1.0))
    sv_tab_yc = 0.5 * (sv_y0 + sv_y1)
    for dy in (-claw.SV_TAB_HOLES / 2, claw.SV_TAB_HOLES / 2):
        cuts.append(cyl(X_PIN, sv_tab_yc + dy, z0 - 5.0, z1 + 1.0, R_M2_TAP, 16))

    # Integral stepped spacer bosses on optimus_base so NO part floats in mid-air:
    # - At Idler pivots (X_IDL, ±Y_IDL): solid pillar rises from z1 (17.2) -> Z_IDL_Z0 - 0.3 (22.7)
    #   so both idler links rest directly on solid PLA bearing pads!
    # - At Master pivots (X_MAS, ±Y_MAS): 0.2 mm low-friction thrust pad under each 20T gear.
    bosses = []
    for s in (1, -1):
        bosses.append(cyl(X_IDL, s * Y_IDL, z1, Z_IDL_Z0 - 0.3, 3.8, 24))
        bosses.append(cyl(X_MAS, s * Y_MAS, z1, Z_GEAR_Z0 - 0.1, 4.6, 24))

    # Pinion hub clearance bore around (X_PIN, Y_PIN) so 12T pinion hub clears base deck cleanly
    cuts.append(cyl(X_PIN, Y_PIN, z0 - 1.0, z1 + 1.0, 5.0, 24))
    # Rear cross-beam stops at z1 (17.2) under gear sweep zone so gears & pinion have full clearance
    # M3 clearance pivot holes for both Master gears and both Idler links
    for s in (1, -1):
        cuts.append(cyl(X_MAS, s * Y_MAS, z0 - 1.0, Z_GEAR_Z0 + 1.0, R_M3_CLEAR, 24))
        cuts.append(cyl(X_IDL, s * Y_IDL, z0 - 1.0, Z_IDL_Z0 + 1.0, R_M3_CLEAR, 24))

    return union([deck, rear_beam, collar] + ears + bosses) - union(cuts)


def make_top_bridge() -> m3d.Manifold:
    """Upper sandwich plate with integral downward spacer bosses tying all 4 pivot bolts rigidly!
    When M3x20 + nyloc nuts are tightened, the bosses clamp solid while gears/idlers spin freely.
    """
    z0, z1 = Z_TOP_Z0, Z_TOP_Z0 + Z_TOP_T
    pts = [
        (18.0, -18.5),
        (51.5, -10.5),
        (51.5, 10.5),
        (18.0, 18.5),
    ]
    plate = extrude_poly(pts, z0, z1)
    # Downward integral spacer bosses reaching cleanly down to 0.3 mm above Master Gears & Idlers
    bosses = []
    for s in (1, -1):
        bosses.append(cyl(X_MAS, s * Y_MAS, Z_GEAR_Z0 + Z_GEAR_T + 0.3, z0, 4.6, 24))
        bosses.append(cyl(X_IDL, s * Y_IDL, Z_IDL_Z0 + Z_IDL_T + 0.3, z0, 4.2, 24))
    cuts = []
    for s in (1, -1):
        cuts.append(cyl(X_MAS, s * Y_MAS, Z_GEAR_Z0, z1 + 1.0, R_M3_CLEAR, 24))
        cuts.append(cyl(X_IDL, s * Y_IDL, Z_IDL_Z0, z1 + 1.0, R_M3_CLEAR, 24))
    return union([plate] + bosses) - union(cuts)


def grip_servo_body() -> m3d.Manifold:
    """Single MG90S/SG90 grip servo body (in carriage frame, mounted cleanly underneath base)."""
    sv_y1 = Y_PIN + claw.SV_SHAFT
    sv_y0 = sv_y1 - claw.SV_L
    top_z = Z_BASE_BOT + Z_BASE_T - claw.SV_TAB_TOP
    return box(X_PIN - claw.SV_W / 2, X_PIN + claw.SV_W / 2, sv_y0, sv_y1,
               top_z - claw.SV_H, top_z)


def optimus_carriage_fasteners() -> list[tuple[str, m3d.Manifold]]:
    """All realistic DIN M3 & M2 fasteners fixed to the Optimus carriage frame."""
    out = []
    z_top = Z_TOP_Z0 + Z_TOP_T
    z_bot = Z_BASE_BOT
    # 1. 4x M3x12 bolts + DIN 985 M3 nyloc nuts on the 4-bar lift link <-> Optimus side ears
    for s in (1, -1):
        for dz in (0.0, claw.LINK_H):
            y_out = s * claw.LINK_Y[1]
            y_in = s * claw.FRAME_Y[0]
            out.append(('M3×12 lift-ear pivot bolt',
                        screw([claw.C_OFF[0], y_out, claw.C_OFF[1] + dz], [0, -s, 0], 'M3', 12.0)))
            out.append(('M3 nyloc nut (lift ear)',
                        nut([claw.C_OFF[0], y_in, claw.C_OFF[1] + dz], [0, -s, 0], 'M3', nyloc=True)))
    # 2. 4x M3x20 sandwich bolts + M3 nyloc nuts (Master Gear L/R + Idler Base L/R)
    for px, py, tag in ((X_MAS, Y_MAS, 'master L'), (X_MAS, -Y_MAS, 'master R'),
                        (X_IDL, Y_IDL, 'idler L'), (X_IDL, -Y_IDL, 'idler R')):
        out.append((f'M3×20 pivot bolt ({tag})', screw([px, py, z_top], [0, 0, -1], 'M3', 20.0)))
        out.append((f'M3 nyloc nut ({tag})', nut([px, py, z_bot], [0, 0, -1], 'M3', nyloc=True)))
    # 3. 2x M2x8 MG90S servo tab screws + 1x M2x6 pinion center shaft screw
    sv_y1 = Y_PIN + claw.SV_SHAFT + 0.25
    sv_y0 = sv_y1 - claw.SV_L - 0.5
    sv_tab_yc = 0.5 * (sv_y0 + sv_y1)
    for dy in (-claw.SV_TAB_HOLES / 2, claw.SV_TAB_HOLES / 2):
        out.append(('M2×8 servo tab screw', screw([X_PIN, sv_tab_yc + dy, Z_BASE_BOT + Z_BASE_T], [0, 0, -1], 'M2', 8.0)))
    out.append(('M2×6 pinion shaft screw', screw([X_PIN, Y_PIN, Z_GEAR_Z0 + Z_GEAR_T], [0, 0, -1], 'M2', 6.0)))
    return out


def optimus_jaw_fasteners(side: int = 1) -> m3d.Manifold:
    """2x M3x14 bolts + 2x M3 nyloc nuts in jaw-local frame (moves cleanly with each parallel jaw!)."""
    ix, iy = DX_PI, side * DY_PI
    parts = [
        # Outer pivot: Drive Arm (top at Z_GEAR_Z0+Z_GEAR_T) -> Jaw bridge (bot at Z_GEAR_Z0-5.5)
        screw([0.0, 0.0, Z_GEAR_Z0 + Z_GEAR_T], [0, 0, -1], 'M3', 14.0),
        nut([0.0, 0.0, Z_GEAR_Z0 - 5.5], [0, 0, -1], 'M3', nyloc=True),
        # Inner pivot: Idler Link (top at Z_IDL_Z0+Z_IDL_T) -> Jaw boss (bot at Z_GEAR_Z0-5.5)
        screw([ix, iy, Z_IDL_Z0 + Z_IDL_T], [0, 0, -1], 'M3', 18.0),
        nut([ix, iy, Z_GEAR_Z0 - 5.5], [0, 0, -1], 'M3', nyloc=True),
    ]
    return union(parts)


# ------------------------------------------------------------------ world placement helper
def placed_parts(alpha_deg: float = ALPHA_GRIP) -> list[tuple[str, m3d.Manifold, str]]:
    """Return all Optimus gripper parts positioned in carriage frame at opening angle alpha_deg."""
    a = math.radians(alpha_deg)
    # Tooth phase alignment:
    # Master L rotates by +alpha_deg; Master R rotates by -alpha_deg + 180/Z_MAS (half-tooth offset)
    # Pinion meshes with Master L along PIN_ANG: ratio -Z_MAS/Z_PIN
    pin_deg = -alpha_deg * (Z_MAS / Z_PIN) + 180.0 / Z_PIN
    mas_r_phase = 180.0 / Z_MAS

    out = [
        ('optimus base', make_base_plate(), '#d63031'),
        ('optimus top bridge', make_top_bridge(), '#d63031'),
        ('optimus grip servo (MG90S)', grip_servo_body(), '#3a3f48'),
        ('optimus pinion (12T)',
         make_pinion().rotate([0, 0, pin_deg]).translate([X_PIN, Y_PIN, Z_GEAR_Z0]), '#e5e7eb'),
        ('optimus master gear L (20T)',
         make_master_gear(1).rotate([0, 0, alpha_deg]).translate([X_MAS, Y_MAS, Z_GEAR_Z0]), '#f1f5f9'),
        ('optimus master gear R (20T)',
         make_master_gear(-1).rotate([0, 0, -alpha_deg + mas_r_phase]).translate([X_MAS, -Y_MAS, Z_GEAR_Z0]), '#f1f5f9'),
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
    PERM_DIR.mkdir(parents=True, exist_ok=True)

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
        shutil.copy2(p_tmp, PERM_DIR / f'{name}.stl')
        print(f'  {name:20s}  status={st.name:7s}  vol={vol:7.1f} mm3  ({vol*0.00124*0.35:4.1f} g)  '
              f'dims={dims[0]:.1f}x{dims[1]:.1f}x{dims[2]:.1f} mm')

    # Kinematic & clearance check
    for label, deg in (('CLOSED', ALPHA_CLOSED), ('GRIP 50mm', ALPHA_GRIP), ('OPEN', ALPHA_OPEN)):
        a = math.radians(deg)
        gap = 2.0 * (Y_MAS + L_ARM * math.sin(a) - JAW_PAD_INSET)
        reach = X_MAS + L_ARM * math.cos(a) + 52.0
        print(f'  [{label:9s}] alpha={deg:4.1f} deg -> parallel jaw gap = {gap:5.1f} mm, tip reach = {reach:5.1f} mm')

    # 1) INTERNAL SELF-COLLISION CHECK across full grip stroke (16..70 deg)
    # (Skip intentional gear-tooth contact pairs: Pinion<->MasterL and MasterL<->MasterR)
    mesh_pairs = {
        frozenset(('optimus pinion (12T)', 'optimus master gear L (20T)')),
        frozenset(('optimus master gear L (20T)', 'optimus master gear R (20T)')),
    }
    int_hits = {}
    for deg in (ALPHA_CLOSED, ALPHA_GRIP, 50.0, ALPHA_OPEN):
        pp = placed_parts(deg)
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
    print('  Internal self-collision (16..70 deg):', '0 COLLISIONS!' if not int_hits else f'{len(int_hits)} hits:')
    for (n1, n2), (v, d) in sorted(int_hits.items()):
        print(f'    SELF-HIT: {n1} x {n2} = {v:.2f} mm3 at alpha={d:.0f} deg')

    # 2) EXTERNAL COLLISION CHECK against full robot across lift sweep (-45..+45 deg) at OPEN & CLOSED
    scene = claw.static_scene('A')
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
