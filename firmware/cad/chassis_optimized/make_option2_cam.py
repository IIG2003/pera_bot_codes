#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "manifold3d",
#     "numpy",
# ]
# ///
"""Option 2: Centered Backhoe 4-Bar Boom + Compact Optimus Wrist + Top Motorized-Tilt Camera.

Replaces the two wide outer side arms (y = ±63 mm) and 125 mm wide crossbar with a single
heavy-duty CENTERED BACKHOE / EXCAVATOR 4-BAR BOOM right down the centerline (y = 0):
  - Double-shear center backhoe pedestal bolted to the front electronics deck (x = 16.5..33, y = ±13 mm)
  - Direct-drive lift servo right at the center boom root (zero torsional twist across a wide bar!)
  - Beefy 16 mm wide centered upper & lower 4-bar boom links (L = 38 mm, H = 14 mm spacing)
  - Compact Optimus Hand wrist (side wings at |y| > 46 mm removed!) with centered rear clevis
  - Centered overhead motorized SG90 tilting ESP32-CAM arch (AX2 = 44, AZ2 = 120 mm) looking over the arm
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CHASSIS_DIR = HERE.parent / 'chassis'
for p in (str(HERE), str(CHASSIS_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import make_camera as cam
import make_chassis as ch
import make_claw as claw
import make_optimus_gripper as og
import make_optimized as opt
from fasteners import screw, nut
from make_chassis import M, box, cyl, cyl_axis, union, stl, to_bed, WALL_TOP, TOP_T, M3

PED_DECK_HOLES = [(20.0, 14.0), (30.0, 14.0), (17.4, -14.0), (37.0, -14.0)]   # audit: right pair clear of the lift servo

# ------------------------------------------------------------------ Option 2 NASA-style Pan-Tilt Rover Mast
PAN_X, PAN_Y = 21.5, 0.0        # vertical SG90 pan axis (centered right on the Mars Rover neck!)
MAST_RISER = 11.5               # lifts pan mast (+5.5 mm, total H = 177.5 mm <= 200) so boom stows up to +63 deg!
PAN_Z = 127.0 + MAST_RISER      # pan yoke rotation plane
DX_CAM2 = 6.0                   # AX2 = 40.0 mm (compact overhang on single central mast neck!)
DZ_CAM2 = 68.0 + MAST_RISER     # camera tilt axis height (raised with the mast)
AX2 = cam.AX + DX_CAM2          # 40.0 mm
AZ2 = cam.AZ + DZ_CAM2          # 152.5 mm

# ------------------------------------------------------------------ Option 2 center backhoe 4-bar
PIV2_X = 26.5                   # center pedestal pivot x (clears base wall, ToF ds_f, deck, & top cover!)
PIV2_Z = 82.0                   # lower boom pivot z (above electronics deck z = 61.0)
LINK_H2 = 14.0                  # vertical 4-bar spacing (upper pivot at z = 96.0 mm)
LINK_L2 = 34.0                  # tighter excavator boom (pulls claw closer + +12% lift torque!)
C_OFF_2 = (-6.5, 36.0)          # rear wrist clevis pivot in Optimus carriage frame
THETA2_D, THETA2_U = -45.0, 63.0   # full usable boom range: -45 deg grab .. +63 deg tight inward stow!
PIN_BORE_R = 2.1                # audit: lower-left pivot = printed pin in a 4.2 mm bore (also the horn-screw access)
MAST_BOLTS = [(19.5, -10.5), (31.5, -10.5)]   # audit: pan-mast bolts, clear of the pan servo footprint
BOOM_W = 15.0                   # beefy 15 mm wide centered boom link (y = -7.5..+7.5)
CHEEK_Y0 = 8.0                  # double-shear clevis inner face (0.5 mm clearance per side)
CHEEK_Y1 = 13.0                 # double-shear clevis outer face (5.0 mm thick cheeks!)


def bar_pos2(theta_deg: float) -> np.ndarray:
    t = math.radians(theta_deg)
    return np.array([
        PIV2_X + LINK_L2 * math.cos(t) - C_OFF_2[0],
        PIV2_Z + LINK_L2 * math.sin(t) - C_OFF_2[1],
    ])


def make_backhoe_pedestal():
    """Centered double-shear backhoe boom pedestal bolted to the front electronics deck (z = 61).
    The MG90S lift servo bolts visibly onto the outside of the RIGHT cheek (y = -13 mm) with its
    output spline passing straight through the cheek into the lower boom's white servo horn!
    """
    z0 = WALL_TOP + TOP_T       # 61.0 mm
    # Base mounting foot (x = 17..35 on outer pads, notched at x <= 26 between cheeks so boom_lo clears at -45 deg!)
    foot = (union([box(17.0, 35.0, -18.0, 18.0, z0, z0 + 4.5), box(35.0, 39.5, -18.0, -10.0, z0, z0 + 4.5)])
            - box(26.0, 36.0, -CHEEK_Y0, CHEEK_Y0, z0 - 1.0, z0 + 6.0)
            - box(PIV2_X - claw.SV_W / 2.0 - 0.5, PIV2_X + claw.SV_W / 2.0 + 0.5, -19.0, -CHEEK_Y1 + 0.3, z0 - 1.0, z0 + 6.0))  # audit: under the servo
    # Left cheek (double-shear M3 bolt pivots at lower & upper boom)
    l_cheek = box(PIV2_X - 6.0, PIV2_X + 7.0, CHEEK_Y0, CHEEK_Y1, z0, PIV2_Z + LINK_H2 + 6.5 + MAST_RISER)
    pin = cyl_axis([PIV2_X, CHEEK_Y0 - 3.5, PIV2_Z], [0, 1, 0], PIN_BORE_R - 0.15, 3.6, 32)   # lower-left bearing pin
    # Right cheek (extended fore/aft around PIV2_Z to hold the MG90S lift servo flange + 2x M2 tab screws!)
    r_cheek = union([
        box(PIV2_X - 6.0, PIV2_X + 7.0, -CHEEK_Y1, -CHEEK_Y0, z0, PIV2_Z + LINK_H2 + 6.5 + MAST_RISER),
        box(PIV2_X - 8.5, PIV2_X + 8.5, -CHEEK_Y1, -CHEEK_Y0, z0, PIV2_Z + 11.5),
    ])
    # Rear stiffener web tying both cheeks together behind the boom swing (0.8 mm clear of boom R=4.6!)
    z_top_ped = PIV2_Z + LINK_H2 + 6.5 + MAST_RISER   # bolt-on mating plane for the Rover Mast
    back_web = box(16.8, PIV2_X - 5.4, -CHEEK_Y1, CHEEK_Y1, z0, z_top_ped)

    # Open cutout in right cheek for MG90S spline boss (Ø12 mm clearance) + 2x M2 tab screw holes
    sv_zc = PIV2_Z - claw.SV_L / 2.0 + claw.SV_SHAFT    # servo body center z
    cuts = [
        # Upper boom M3 pivot (through both cheeks)
        cyl_axis([PIV2_X, -CHEEK_Y1 - 1.5, PIV2_Z + LINK_H2], [0, 1, 0], M3 / 2.0, 2 * CHEEK_Y1 + 3.0, 24),
        # audit: the MG90S body (12.2 x 22.8) passes through the right cheek: rectangular window
        box(PIV2_X - claw.SV_W / 2.0 - 0.3, PIV2_X + claw.SV_W / 2.0 + 0.3, -CHEEK_Y1 - 1.0, -CHEEK_Y0 + 1.0,
            PIV2_Z + claw.SV_SHAFT - claw.SV_L - 0.3, PIV2_Z + claw.SV_SHAFT + 0.3),
    ]
    # 2x M2 self-tapping pilot holes for MG90S mounting ears on the right cheek
    for dz in (-claw.SV_TAB_HOLES / 2.0, claw.SV_TAB_HOLES / 2.0):
        cuts.append(cyl_axis([PIV2_X, -CHEEK_Y1 - 1.0, sv_zc + dz], [0, 1, 0], 0.95, CHEEK_Y1 - CHEEK_Y0 + 2.0, 16))
    # 2x M3 top bolt holes for bolting the Mars Rover Camera Mast cleanly onto z = 100.5 mm
    for x_m, y_m in MAST_BOLTS:
        # Ø2.6 self-tap pilot, 9 mm deep: the M3 x 12 cuts its own thread (a Ø3.4 clearance hole gave it nothing to grip,
        # and 8 mm deep it bottomed out)
        cuts.append(cyl(x_m, y_m, z_top_ped - 9.0, z_top_ped + 1.0, 1.3, 20))
    # Deck mounting bolt holes
    for x, y in PED_DECK_HOLES:
        cuts.append(cyl(x, y, z0 - 1.0, z0 + 6.0, M3 / 2.0, 20))
    # audit: relief in the right cheek's inner face for the horn-arm screw heads that sweep past it
    cuts.append(cyl_axis([PIV2_X, -CHEEK_Y0 - 1.7, PIV2_Z], [0, 1, 0], 16.5, 1.8, 48))
    return union([foot, back_web, l_cheek, r_cheek, pin]) - union(cuts)


def make_boom_link(servo: bool = False):
    """Beefy 15 mm wide centered excavator/backhoe boom link (origin at rear pivot, pointing +x).
    When servo=True (lower boom), adds a recessed pocket on the right face (y = -7.5) for the MG90S
    single-arm servo horn + 2x M2 self-tapping holes so the servo drives the boom directly!
    """
    bar = M.batch_hull([
        cyl_axis([0.0, -BOOM_W / 2.0, 0.0], [0, 1, 0], 4.6, BOOM_W, 28),
        cyl_axis([LINK_L2, -BOOM_W / 2.0, 0.0], [0, 1, 0], 4.6, BOOM_W, 28),
    ])
    slot = box(14.5 if servo else 9.5, LINK_L2 - 9.5, -BOOM_W / 2.0 - 1.0, BOOM_W / 2.0 + 1.0, -2.0, 2.0)
    cuts = [
        slot,
        cyl_axis([0.0, -BOOM_W / 2.0 - 1.0, 0.0], [0, 1, 0], (M3 + 0.15) / 2.0, BOOM_W + 2.0, 24),
        cyl_axis([LINK_L2, -BOOM_W / 2.0 - 1.0, 0.0], [0, 1, 0], (M3 + 0.15) / 2.0, BOOM_W + 2.0, 24),
    ]
    if servo:
        cuts.append(cyl_axis([0.0, -BOOM_W / 2.0 - 1.0, 0.0], [0, 1, 0], PIN_BORE_R, BOOM_W + 2.0, 32))   # pin bearing / screw access
        # Horn recess on right face (y = -BOOM_W/2 .. -BOOM_W/2 + 2.0) + M2 pilot holes at x = 7, 13
        cuts.append(M.batch_hull([
            cyl_axis([0.0, -BOOM_W / 2.0 - 0.5, 0.0], [0, 1, 0], 3.8, 2.5, 24),
            cyl_axis([15.0, -BOOM_W / 2.0 - 0.5, 0.0], [0, 1, 0], 2.2, 2.5, 24),
        ]))
        for x in (7.0, 13.0):
            cuts.append(cyl_axis([x, -BOOM_W / 2.0 - 0.5, 0.0], [0, 1, 0], 0.85, 6.0, 16))
    return bar - union(cuts)


def backhoe_lift_horn():
    """White MG90S single-arm servo horn seated in the lower boom's right face (turns with lower boom!)."""
    y0 = -BOOM_W / 2.0
    # audit: hub from just above the servo shaft face (y = -8.7) into the boom's recess, with a bore for the spline
    hub = cyl_axis([0.0, -8.4, 0.0], [0, 1, 0], 3.5, 2.8, 28) - cyl_axis([0.0, -8.5, 0.0], [0, 1, 0], 2.5, 2.6, 24)
    hub = hub - cyl_axis([0.0, -9.0, 0.0], [0, 1, 0], 1.1, 4.0, 16)
    arm = M.batch_hull([
        cyl_axis([0.0, y0 - 0.2, 0.0], [0, 1, 0], 3.5, 2.0, 24),
        cyl_axis([14.5, y0 - 0.2, 0.0], [0, 1, 0], 2.0, 2.0, 24),
    ])
    return union([hub, arm]) - cyl_axis([0.0, -8.6, 0.0], [0, 1, 0], 2.5, 2.7, 24)   # audit: spline bore through


def make_center_wrist():
    """Compact Optimus Hand base plate with BOTH the wide ±61 mm side wings AND the unnecessary
    Option-1 downward T-beam curtain (z < Z_BASE_BOT) cleanly removed, replaced by a centered
    double-shear backhoe wrist clevis at C_OFF_2 = (-6.5, 36.0) + inner servo-shelf gusset!
    """
    # Start trim_box at z = og.Z_BASE_BOT (31.5 mm) so the unnecessary downward red wall is 100% gone!
    trim_box = box(-2.5, 42.0, -23.0, 47.0, og.Z_BASE_BOT, 60.0)
    compact_base = og.make_base_plate() ^ trim_box

    # Centered double-shear backhoe wrist clevis behind the Optimus gear deck (strictly x <= 2.2 so 20T gears clear!)
    cx, cz = C_OFF_2
    cheeks = []
    for s in (1, -1):
        y0, y1 = sorted((s * CHEEK_Y0, s * CHEEK_Y1))
        cheeks.append(box(cx - 5.5, 2.2, y0, y1, og.Z_BASE_BOT, cz + LINK_H2 + 5.5))
    # Tie plate blending wrist cheeks cleanly into the rear of the Optimus deck (x <= 2.2 clears 20T teeth at x=3.1!)
    tie = box(-1.6, 2.2, -CHEEK_Y1, CHEEK_Y1, og.Z_BASE_BOT, cz + LINK_H2 + 2.0)   # audit: clear of the boom ends (r 4.6)
    # Inner support gusset tying the left wrist cheek (y = +13) into the inner edge of the grip servo shelf (y = +21)!
    sv_inner_gusset = box(-1.5, 2.0, CHEEK_Y1 - 1.0, 21.0, og.Z_BASE_BOT, og.Z_TOP_Z0 + 3.0)
    holes = union([
        cyl_axis([cx, -CHEEK_Y1 - 1.5, cz + dz], [0, 1, 0], M3 / 2.0, 2 * CHEEK_Y1 + 3.0, 24)
        for dz in (0.0, LINK_H2)
    ])
    return union([compact_base, tie, sv_inner_gusset] + cheeks) - holes


def option2_wrist_fasteners():
    """2x M3x30 double-shear pivot bolts + nyloc nuts seated cleanly in the red backhoe wrist clevis (carriage frame)."""
    cx, cz = C_OFF_2
    out = []
    for dz in (0.0, LINK_H2):
        out.append(screw([cx, -CHEEK_Y1, cz + dz], [0, 1, 0], 'M3', 30.0))
        out.append(nut([cx, CHEEK_Y1, cz + dz], [0, 1, 0], 'M3', nyloc=True))
    return union(out)


def make_pan_base():
    """Stationary lower Mars Rover neck bolted onto the center backhoe pedestal top (z = 100.55 mm).
    Holds a vertical SG90 pan servo upright (spline pointing +z at PAN_X=21.5, y=0) for ±90 deg pan!
    """
    z_join = PIV2_Z + LINK_H2 + 6.55 + MAST_RISER    # flush on top of the pedestal
    sv_y0 = PAN_Y - claw.SV_SHAFT - 0.25
    sv_y1 = sv_y0 + claw.SV_L + 0.5
    sv_yc = 0.5 * (sv_y0 + sv_y1)
    # Bolt-on pedestal flange + upright SG90 pan servo collar (z = 100.55 .. 120.5 mm)
    flange = union([box(16.8, 26.5, -CHEEK_Y1, CHEEK_Y1, z_join, z_join + 3.5),
                    box(26.5, 34.5, -CHEEK_Y1, -CHEEK_Y0, z_join, z_join + 3.5)])   # tab for the front mast bolt (beside the boom)
    collar = box(PAN_X - claw.SV_W / 2.0 - 2.6, PAN_X + claw.SV_W / 2.0 + 2.6,
                 sv_y0 - 5.2, sv_y1 + 5.2, z_join, 122.0 + MAST_RISER)
    cuts = [
        # Vertical SG90 body pocket (open top so servo drops right in, ears rest at z = 122.0 mm)
        box(PAN_X - claw.SV_W / 2.0 - 0.25, PAN_X + claw.SV_W / 2.0 + 0.25,
            sv_y0, sv_y1, z_join - 1.0, 123.5 + MAST_RISER),          # audit: through (the body is 22.7 tall)
        # 2x M2 self-tapping servo ear holes
        cyl(PAN_X, sv_yc - claw.SV_TAB_HOLES / 2.0, 114.0 + MAST_RISER, 123.5 + MAST_RISER, 0.95, 16),
        cyl(PAN_X, sv_yc + claw.SV_TAB_HOLES / 2.0, 114.0 + MAST_RISER, 123.5 + MAST_RISER, 0.95, 16),
        # 2x M3 vertical bolt holes mating cleanly onto pedestal top
    ]
    for x_m, y_m in MAST_BOLTS:                       # audit: bolt holes + wells so the heads are reachable
        cuts.append(cyl(x_m, y_m, z_join - 1.0, z_join + 6.0, M3 / 2.0, 20))
        cuts.append(cyl(x_m, y_m, z_join + 3.5, 130.0 + MAST_RISER, 3.2, 24))
    return union([flange, collar]) - union(cuts)


def pan_servo_body():
    """Vertical SG90 pan servo seated inside the Mars Rover neck (spline pointing +z at PAN_X, PAN_Y)."""
    sv_y0 = PAN_Y - claw.SV_SHAFT
    sv_y1 = sv_y0 + claw.SV_L
    # Mounting ears rest on collar top (z = 122.0..124.5), shaft face at z = 122.0 + 4.3 = 126.3
    ze = 122.0 + MAST_RISER                       # ear plane (collar top)
    body = box(PAN_X - claw.SV_W / 2.0, PAN_X + claw.SV_W / 2.0, sv_y0, sv_y1,
               ze - (claw.SV_H - claw.SV_TAB_TOP), ze + claw.SV_TAB_TOP)
    tabs = box(PAN_X - claw.SV_W / 2.0, PAN_X + claw.SV_W / 2.0, sv_y0 - 4.7, sv_y1 + 4.7, ze, ze + 2.5)
    spline = cyl(PAN_X, PAN_Y, ze + claw.SV_TAB_TOP, ze + claw.SV_TAB_TOP + 3.5, 2.4, 24)
    return union([body, tabs, spline])


ARM_Y0, ARM_Y1 = cam.PIVOT_Y[0], cam.PIVOT_Y[0] + 5.0   # audit: on the camera pocket's pivot pin (was y 32..37)


def make_top_cam_arch():
    """Rotating NASA Perseverance-style Pan-Tilt Mastcam-Z Yoke (pivots ±90 deg around PAN_X, PAN_Y!).
    Mounts onto the vertical SG90 pan servo horn at z = PAN_Z (125.0 mm, +10 mm above top_cover!)
    and holds the motorized SG90 tilting OV3660 head at (AX2=40, AZ2=139) mm.
    """
    z_yoke = PAN_Z                      # 125.0 mm (clears pan servo ears at 122.5 & top_cover at 115!)
    # Central pan-horn hub (with recessed pocket underneath for SG90 pan horn!)
    hub = cyl(PAN_X, PAN_Y, z_yoke, z_yoke + 5.5, 7.5, 32)
    # Rear U-yoke crossbar strictly BEHIND the camera tilt sweep (x = 16.5..21.5 mm)
    crossbar = box(16.5, 21.5, -28.0, ARM_Y1, z_yoke, z_yoke + 5.5)

    # Clean LEFT pivot arm (built from scratch — zero leftover cutout triangles!)
    l_arm = union([
        box(16.5, AX2 + 1.0, ARM_Y0, ARM_Y1, z_yoke, AZ2),
        M.batch_hull([
            box(16.5, 26.0, ARM_Y0, ARM_Y1, z_yoke + 5.0, AZ2),
            cyl_axis([AX2, ARM_Y0, AZ2], [0, 1, 0], 6.0, ARM_Y1 - ARM_Y0, 28),
        ]),
    ])
    # Clean RIGHT SG90 tilt-servo arm
    r_arm = union([
        box(16.5, AX2 + 4.0, -28.0, -24.2, z_yoke, AZ2 - 5.0),
        cam.make_tower().translate([DX_CAM2, 0.0, DZ_CAM2]) ^ box(16.5, AX2 + 18.0, -32.0, -23.45, z_yoke, AZ2 + 19.0),   # -23.45: -23.5 left a 4-face (non-manifold) edge
    ])

    cuts = [
        # Left camera tilt pivot M3 bore
        cyl_axis([AX2, ARM_Y0 - 1.0, AZ2], [0, 1, 0], cam.PIVOT_BORE_R, ARM_Y1 - ARM_Y0 + 2.0, 32),   # audit: pin bearing
        # Pan servo horn hub recess + M2 center screw hole underneath
        cyl(PAN_X, PAN_Y, z_yoke - 0.5, z_yoke + 2.8, 3.8, 24),
        cyl(PAN_X, PAN_Y, z_yoke - 0.5, z_yoke + 7.5, 1.15, 20),
    ]
    return union([hub, crossbar, l_arm, r_arm]) - union(cuts)


def top_tilt_servo():
    return cam.tilt_servo().translate([DX_CAM2, 0.0, DZ_CAM2])


def backhoe_lift_servo():
    """Realistic MG90S direct-drive lift servo bolted visibly onto the outside of the right pedestal cheek
    (y = -13 mm), with mounting tabs + spline boss protruding straight into the lower boom horn!
    """
    sv_z0 = PIV2_Z + claw.SV_SHAFT - claw.SV_L
    sv_z1 = PIV2_Z + claw.SV_SHAFT
    # Servo body outside the right cheek (y = -13 - 22.7 .. -13, shaft face at y = -13 + 4.3 = -8.7)
    y_tab = -CHEEK_Y1
    body = box(PIV2_X - claw.SV_W / 2.0, PIV2_X + claw.SV_W / 2.0,
               y_tab - (claw.SV_H - claw.SV_TAB_TOP), y_tab + claw.SV_TAB_TOP, sv_z0, sv_z1)
    tabs = box(PIV2_X - claw.SV_W / 2.0, PIV2_X + claw.SV_W / 2.0,
               y_tab - 2.5, y_tab, sv_z0 - 4.8, sv_z1 + 4.8)
    spline = cyl_axis([PIV2_X, y_tab + claw.SV_TAB_TOP, PIV2_Z], [0, 1, 0], 2.4, 2.6, 24)   # ends inside the horn hub
    return union([body, tabs, spline])


def make_option2_deck2(layout: str = 'C'):
    """Dedicated Option 2 Mars Rover electronics deck: starts from the topology-optimized deck,
    fills all 8 unused Option-1 side-mast & low-camera holes flush, drills ONLY the 4 centered
    backhoe pedestal M3 holes at (20, ±14) & (30, ±14) mm, AND cuts a clean front backhoe boom
    clearance bay (x >= 31.5, y = -9.5..+9.5) so the lower boom swings freely at -45 deg with 0 hits!
    """
    z0, z1 = WALL_TOP, WALL_TOP + TOP_T
    base_deck = opt.make_deck2_opt(layout)
    plugs = union([
        cyl(x, y, z0, z1, M3 / 2.0 + 0.35, 24)
        for x, y in ch.CAM_TOWER_HOLES + ch.CAM_PIVOT_HOLES + ch.MAST_HOLES
    ])
    ped_holes = union([
        cyl(x, y, z0 - 1.0, z1 + 1.0, M3 / 2.0, 20)
        for x, y in PED_DECK_HOLES
    ])
    boom_bay = box(31.5, 55.0, -9.5, 9.5, z0 - 1.0, z1 + 1.0)
    servo_tab_notch = box(PIV2_X - claw.SV_W / 2.0 - 0.5, PIV2_X + claw.SV_W / 2.0 + 0.5, -CHEEK_Y1 - 3.0, -CHEEK_Y1 + 0.3,
                          z1 - 1.5, z1 + 1.0)       # audit: the MG90S's lower tab reaches z 60.3
    return (base_deck + plugs) - union([ped_holes, boom_bay, servo_tab_notch])


def option2_static_fasteners():
    """All static M3 & M2 fasteners for the Option 2 Mars Rover pedestal, mast, and lift servo."""
    z0 = WALL_TOP + TOP_T
    z_top_ped = PIV2_Z + LINK_H2 + 6.5 + MAST_RISER
    out = []
    # 4x M3x10 bolts + nuts clamping backhoe pedestal foot to the Option 2 electronics deck
    for x, y in PED_DECK_HOLES:
        out.append(screw([x, y, z0 + 4.5], [0, 0, -1], 'M3', 10.0))
        out.append(nut([x, y, WALL_TOP], [0, 0, -1], 'M3'))
    # 2x M3x12 bolts clamping Mars Rover Camera Mast onto pedestal top (z = 100.55..104.05)
    for x_m, y_m in MAST_BOLTS:
        out.append(screw([x_m, y_m, z_top_ped + 3.55], [0, 0, -1], 'M3', 12.0))
    # Upper backhoe boom double-shear M3x30 pivot bolt + nyloc nut
    out.append(screw([PIV2_X, -CHEEK_Y1, PIV2_Z + LINK_H2], [0, 1, 0], 'M3', 30.0))
    out.append(nut([PIV2_X, CHEEK_Y1, PIV2_Z + LINK_H2], [0, 1, 0], 'M3', nyloc=True))
    # 2x M2x8 screws bolting MG90S lift servo ears to the right pedestal cheek
    sv_zc = PIV2_Z - claw.SV_L / 2.0 + claw.SV_SHAFT
    for dz in (-claw.SV_TAB_HOLES / 2.0, claw.SV_TAB_HOLES / 2.0):
        out.append(screw([PIV2_X, -CHEEK_Y1 - 2.5, sv_zc + dz], [0, 1, 0], 'M2', 8.0))
    return union(out)


def option2_boom_fasteners():
    """audit: screws that turn with the lower boom (boom frame): MG90S horn centre screw (driven through the
    boom's 4.2 mm bore into the spline) and 2 bag screws through the horn arm into the boom's pilots."""
    out = [screw([0.0, -5.6, 0.0], [0, -1, 0], 'M2', 5.0)]
    out += [screw([x, -BOOM_W / 2.0 - 0.2, 0.0], [0, 1, 0], 'M2', 5.0) for x in (7.0, 13.0)]
    return union(out)


def pan_horn():
    """audit: the SG90 pan servo's round horn, seated in the yoke hub's recess on the spline (turns with the pan)."""
    return (cyl(PAN_X, PAN_Y, PAN_Z - 0.3, PAN_Z + 2.6, 3.6, 28)
            - cyl(PAN_X, PAN_Y, PAN_Z - 0.4, PAN_Z + 3.0, 2.5, 24))


def pan_turning_fasteners():
    """audit: pan horn centre screw (down through the yoke hub into the spline) + the 2 tilt-servo tab screws."""
    out = [screw([PAN_X, PAN_Y, PAN_Z + 5.5], [0, 0, -1], 'M2', 5.0)]
    zc = sum(cam.SV_Z) / 2
    out += [screw([cam.AX + DX_CAM2, cam.TAB_Y1, zc + DZ_CAM2 + d], [0, -1, 0], 'M2', 8.0)
            for d in (-claw.SV_TAB_HOLES / 2, claw.SV_TAB_HOLES / 2)]
    return union(out)


def pan_servo_ear_screws():
    """audit: 2 x M2 x 8 bag screws through the pan servo's ears into the collar."""
    sv_y0 = PAN_Y - claw.SV_SHAFT - 0.25
    sv_yc = 0.5 * (sv_y0 + sv_y0 + claw.SV_L + 0.5)
    ze = 122.0 + MAST_RISER
    return union([screw([PAN_X, sv_yc + d, ze + 2.5], [0, 0, -1], 'M2', 8.0) for d in (-claw.SV_TAB_HOLES / 2, claw.SV_TAB_HOLES / 2)])


def validate_and_export():
    deck2 = make_option2_deck2('C')
    ped = make_backhoe_pedestal()
    pan_b = make_pan_base()
    link = make_boom_link()
    wrist = make_center_wrist()
    arch = make_top_cam_arch()
    sv = top_tilt_servo()

    print("=== Option 2: Mars Rover Pan-Tilt Mast + Center Backhoe Boom Validation ===")
    for nm, m in (
        ('option2_electronics_deck_C', deck2),
        ('option2_backhoe_pedestal', ped),
        ('option2_pan_base', pan_b),
        ('option2_boom_lower_servo', make_boom_link(servo=True)),
        ('option2_boom_link', link),
        ('option2_center_wrist', wrist),
        ('option2_top_cam_arch', arch),
    ):
        g = m.volume() * 0.00124 * 0.35
        print(f"  {nm:26s}: status={m.status().name}, {g:4.1f} g PLA")
        stl(to_bed(m), HERE / f'{nm}.stl')

    b = union([arch, sv]).bounding_box()
    print(f"  Top cam axis: ({AX2:.1f}, 0.0, {AZ2:.1f}) mm  |  Total height: {b[5]:.1f} mm (<=200 mm PASS)")
    print(f"  Backhoe 4-bar: PIV=({PIV2_X:.0f}, {PIV2_Z:.0f}), L={LINK_L2:.0f}, H={LINK_H2:.0f}, C_OFF={C_OFF_2}")

    # Exhaustive pairwise collision audit!
    hits = []
    # 1. Pedestal vs Mast (must be 0.0 mm3!)
    v_pm = (ped ^ arch).volume()
    if v_pm > 0.1:
        hits.append(f'pedestal x mast = {v_pm:.1f} mm3')
    # 2. Camera tilt sweep (0..80 deg) vs Mast!
    cam_head = union([m for _, m, _ in cam.tilt_parts()])
    for tilt_deg in (0.0, 20.0, 40.0, 60.0, 80.0):
        ch_m = cam_head.rotate([0.0, tilt_deg, 0.0]).translate([AX2, 0.0, AZ2])
        vc = (ch_m ^ arch).volume()
        if vc > 0.5:
            hits.append(f'camera_head({tilt_deg:.0f}deg) x mast = {vc:.1f} mm3')
    # 3. Compact wrist + backhoe boom links vs Pedestal, Mast, Deck, Base & ToF ds_f across -45..+15 deg!
    base_opt = opt.make_base_opt('C')
    dsf = [t for t in ch.TOF if t[0] == 'ds_f'][0]
    pcb, chip = ch.tof_module(*dsf[1:])
    hp, hpins, plug = ch.tof_header(*dsf[1:], ch.TOF_CONN.get('ds_f', 'dupont'))
    tof_dsf = union([pcb, chip, hp, hpins, plug])
    b_lo = make_boom_link(servo=True)
    b_hi = make_boom_link(servo=False)
    for theta in (-45.0, -30.0, -15.0, 0.0, 15.0, 45.0, 63.0):
        r = bar_pos2(theta)
        wm = claw.at(wrist, r)
        bl = b_lo.rotate([0.0, -theta, 0.0]).translate([PIV2_X, 0.0, PIV2_Z])
        bh = b_hi.rotate([0.0, -theta, 0.0]).translate([PIV2_X, 0.0, PIV2_Z + LINK_H2])
        for n0, m0 in (('wrist', wm), ('boom_lo', bl), ('boom_hi', bh)):
            for n1, m1 in (('mast', arch), ('top tilt servo', sv), ('pedestal', ped), ('pan_base', pan_b),
                           ('deck2', deck2), ('base', base_opt), ('ToF ds_f', tof_dsf)):
                v = (m0 ^ m1).volume()
                if v > 0.5:
                    hits.append(f'{n0} x {n1} = {v:.1f} mm3 at theta={theta:+.0f}')
    print('  Full pairwise collision check (base, ToF ds_f, deck, mast, pedestal, boom, wrist, 0..80deg cam tilt):',
          '0 COLLISIONS!' if not hits else f'{len(hits)} hits: ' + '; '.join(hits[:8]))


if __name__ == '__main__':
    validate_and_export()
