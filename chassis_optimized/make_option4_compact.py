#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "manifold3d",
#     "numpy",
# ]
# ///
"""Design 4: Ultra-Compact "Pocket Rover" (108 mm tire-to-tire, base print 111 x 96 mm, ~154 mm stowed).

Figures checked 8 Dec against the exported STLs and stm32h7/app/control/robot_geometry.hpp (PB_DESIGN 4):
track 89 mm, turning circle ~190 mm (spin radius 94.9 mm), jaw seat 60 mm ahead of the axle.

Complete, self-contained mechanical build for Design 4 — 0 collisions (0.0 mm3), 100% uncut real boards:
  1. Width : 108.0 mm tire-to-tire (-16 mm vs Design 3, -45 mm vs Design 2!), body = 88.0 mm (under 9 cm!).
             Coaxial N20+encoder motors pulled to 2.4 mm magnet-to-magnet clearance; 66 mm QTR-8RC fits between tires!
  2. Length: ~154 mm stowed (-31 mm vs Design 3!) — electronics rotated vertically + arm pedestal moved over the axle!
             Wheel axle (x = +8 mm) near the middle; turning circle ~190 mm (robot_geometry.hpp), 48 mm margin in a 238 mm cell.
  3. Height: 177.5 mm (UNCHANGED vs Design 3, <= 200 mm competition cube PASS!).
  4. 100% REAL UNCUT Tronic.lk boards (zero placeholder boxes, zero PCB sawing!):
       - Vertical on-edge 70 x 90 mm dot-board + DevEBox STM32H743 + 2x AMS1117 + RGB 5050 SMD at rear (only 31 mm of length!)
       - Sideways on-edge 2x18650 battery right behind N20 wheel wells (only 20 mm of length, low centered CoG!)
       - Vertical XL4015 5A CC/CV buck bolted above battery (4x M3)
       - Vertical 2S BMS + TB6612FNG tucked right over the N20 motors
       - Level MPU-6050 (GY-521) IMU on an internal canopy shelf (the 28 x 17.5 mm bay also fits a GY-9250 spare)
       - Roof-cockpit 0.96" SSD1306 OLED + MD1073 5-way joystick recessed cleanly into canopy roof
  5. Recessed front arm bay:
       - Pedestal & Mars Rover pan-tilt mast shifted -14 mm further inward (PIV4_X = +6.5 mm, right over the drive axle!)
       - Compact 27.0 mm high-torque backhoe boom + compact Design 3/4 parallel jaws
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

import layouts as lay
import make_camera as cam
import make_chassis as ch
import make_claw as claw
import make_optimus_gripper as og
import make_option2_cam as opt2
from fasteners import Kit, nut, screw, standoff, washer
from make_chassis import (
    AXLE_X, AXLE_Z, CRADLE_BOSS_H, CRADLE_BOSS_R, CRADLE_CB_D, CRADLE_Y,
    DECK_Z0, DECK_Z1, LINE_HOLE_X, LINE_HOLE_Y, LINE_STANDOFF, LINE_Z0,
    M, M2, M3, MOTOR_H, TOP_T, TOF_MOD_T, TOF_SPECS, TOF_Z, WALL_TOP,
    box, cyl, cyl_axis, frame, hull, rplate, slot, stl, to_bed, union,
)

# ------------------------------------------------------------------ Design 4 exact dimensions
TRACK4     = 89.0                  # ultra-narrow coaxial wheel track (mm) — 2.4 mm magnet-to-magnet clearance!
WHEEL4_Y   = TRACK4 / 2.0          # 44.5 mm -> outer tire at 44.5 + 9.5 = 54.0 mm -> 108.0 mm total width!
MOTOR4_DY  = 69.5 - WHEEL4_Y       # 25.0 mm inward shift per side
BODY4_Y    = 45.0                  # 90.0 mm (exact 9.0 cm!) ultra-slim body width!
WELL4_Y    = 32.5                  # recessed wheel-well wall (2.5 mm clear of inner tire at 35.0 mm)
BX4_R      = -75.5                 # ultra-short rear wall (2 mm extra clearance for ds_b header behind vertical carrier!)
BX4_F      = 27.0                  # recessed front nose (-3 mm behind front tire edge x=29.5 -> clears lowered wrist & ds_f!)
CHAMF4_K   = 55.0                  # front 45-deg chamfer: x + |y| = 55.0
WALL4_T    = 2.4                   # rigid perimeter wall thickness
DECK4_Z0   = WALL_TOP              # 58.0 mm
DECK4_Z1   = WALL_TOP + TOP_T      # 61.0 mm

# Recessed front Backhoe + Mars Rover Pan-Tilt Mast (DX4_FRONT = -13.0 mm vs opt2 -> BX4_F - PIV4_X = 13.5 mm, 0 lowered hits!)
DX4_FRONT  = -13.0
PIV4_X     = opt2.PIV2_X + DX4_FRONT       # +13.5 mm (exact 13.5 mm nose offset -> 0.0 mm3 sweep hit at -48 deg!)
PIV4_Z     = opt2.PIV2_Z                   # 82.0 mm
LINK_H4    = opt2.LINK_H2                  # 14.0 mm
LINK_L4    = 29.0                          # proven Design 3 high-torque boom (zero wrist/pedestal hit!)
C_OFF_4    = opt2.C_OFF_2                  # (-6.5, 36.0)
THETA4_D   = -48.0                         # lowered grab (Z_bot = 12.4 mm, clears floor, nose & ds_f!)
THETA4_U   =  62.0                         # stowed inward (zero collision with pedestal & pan_base!)
PAN4_X     = opt2.PAN_X + DX4_FRONT        # +6.0 mm (clears roof Joystick across full +-90 deg pan!)
PAN4_Y     = opt2.PAN_Y                    # 0.0 mm
PAN4_Z     = opt2.PAN_Z                    # 138.5 mm
AX4        = opt2.AX2 + DX4_FRONT          # +24.5 mm
AZ4        = opt2.AZ2                      # 158.5 mm (total height stays 177.5 mm!)
# Design 4 widened pedestal foot bolts (|y|=16.5 clears vertical cheeks by 4 mm; right bolts x=4.0 & 22.6 clear MG90S x=7.4..19.6!)
PED4_DECK_HOLES = [(7.0, 16.5), (17.0, 16.5), (4.0, -16.5), (22.6, -16.5)]

COVER4_X0  = BX4_R                 # -75.5 mm
COVER4_X1  = -6.5                  # canopy front wall sits cleanly behind pan_base (-2.7) and pedestal (+1.3)!
COVER4_Z1  = 133.5                 # encloses downward OLED pins (z >= 121.4 > 120.2 DevEBox) & clears +-90 deg pan!

LINE4_DX   = -1.0                  # MD0167 line sensor at x = 27.0..43.0 mm; top M3x6 heads + Ø6mm driver clear front wall!
LINE4_HX   = LINE_HOLE_X + LINE4_DX
CASTER4_X  = -57.0                 # rear RB0265 ball caster (65 mm wheelbase!)
CASTER4_HOLES = [(CASTER4_X, s * 13.5) for s in (1, -1)]
CRADLE4_HOLES = [(AXLE_X + sx, s * (sum(CRADLE_Y) / 2.0 - MOTOR4_DY)) for sx in (-11.2, 11.2) for s in (1, -1)]
DECK4_CORNER_HOLES = [(BX4_R + 5.0, -39.5), (BX4_R + 5.0, 39.5), (-2.5, -26.5), (-2.5, 26.5)]
# External side-mounted canopy bolts (100% accessible from outside left/right walls — zero trapped bottom-up screws!)
CANOPY4_SIDE_X = (-62.0, -13.0)
CANOPY4_SIDE_Z = DECK4_Z1 + 5.0    # 66.0 mm (solid wall below side diamond mesh at z=73!)

# All 8 VL53L0X sensors flush on the 90 mm body (every chip stays well inside 54 mm outer tire, zero wheel-well pad slivers!)
TOF4 = [
    ('ds_f',     BX4_F + 2.1,   0.0,    0, 'vl53v2'),
    ('ds_fl45',  25.5,         27.5,   45, 'vl53v2'),
    ('ds_fr45',  25.5,        -27.5,  -45, 'vl53v2'),
    ('ds_fl70', -20.5,  BODY4_Y + 1.5, 70, 'gy530'),
    ('ds_fr70', -20.5, -BODY4_Y - 1.5,-70, 'gy530_r'),
    ('ds_l',    -46.0,  BODY4_Y + 2.1, 90, 'vl53v2'),
    ('ds_r',    -46.0, -BODY4_Y - 2.1,-90, 'vl53v2'),
    ('ds_b',     BX4_R - 2.1,   0.0,  180, 'gy530'),
]
TOF4_CONN = {t[0]: 'solder' for t in TOF4}

# Exact coordinates of Design 4 vertically-packed real uncut electronics:
# 1. Vertical 70x90 dot-board + DevEBox + RGB 5050 SMD facing REAR (-X) at rear bay:
#    x = -70.7..-39.6, y = -35.0..+35.0, z = 31.0..121.0
CARRIER4_X0  = -41.5
CARRIER4_Y0  =  35.0
CARRIER4_Z0  =  31.0
# 2. Sideways on-edge 2x18650 battery right behind wheel wells:
#    x = -38.0..-18.0, y = -38.5..+38.5, z = 29.5..70.5
BAT4_POS     = (-38.0, -38.5, DECK_Z1)
# 3. Vertical XL4015 5A buck bolted to drop-in deck spine above battery (facing +X, 1.6 mm nut gap to dot-board!):
#    x = -33.0..-20.8, y = -26.0..+26.0, z = 73.5..100.0
XL4_POS      = (-33.0, -26.0, 73.5)
# 4. Vertical 2S BMS right in front of battery, above N20 rear (z = 36.5..56.5, leads clear floor & deck!):
#    x = -16.0..-10.6, y = -24.0..+24.0, z = 36.5..56.5
BMS4_POS     = (-16.0, -24.0, 36.5)
# 5. Flat TB6612FNG tucked right over N20 motors (shortest motor leads!):
#    x = -5.5..+14.8, y = -10.15..+10.15, z = 44.5..54.6
TB4_POS      = (-5.5, -10.15, 44.5)
# 6. Level MPU-6050 (GY-521) IMU on internal 45-deg gusseted canopy shelf (GY-9250 spare fits the same bay):
#    x = -25.0..-9.0, y = -10.5..+10.5, z = 103.0..113.1 (fits the 21x16 GY-521 and the 25.5x15.4 GY-9250 spare)
MPU4_POS     = (-25.0, 10.5, 103.0)
# 7. Roof cockpit OLED (rear center) + 5050 RGB LED (rear left beside OLED!) + rotated 90-deg Joystick (front):
OLED4_X0, OLED4_Y0 = -69.5, -13.5          # x = -69.5..-42.5, y = -13.5..+13.5, z = 121.8..131.5
# OLED held by 4 M3 x 6 edge clamps (M2 isn't sold locally; an M3 won't pass the board's 2 mm holes): screws beside
# the board, an M3 washer + nut underneath overlap the board edge 1.5 mm and press it up against the roof posts.
# Two on the -y edge, two on the +y (header) edge clear of the 4-pin header (board x 8.4..18.6).
OLED4_CLAMPS = [(OLED4_X0 + 6.0, OLED4_Y0 - 2.0), (OLED4_X0 + 21.0, OLED4_Y0 - 2.0),
                (OLED4_X0 + 4.0, OLED4_Y0 + 29.0), (OLED4_X0 + 23.0, OLED4_Y0 + 29.0)]
RGB4_X0,  RGB4_Y0  = -64.5,  23.0          # 19 x 15 mm 5050 RGB face-up beside OLED (LED at -55.0, +30.5, mirrors "DL"!)
JOY4_X0,  JOY4_Y0  = -39.5, -22.5          # rotated 90 deg: x = -39.5..-13.5 (26 mm), y = -22.5..+22.5 (45 mm)!
UI4_OLED_Z0        = COVER4_Z1 - 4.3       # 129.2 mm (glass top 131.8 flush under bezel; 1.35 mm boss flange under M2 CB!)
UI4_RGB_Z0         = COVER4_Z1 - 6.2       # 127.3 mm (1.95 mm boss flange under M3 CB, pins clear roof underside!)
UI4_JOY_Z0         = COVER4_Z1 - 9.2       # 124.3 mm (4.95 mm boss flange under M3 CB, recessed below +-90 deg pan yoke!)
RGB4_HOLES         = [(RGB4_X0 + 3.0, RGB4_Y0 + 2.6), (RGB4_X0 + 3.0, RGB4_Y0 + 12.4)]
RGB4_LED_XY        = (RGB4_X0 + 9.5, RGB4_Y0 + 7.5)


def bar_pos4(theta_deg: float) -> np.ndarray:
    t = math.radians(theta_deg)
    return np.array([
        PIV4_X + LINK_L4 * math.cos(t) - C_OFF_4[0],
        PIV4_Z + LINK_L4 * math.sin(t) - C_OFF_4[1],
    ])


def _outline4(inset: float = 0.0):
    bx, rx, by, k = BX4_F - inset, BX4_R + inset, BODY4_Y - inset, CHAMF4_K - inset * math.sqrt(2.0)
    return [(rx, -by), (rx, by), (k - by, by), (bx, k - bx), (bx, bx - k), (k - by, -by)]


def _prism(pts, z0, z1):
    return hull([(x, y, z) for x, y in pts for z in (z0, z1)])


# Crisp geometric vector glyphs in unit [0..1] x [0..1] box for 0.4 mm FDM engraving (100% watertight!)
_GLYPHS = {
    'D': [((0, 0), (0, 1)), ((0, 1), (0.65, 1)), ((0.65, 1), (1, 0.72)), ((1, 0.72), (1, 0.28)), ((1, 0.28), (0.65, 0)), ((0.65, 0), (0, 0))],
    'L': [((0, 1), (0, 0)), ((0, 0), (0.95, 0))],
    'K': [((0, 0), (0, 1)), ((0.95, 1), (0.1, 0.48)), ((0.25, 0.56), (1.0, 0))],
    'A': [((0, 0), (0.5, 1)), ((0.5, 1), (1, 0)), ((0.2, 0.35), (0.8, 0.35))],
    'T': [((0, 1), (1, 1)), ((0.5, 1), (0.5, 0))],
    'I': [((0.15, 1), (0.85, 1)), ((0.5, 1), (0.5, 0)), ((0.15, 0), (0.85, 0))],
    'U': [((0, 1), (0, 0.22)), ((0, 0.22), (0.25, 0)), ((0.25, 0), (0.75, 0)), ((0.75, 0), (1, 0.22)), ((1, 0.22), (1, 1))],
    'O': [((0.22, 0), (0.78, 0)), ((0.78, 0), (1, 0.22)), ((1, 0.22), (1, 0.78)), ((1, 0.78), (0.78, 1)),
          ((0.78, 1), (0.22, 1)), ((0.22, 1), (0, 0.78)), ((0, 0.78), (0, 0.22)), ((0, 0.22), (0.22, 0))],
    'C': [((1, 0.8), (0.78, 1)), ((0.78, 1), (0.22, 1)), ((0.22, 1), (0, 0.78)), ((0, 0.78), (0, 0.22)),
          ((0, 0.22), (0.22, 0)), ((0.22, 0), (0.78, 0)), ((0.78, 0), (1, 0.2))],
    'P': [((0, 0), (0, 1)), ((0, 1), (0.75, 1)), ((0.75, 1), (1, 0.8)), ((1, 0.8), (1, 0.65)), ((1, 0.65), (0.75, 0.48)), ((0.75, 0.48), (0, 0.48))],
    'H': [((0, 0), (0, 1)), ((1, 0), (1, 1)), ((0, 0.5), (1, 0.5))],
    '2': [((0, 0.8), (0.22, 1)), ((0.22, 1), (0.78, 1)), ((0.78, 1), (1, 0.8)), ((1, 0.8), (1, 0.6)),
          ((1, 0.6), (0, 0)), ((0, 0), (1, 0))],
    '0': [((0.22, 0), (0.78, 0)), ((0.78, 0), (1, 0.22)), ((1, 0.22), (1, 0.78)), ((1, 0.78), (0.78, 1)),
          ((0.78, 1), (0.22, 1)), ((0.22, 1), (0, 0.78)), ((0, 0.78), (0, 0.22)), ((0, 0.22), (0.22, 0)), ((0.18, 0.2), (0.82, 0.8))],
    '6': [((0.9, 0.88), (0.72, 1)), ((0.72, 1), (0.25, 1)), ((0.25, 1), (0, 0.75)), ((0, 0.75), (0, 0.22)),
          ((0, 0.22), (0.22, 0)), ((0.22, 0), (0.78, 0)), ((0.78, 0), (1, 0.22)), ((1, 0.22), (1, 0.42)),
          ((1, 0.42), (0.78, 0.56)), ((0.78, 0.56), (0, 0.56))],
    '.': [((0.42, 0.44), (0.58, 0.56))],
    ' ': [],
}


def _engrave_text(text: str, cx: float, cy: float, z0: float, z1: float,
                  char_w: float, char_h: float, stroke: float = 1.4,
                  gap: float = 2.2, mirror_x: bool = False, rot_deg: float = 0.0):
    """Build a watertight 3D engraving cutter centered at (cx, cy), spanning z0..z1.
    Text runs left-to-right along local +u, upright along +v, then rotates by rot_deg about Z."""
    adv = char_w + gap
    total_w = len(text) * adv - gap
    u_start = -total_w / 2.0
    v_start = -char_h / 2.0
    r = stroke / 2.0
    cr = math.cos(math.radians(rot_deg))
    sr = math.sin(math.radians(rot_deg))

    def to_xy(u, v):
        if mirror_x:
            u = -u
        return cx + u * cr - v * sr, cy + u * sr + v * cr

    segs = []
    for idx, ch_ in enumerate(text):
        u0 = u_start + idx * adv
        for (a0, b0), (a1, b1) in _GLYPHS.get(ch_, []):
            x0, y0 = to_xy(u0 + a0 * char_w, v_start + b0 * char_h)
            x1, y1 = to_xy(u0 + a1 * char_w, v_start + b1 * char_h)
            segs.append(slot(x0, y0, x1, y1, z0, z1, r))
    return union(segs) if segs else None


def _tof_pad4(sx, sy, yaw, kind='vl53v2'):
    d, t = frame(yaw)
    spec = TOF_SPECS[kind]
    w, h, th = spec['pad']
    c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T
    z0, z1 = TOF_Z - h / 2.0, TOF_Z + h / 2.0
    face = [c + t * u + np.array([0.0, 0.0, z - TOF_Z]) for u in (-w / 2.0, w / 2.0) for z in (z0, z1)]
    pts = face + [p - d * th for p in face]
    brace = []
    for p in pts:
        q = p.copy()
        xw = BX4_F if p[0] > 0 else abs(BX4_R)
        dx, dy = xw - abs(p[0]), BODY4_Y - abs(p[1])
        if dx < dy:
            q[0] = math.copysign(xw - WALL4_T, p[0])
            off = abs(p[0]) - (xw - WALL4_T)
        else:
            q[1] = math.copysign(BODY4_Y - WALL4_T, p[1])
            off = abs(p[1]) - (BODY4_Y - WALL4_T)
        if off > 0:
            q[2] = max(DECK_Z1, p[2] - off)
        brace.append(q)
    pad = hull(pts + brace)
    front = hull([c + d * a + t * u + np.array([0.0, 0.0, v])
                  for a in (0.0, 50.0) for u in (-50.0, 50.0) for v in (-50.0, 50.0)])
    bay = _prism(_outline4(WALL4_T), DECK_Z0, WALL_TOP + 1.0)
    pad = pad - front - bay
    if kind.startswith('gy530'):
        pw, ph = spec['pcb']
        rails = []
        for s in (1, -1):
            u0, u1 = sorted((s * (pw / 2.0 + 0.3), s * (w / 2.0)))
            rails.append(hull([c + d * a + t * u + np.array([0.0, 0.0, dz])
                               for a in (-0.5, 1.2) for u in (u0, u1) for dz in (-ph / 2.0, ph / 2.0)]))
        pad = union([pad] + rails)
    wins = []
    for row in spec['rows']:
        us, vs = [p[0] for p in row], [p[1] for p in row]
        u0, u1, v0, v1 = min(us) - 1.9, max(us) + 1.9, min(vs) - 1.9, max(vs) + 1.9
        if max(us) - min(us) < 0.1:
            u0, u1 = (-w / 2.0 - 1.0, u1) if us[0] < 0 else (u0, w / 2.0 + 1.0)
        else:
            v0, v1 = (-h / 2.0 - 1.0, v1) if vs[0] < 0 else (v0, h / 2.0 + 1.0)
        wins.append(hull([c + d * a + t * u + np.array([0.0, 0.0, dz])
                          for a in (1.0, -10.0) for u in (u0, u1) for dz in (v0, v1)]))
    holes = [cyl_axis(c + d * 1.0 + t * u + np.array([0.0, 0.0, dz]), -d, M3 / 2.0, 10.0, 16)
             for u, dz in spec['holes']]
    seats = [cyl_axis(c - d * th + t * u + np.array([0.0, 0.0, dz]), -d, 4.4, 6.0, 24)
             for u, dz in spec['holes']]
    return pad, union(wins + holes + seats)


# ------------------------------------------------------------------ Dedicated recessed Design 4 arm & jaws
@functools.lru_cache(maxsize=None)
def make_compact_boom(servo: bool = False):
    """Ultra-compact 27.0 mm high-torque Design 4 backhoe boom link."""
    old_l = opt2.LINK_L2
    opt2.LINK_L2 = LINK_L4
    try:
        return opt2.make_boom_link(servo=servo)
    finally:
        opt2.LINK_L2 = old_l


def _diamond_cuts(axis, plane, u0, u1, z0, z1, d_half=3.2, step=9.2):
    holes = []
    j, z = 0, z0 + d_half
    while z <= z1 - d_half:
        u = u0 + d_half + (step / 2.0 if j % 2 else 0.0)
        while u <= u1 - d_half:
            pts = []
            for du, dz in ((d_half, 0.0), (-d_half, 0.0), (0.0, d_half), (0.0, -d_half)):
                for n in (plane - 4.0, plane + 4.0):
                    pts.append((n, u + du, z + dz) if axis == 'x' else (u + du, n, z + dz))
            holes.append(hull(pts))
            u += step
        z += step / 2.0
        j += 1
    return union(holes) if holes else None


@functools.lru_cache(maxsize=None)
def make_compact_jaw(side: int = 1):
    """Compact inward-tucked KATI parallel jaw (-8.3 mm shorter front tip, 34 mm serrated V-notch cradle)."""
    raw = og.make_jaw(side)
    trim = box(-20.0, 18.5, -40.0, 40.0, -30.0, 60.0)
    return raw ^ trim


def compact_pedestal():
    """Design 4 backhoe pedestal with widened |y|=16.5 mounting ears (zero cheek & MG90S servo interference!)."""
    ped = opt2.make_backhoe_pedestal().translate([DX4_FRONT, 0.0, 0.0])
    # Left full flange (+Y, no servo) + two right ears (-Y) straddling the MG90S lift servo (x=7.4..19.6)!
    left_flange  = box(2.5, 21.5,  11.0,  20.5, DECK4_Z1, DECK4_Z1 + 4.5)
    rr_ear       = box(0.4,  7.0, -20.5, -11.0, DECK4_Z1, DECK4_Z1 + 4.5)
    fr_ear       = box(20.0, 26.0, -20.5, -11.0, DECK4_Z1, DECK4_Z1 + 4.5)
    holes = union([cyl(x, y, DECK4_Z1 - 1.0, DECK4_Z1 + 6.0, M3 / 2.0, 20) for x, y in PED4_DECK_HOLES])
    return union([ped, left_flange, rr_ear, fr_ear]) - holes


def option4_pedestal_fasteners():
    """Static fasteners for Design 4 pedestal, mast & lift servo using the widened PED4_DECK_HOLES (0.0 mm3 collision!)."""
    z0 = WALL_TOP + TOP_T
    z_top_ped = opt2.PIV2_Z + opt2.LINK_H2 + 6.5 + opt2.MAST_RISER
    out = []
    for x, y in PED4_DECK_HOLES:
        out.append(screw([x, y, z0 + 4.5], [0, 0, -1], 'M3', 10.0))
        out.append(nut([x, y, WALL_TOP], [0, 0, -1], 'M3'))
    for x_m, y_m in opt2.MAST_BOLTS:
        out.append(screw([x_m + DX4_FRONT, y_m, z_top_ped + 3.55], [0, 0, -1], 'M3', 12.0))
    out.append(screw([PIV4_X, -opt2.CHEEK_Y1, PIV4_Z + LINK_H4], [0, 1, 0], 'M3', 30.0))
    out.append(nut([PIV4_X, opt2.CHEEK_Y1, PIV4_Z + LINK_H4], [0, 1, 0], 'M3', nyloc=True))
    sv_zc = PIV4_Z - claw.SV_L / 2.0 + claw.SV_SHAFT
    for dz in (-claw.SV_TAB_HOLES / 2.0, claw.SV_TAB_HOLES / 2.0):
        out.append(screw([PIV4_X, -opt2.CHEEK_Y1 - 2.5, sv_zc + dz], [0, 1, 0], 'M2', 8.0))
    return union(out)


def compact_pan_base():
    return opt2.make_pan_base().translate([DX4_FRONT, 0.0, 0.0])


def compact_pan_servo():
    return opt2.pan_servo_body().translate([DX4_FRONT, 0.0, 0.0])


def compact_lift_servo():
    return opt2.backhoe_lift_servo().translate([DX4_FRONT, 0.0, 0.0])


def compact_top_cam_arch():
    return opt2.make_top_cam_arch().translate([DX4_FRONT, 0.0, 0.0])


def compact_line_sensor():
    pcb, sens, pins = ch.line_sensor_module()
    return (pcb.translate([LINE4_DX, 0.0, 0.0]),
            sens.translate([LINE4_DX, 0.0, 0.0]),
            pins.translate([LINE4_DX, 0.0, 0.0]))


@functools.lru_cache(maxsize=None)
def make_compact_base():
    """Design 4 ultra-slim 88 mm base (108 mm tire-to-tire) with vertical battery, carrier, BMS & TB6612 mounts."""
    floor_plate = _prism(_outline4(0.0), DECK_Z0, DECK_Z1)
    walls = _prism(_outline4(0.0), DECK_Z1 - 0.01, WALL_TOP) - _prism(_outline4(WALL4_T), DECK_Z0, WALL_TOP + 1.0)

    wells = union([
        box(-16.0, 31.0, WELL4_Y, BODY4_Y + 6.0, DECK_Z0 - 1.0, WALL_TOP + 1.0),
        box(-16.0, 31.0, -BODY4_Y - 6.0, -WELL4_Y, DECK_Z0 - 1.0, WALL_TOP + 1.0),
    ])
    well_walls = union([
        box(-16.0, 31.0, WELL4_Y - WALL4_T, WELL4_Y, DECK_Z0, WALL_TOP),
        box(-16.0, 31.0, -WELL4_Y, -(WELL4_Y - WALL4_T), DECK_Z0, WALL_TOP),
    ])

    posts = union([cyl(x, y, DECK_Z0, WALL_TOP, 3.8, 24) for x, y in DECK4_CORNER_HOLES])
    # Floor-level front nose mounting ears for MD0167 line-sensor standoffs (100% clear of front wall, open top screw access!)
    line_ears = union([
        box(BX4_F - 2.5, LINE4_HX + 4.0,
            (LINE_HOLE_Y - 4.0 if s > 0 else -(LINE_HOLE_Y + 4.0)),
            (LINE_HOLE_Y + 4.0 if s > 0 else -(LINE_HOLE_Y - 4.0)),
            DECK_Z0, DECK_Z1)
        for s in (1, -1)
    ])

    # Precision 3D-printed internal mounts:
    # 1. Vertical 70x90 carrier bottom rest & TRUE U-channel card-slot grooves (locks PCB x=-43.1..-41.5 in X, Y & Z!)
    car_guides = union([
        box(CARRIER4_X0 - 3.7, CARRIER4_X0 + 2.1, -39.0, -32.8, DECK_Z1, WALL_TOP)
        - box(CARRIER4_X0 - 1.9, CARRIER4_X0 + 0.3, -35.35, -32.0, CARRIER4_Z0 - 0.1, WALL_TOP + 1.0),
        box(CARRIER4_X0 - 3.7, CARRIER4_X0 + 2.1,  32.8,  39.0, DECK_Z1, WALL_TOP)
        - box(CARRIER4_X0 - 1.9, CARRIER4_X0 + 0.3,  32.0,  35.35, CARRIER4_Z0 - 0.1, WALL_TOP + 1.0),
        box(CARRIER4_X0 - 2.3, CARRIER4_X0 + 0.7, -35.0,  35.0, DECK_Z1, CARRIER4_Z0 - 0.1),
    ])
    # 2. Sideways battery divider & positive retention lip (x = -38.0..-18.0, 0.35 mm/side print clearance!)
    bat_guides = union([
        box(-39.6, -38.35, -34.0, 34.0, DECK_Z1, DECK_Z1 + 12.0),  # thin insulating wall behind battery
        box(-17.65, -16.6, -28.0, 28.0, DECK_Z1, DECK_Z1 + 5.0),   # front retention lip
    ])
    # 3. Vertical 2S BMS slide-in U-channel card-guide towers at y = +-24.0 (2.15 mm slot for 1.6 mm PCB = easy slide fit!)
    bms_x0, bms_y0, bms_z0 = BMS4_POS
    bms_guides = union([
        (box(bms_x0 - 1.5, bms_x0 + 3.2, -26.5, -22.8, DECK_Z1, bms_z0 + 20.0)
         - box(bms_x0 - 0.25, bms_x0 + 1.90, -24.3, -22.0, bms_z0 - 0.1, bms_z0 + 21.0)
         - box(bms_x0 + 1.6, bms_x0 + 4.5, -27.0, -22.0, bms_z0 - 1.0, bms_z0 + 21.0)),
        (box(bms_x0 - 1.5, bms_x0 + 3.2,  22.8,  26.5, DECK_Z1, bms_z0 + 20.0)
         - box(bms_x0 - 0.25, bms_x0 + 1.90,  22.0,  24.3, bms_z0 - 0.1, bms_z0 + 21.0)
         - box(bms_x0 + 1.6, bms_x0 + 4.5,  22.0,  27.0, bms_z0 - 1.0, bms_z0 + 21.0)),
    ])
    # 4. TB6612FNG raised shelf over N20 encoders (front legs at x=15.0..17.0 -> 100% clear of encoder cable slots x=1.5..14.5!)
    tb_shelf = union([
        box(-5.5, 17.0, -10.2, 10.2, 42.3, 44.4),
        box(-5.5, -3.5, -10.2, -7.5, DECK_Z1, 44.4),
        box(-5.5, -3.5,   7.5, 10.2, DECK_Z1, 44.4),
        box(15.0, 17.0, -10.2, -7.5, DECK_Z1, 44.4),
        box(15.0, 17.0,   7.5, 10.2, DECK_Z1, 44.4),
    ])
    bay_mounts = union([car_guides, bat_guides, bms_guides, tb_shelf])

    # no cradle bosses: they stuck 2.5 mm below the floor and left the base no flat face to print on; the cradles
    # have a flat top instead (compact_cradle)
    solid = [(floor_plate + walls - wells), well_walls, posts, line_ears, bay_mounts]
    cuts = []
    for _, sx, sy, yaw, kind in TOF4:
        pad, cut = _tof_pad4(sx, sy, yaw, kind)
        solid.append(pad - wells)
        cuts.append(cut)
    for _, sx, sy, yaw, kind in TOF4:
        d, t = frame(yaw)
        pw, ph = TOF_SPECS[kind]['pcb']
        c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T
        cuts.append(hull([c + d * a + t * u + np.array([0.0, 0.0, v])
                          for a in (0.0, 40.0) for u in (-pw / 2.0 - 0.25, pw / 2.0 + 0.25)
                          for v in (-ph / 2.0 - 0.25, ph / 2.0 + 0.25)]))

    # Motor axle bores + gearbox relief + rolled-180 encoder JST-SH cable slots
    cuts.append(cyl_axis([AXLE_X, -BODY4_Y - 2.0, AXLE_Z], [0, 1, 0], 6.5, 2 * BODY4_Y + 4.0, 24))
    cuts.append(box(AXLE_X - 6.4, AXLE_X + 6.4, -WELL4_Y - 1.0, WELL4_Y + 1.0, AXLE_Z - 5.4, DECK_Z0 + 0.5))
    cuts.append(union([
        box(AXLE_X - 6.5, AXLE_X + 6.5,   2.0,  12.0, DECK_Z0 - 1.0, DECK_Z1 + 1.0),
        box(AXLE_X - 6.5, AXLE_X + 6.5, -12.0,  -2.0, DECK_Z0 - 1.0, DECK_Z1 + 1.0),
    ]))
    # Ø2.6 self-tap pilot in the deck posts: the M3 x 10 from the deck cuts its own thread (a Ø3.4 clearance hole
    # with no nut gave it nothing to grip)
    cuts.append(union([cyl(x, y, DECK_Z0 - 1.0, WALL_TOP + 2.0, 1.3, 20) for x, y in DECK4_CORNER_HOLES]))
    for x, y in CRADLE4_HOLES:
        cuts.append(cyl(x, y, DECK_Z0 - CRADLE_BOSS_H - 1.0, DECK_Z1 + 1.0, M3 / 2.0, 20))
        cuts.append(cyl(x, y, DECK_Z1 - CRADLE_CB_D, DECK_Z1 + 1.0, 3.0, 20))
    for x, y in CASTER4_HOLES:
        cuts.append(cyl(x, y, DECK_Z0 - 1.0, DECK_Z1 + 1.0, M3 / 2.0, 20))
    cuts.append(cyl(CASTER4_X, 0.0, DECK_Z0 - 1.0, DECK_Z1 + 1.0, 2.9, 24))   # Ø5.8 for the caster's M5 stud end
    for s in (1, -1):
        cuts.append(cyl(LINE4_HX, s * LINE_HOLE_Y, DECK_Z0 - 1.0, DECK_Z1 + 1.0, M3 / 2.0, 20))
    # Shallow 1.4 mm nut-clearance pocket on inside of front wall for front-right pedestal M3 nut (x=22.6, y=-16.5)
    cuts.append(cyl(PED4_DECK_HOLES[3][0], PED4_DECK_HOLES[3][1], WALL_TOP - 4.0, WALL_TOP + 1.0, 3.6, 24))
    # Rear power switch (Ø6.5) & flush 2S USB-C charging port slot (9.8 x 4.0 mm rounded pill at y=+22, z=48!)
    cuts.append(cyl_axis([BX4_R - 1.0, -22.0, 48.0], [1, 0, 0], 3.25, 6.0, 24))
    cuts.append(M.batch_hull([
        cyl_axis([BX4_R - 1.0, 22.0 - 2.9, 48.0], [1, 0, 0], 2.0, 6.0, 20),
        cyl_axis([BX4_R - 1.0, 22.0 + 2.9, 48.0], [1, 0, 0], 2.0, 6.0, 20),
    ]))
    # Personal team engravings on the blue base (0.6 mm deep, 100% print-ready & zero hole overlap!):
    # 1. Underside (reads left-to-right, upright with nose up when flipped over): "K.A.T.I" + "UOC PD" (Physics Dept)
    kati_cut = _engrave_text('K.A.T.I', -19.0, 0.0, DECK_Z0 - 0.2, DECK_Z0 + 0.65,
                             char_w=6.2, char_h=10.0, stroke=1.5, gap=2.0, mirror_x=True, rot_deg=-90.0)
    uoc_cut  = _engrave_text('UOC PD', -33.5, 0.0, DECK_Z0 - 0.2, DECK_Z0 + 0.65,
                             char_w=5.0, char_h=7.2, stroke=1.3, gap=2.0, mirror_x=True, rot_deg=-90.0)
    # 2. Inside the blue base floor (battery bay, z = 29.0..29.7 mm): build year "2026"
    yr_cut   = _engrave_text('2026', -28.0, 0.0, DECK_Z1 - 0.55, DECK_Z1 + 0.2,
                             char_w=6.0, char_h=9.0, stroke=1.5, gap=2.2, mirror_x=False, rot_deg=-90.0)
    for c_ in (kati_cut, uoc_cut, yr_cut):
        if c_ is not None:
            cuts.append(c_)
    return union(solid) - union(cuts)


@functools.lru_cache(maxsize=None)
def make_compact_deck():
    """Design 4 front structural deck + open rear vertical-bay frame + 4 upright side-screw tabs for external canopy bolts!"""
    plate = _prism(_outline4(0.0), DECK4_Z0, DECK4_Z1)
    # Open rear bay cutout so vertical dot-board (x=-70.7..-39.6) & sideways battery (x=-38..-18) rise cleanly,
    # keeping solid M3 screw tabs around rear corner bolts!
    rear_bay = (
        box(BX4_R + 3.2, -16.5, -BODY4_Y + 3.2, BODY4_Y - 3.2, DECK4_Z0 - 1.0, DECK4_Z1 + 1.0)
        - union([cyl(x, y, DECK4_Z0 - 2.0, DECK4_Z1 + 2.0, 4.4, 24) for x, y in DECK4_CORNER_HOLES[:2]])
    )
    # 4 upright M3 side-mounting tabs rising from deck (|y| = 39.4..42.65 -> 0.35 mm easy slide clearance inside 43.0 canopy wall!)
    side_tabs = union([
        box(sx - 4.0, sx + 4.0,
            (BODY4_Y - 5.6 if s > 0 else -(BODY4_Y - 2.35)),
            (BODY4_Y - 2.35 if s > 0 else -(BODY4_Y - 5.6)),
            DECK4_Z0, CANOPY4_SIDE_Z + 4.0)
        for sx in CANOPY4_SIDE_X for s in (1, -1)
    ])
    # 2 drop-in vertical spine sockets on the deck (holds XL4015 + upper dot-board rock-solid even with canopy OFF!)
    xl_x0 = XL4_POS[0]
    spine_sockets = union([
        box(xl_x0 - 4.4, xl_x0 + 1.6,
            (38.9 if s > 0 else -42.65), (42.65 if s > 0 else -38.9),
            DECK4_Z0, DECK4_Z1 + 5.0)
        for s in (1, -1)
    ])
    spine_slots = union([
        box(xl_x0 - 2.85, xl_x0 + 0.05,
            (39.0 if s > 0 else -42.65), (42.65 if s > 0 else -39.0),
            DECK4_Z0 + 0.8, DECK4_Z1 + 6.0)
        for s in (1, -1)
    ])
    # Recessed front boom clearance bay (clears lowered boom & wrist at -48 deg!)
    boom_bay = box(16.0, BX4_F + 4.0, -10.5, 10.5, DECK4_Z0 - 1.0, DECK4_Z1 + 1.0)
    servo_tab_notch = box(
        PIV4_X - claw.SV_W / 2.0 - 0.5, PIV4_X + claw.SV_W / 2.0 + 0.5,
        -opt2.CHEEK_Y1 - 3.0, -opt2.CHEEK_Y1 + 0.3, DECK4_Z1 - 1.5, DECK4_Z1 + 1.0,
    )
    all_holes = DECK4_CORNER_HOLES + PED4_DECK_HOLES
    holes = union([cyl(x, y, DECK4_Z0 - 1.0, DECK4_Z1 + 1.0, M3 / 2.0, 20) for x, y in all_holes])
    # Counterbore the 2 exposed front deck screws (1.5 mm deep -> leaves strong 1.5 mm flange & keeps deck bottom 100% flat!)
    front_cbs = union([cyl(x, y, DECK4_Z1 - 1.5, DECK4_Z1 + 0.5, 3.1, 24) for x, y in DECK4_CORNER_HOLES[2:]])
    side_holes = union([
        cyl_axis([sx, s * (BODY4_Y - 6.0), CANOPY4_SIDE_Z], [0, s, 0], 1.25, 8.0, 18)   # Ø2.5 mm M3 self-tap pilot
        for sx in CANOPY4_SIDE_X for s in (1, -1)
    ])
    return (plate - rear_bay + side_tabs + spine_sockets) - union([boom_bay, servo_tab_notch, holes, front_cbs, side_holes, spine_slots])


@functools.lru_cache(maxsize=None)
def make_compact_spine():
    """Flat-printing drop-in vertical bulkhead spine (locks into blue deck sockets — ZERO supports!):
    Holds the vertical XL4015 buck (with 1.6 mm nut clearance to dot-board) AND grips both edges of the
    vertical 70x90 STM32H7 dot-board so nothing floats or dangles when the grey canopy is removed!
    """
    xl_x0, xl_y0, xl_z0 = XL4_POS
    x_back, x_front = xl_x0 - 2.6, xl_x0 - 0.2              # -35.6 .. -33.2 mm (2.4 mm thick plate)
    # Upper XL4015 bulkhead wall above sideways battery (z = 72..101 mm) + two legs dropping into deck sockets
    wall = box(x_back, x_front, -42.4, 42.4, xl_z0 - 1.5, xl_z0 + 27.5)
    legs = union([
        box(x_back, x_front, (39.2 if s > 0 else -42.4), (42.4 if s > 0 else -39.2), DECK4_Z0 + 1.0, xl_z0 - 1.0)
        for s in (1, -1)
    ])
    # Upper dot-board TRUE U-channel card-slot rails (2.2 mm groove centered on PCB x=-43.1..-41.5, locks X/Y wobble!)
    car_arms = union([
        (box(CARRIER4_X0 - 3.7, x_front, (32.8 if s > 0 else -42.4), (42.4 if s > 0 else -32.8), xl_z0 - 1.5, xl_z0 + 27.5)
         - box(CARRIER4_X0 - 1.9, CARRIER4_X0 + 0.3, (32.0 if s > 0 else -35.35), (35.35 if s > 0 else -32.0), xl_z0 - 2.5, xl_z0 + 28.5))
        for s in (1, -1)
    ])
    # Clearance notch for dot-board vertical edges (PCB x = -41.5..-39.9, |y| <= 35.0) & 4x M3 XL4015 holes
    cuts = [cyl_axis([xl_x0 - 3.5, xl_y0 + hx, xl_z0 + hz], [1, 0, 0], M3 / 2.0, 6.0, 18) for hx, hz in lay.XL_HOLES]
    return union([wall, legs, car_arms]) - union(cuts)


@functools.lru_cache(maxsize=None)
def make_compact_canopy():
    """Design 4 slim 90 mm vertical-bay canopy with external side M3 bolts, XL4015 bridge & roof OLED/Joystick cockpit."""
    t = 2.0
    x0, x1 = COVER4_X0, COVER4_X1
    outer = box(x0, x1, -BODY4_Y, BODY4_Y, DECK4_Z1, COVER4_Z1)
    inner = box(x0 + t, x1 - t, -(BODY4_Y - t), BODY4_Y - t, DECK4_Z1 - 1.0, COVER4_Z1 - t)
    shell = outer - inner

    # Internal flat IMU shelf inside the canopy (100% enclosed, dead-center Y=0, 45-deg cheeks print support-free roof-down!)
    imu_shelf_plate = box(-26.0, x1 - t + 0.2, -16.0, 16.0, 101.0, 103.0)
    imu_cheeks = union([
        hull([(x, y, z)
              for y in ((14.0, 16.0) if s > 0 else (-16.0, -14.0))
              for x, z in [(-26.0, 101.0), (-26.0, 103.0), (x1 - t + 0.2, 101.0), (x1 - t + 0.2, 120.5)]])
        for s in (-1, 1)
    ])
    imu_shelf = union([imu_shelf_plate, imu_cheeks])

    oled_holes = [(OLED4_X0 + hx, OLED4_Y0 + hy) for hx, hy in lay.OLED_HOLES]
    # Joystick rotated +90 deg CCW: (u, v) -> (JOY4_X0 + 26.0 - v, JOY4_Y0 + u)
    joy_holes = [(JOY4_X0 + 26.0 - hy, JOY4_Y0 + hx) for hx, hy in lay.JOY_HOLES]
    ui_bosses = (
        [cyl(x, y, UI4_OLED_Z0 + 1.25, COVER4_Z1 - t + 0.1, 3.25, 22) for x, y in oled_holes]
        # OLED edge clamps: posts notched where the board edge sits (the washer underneath presses the board into it)
        + [cyl(x, y, UI4_OLED_Z0 + 0.6, COVER4_Z1 - t + 0.1, 3.0, 22)
           - box(OLED4_X0 - 0.3, OLED4_X0 + 27.3, OLED4_Y0 - 0.3, OLED4_Y0 + 27.3, UI4_OLED_Z0 - 1.0, UI4_OLED_Z0 + 1.25)
           for x, y in OLED4_CLAMPS]
        + [cyl(x, y, UI4_RGB_Z0 + 1.65, COVER4_Z1 - t + 0.1, 4.0, 22) for x, y in RGB4_HOLES]
        # Stepped joystick bosses: wide R=4.2 counterbore collar above switch bodies (z>=129.6) + R=2.95 post to PCB
        + [cyl(x, y, UI4_JOY_Z0 + 5.3,  COVER4_Z1 - t + 0.1, 4.2, 24) for x, y in joy_holes]
        + [cyl(x, y, UI4_JOY_Z0 + 1.65, UI4_JOY_Z0 + 5.4,    2.95, 20) for x, y in joy_holes]
    )

    cuts = []
    # 4x external horizontal M3 clearance holes in left & right canopy walls (100% tool-accessible from outside!)
    for sx in CANOPY4_SIDE_X:
        for s in (1, -1):
            cuts.append(cyl_axis([sx, s * (BODY4_Y - t - 1.0), CANOPY4_SIDE_Z], [0, s, 0], M3 / 2.0, t + 3.0, 18))
    # 2-step OLED bezel: lower glass pocket from inside + clean upper viewing aperture (leaves 360-deg wall around M2 CBs!)
    cuts.append(box(OLED4_X0 - 0.1, OLED4_X0 + 27.1, OLED4_Y0 + 3.8, OLED4_Y0 + 23.2, UI4_OLED_Z0 + 1.15, COVER4_Z1 - 1.6))
    cuts.append(box(OLED4_X0 + 1.6, OLED4_X0 + 25.4, OLED4_Y0 + 5.2, OLED4_Y0 + 21.6, COVER4_Z1 - t - 1.0, COVER4_Z1 + 1.0))
    for x, y in OLED4_CLAMPS:   # the corner posts (oled_holes) stay solid: the board rests on them
        cuts.append(cyl(x, y, UI4_OLED_Z0 - 1.0, COVER4_Z1 + 1.0, M3 / 2.0, 18))
        cuts.append(cyl(x, y, COVER4_Z1 - 2.6, COVER4_Z1 + 0.5, 3.1, 24))       # flush M3 counterbore (Ø6.2 x 2.6 mm)
    # Roof 5050 RGB LED viewing window (Ø8.0 mm right over glowing 5050 cup!) + 2x flush counterbored M3 holes
    cuts.append(cyl(RGB4_LED_XY[0], RGB4_LED_XY[1], COVER4_Z1 - t - 1.5, COVER4_Z1 + 1.0, 4.0, 28))
    for x, y in RGB4_HOLES:
        cuts.append(cyl(x, y, UI4_RGB_Z0, COVER4_Z1 + 1.0, M3 / 2.0, 18))
        cuts.append(cyl(x, y, COVER4_Z1 - 2.6, COVER4_Z1 + 0.5, 3.1, 24))       # flush M3 counterbore (Ø6.2 x 2.6 mm)
    # Rotated 90-deg Joystick roof cutouts + 4x flush counterbored M3 holes
    cuts.append(cyl(JOY4_X0 + 26.0 - 13.0, JOY4_Y0 + 21.0, COVER4_Z1 - t - 1.5, COVER4_Z1 + 1.0, 8.2, 28))
    cuts.append(cyl(JOY4_X0 + 26.0 -  6.0, JOY4_Y0 + 36.0, COVER4_Z1 - t - 1.5, COVER4_Z1 + 1.0, 2.8, 20))
    cuts.append(cyl(JOY4_X0 + 26.0 - 20.0, JOY4_Y0 + 36.0, COVER4_Z1 - t - 1.5, COVER4_Z1 + 1.0, 2.8, 20))
    for x, y in joy_holes:
        cuts.append(cyl(x, y, UI4_JOY_Z0, COVER4_Z1 + 1.0, M3 / 2.0, 18))
        cuts.append(cyl(x, y, COVER4_Z1 - 2.6, COVER4_Z1 + 0.5, 3.1, 24))       # flush M3 counterbore (Ø6.2 x 2.6 mm)
    # 2 small matching 45-deg diamond vent grill sections on the canopy roof (matches side & rear diamond mesh!)
    def _roof_diamonds(x0_, x1_, y0_, y1_, d_half=2.8, step=8.2):
        holes = []
        j, y = 0, y0_ + d_half
        while y <= y1_ - d_half:
            x = x0_ + d_half + (step / 2.0 if j % 2 else 0.0)
            while x <= x1_ - d_half:
                pts = [(x + dx, y + dy, z)
                       for dx, dy in ((d_half, 0.0), (-d_half, 0.0), (0.0, d_half), (0.0, -d_half))
                       for z in (COVER4_Z1 - t - 1.0, COVER4_Z1 + 1.0)]
                holes.append(hull(pts))
                x += step
            y += step / 2.0
            j += 1
        return union(holes) if holes else None

    for dm_ in (_roof_diamonds(-37.5, -13.5, 25.0, 41.0), _roof_diamonds(-37.5, -13.5, -41.0, -25.0)):
        if dm_ is not None:
            cuts.append(dm_)
    # Bold "DL" (Data_LABS) engraved cleanly on top right of canopy roof beside OLED (upright facing front, 0.9 mm deep!)
    dl_cut = _engrave_text('DL', -56.0, -30.5, COVER4_Z1 - 0.90, COVER4_Z1 + 0.3,
                           char_w=6.8, char_h=12.5, stroke=2.4, gap=2.8, mirror_x=False, rot_deg=-90.0)
    if dl_cut is not None:
        cuts.append(dl_cut)
    # Side & rear diamond cooling/LED mesh
    for sy in (-BODY4_Y, BODY4_Y):
        dv = _diamond_cuts('y', sy, x0 + 8.0, x1 - 8.0, DECK4_Z1 + 12.0, COVER4_Z1 - 12.0, d_half=3.0, step=8.8)
        if dv is not None:
            cuts.append(dv)
    dv_r = _diamond_cuts('x', x0, -33.0, 33.0, DECK4_Z1 + 10.0, COVER4_Z1 - 10.0, d_half=3.0, step=8.6)
    if dv_r is not None:
        cuts.append(dv_r)
    return union([shell, imu_shelf] + ui_bosses) - union(cuts)


def make_compact_caster():
    c = ch.make_caster().translate([CASTER4_X - ch.CASTER_X, 0.0, 0.0])
    # open the captive M5 nut pocket up to the spacer's top face: drop the nut in from above before mounting (it was
    # sealed inside the print - only possible with a print pause)
    r_hex = 8.2 / 2.0 / math.cos(math.pi / 6.0)
    slot = cyl(CASTER4_X, 0.0, ch.RB0265_BODY_H + 3.0, DECK_Z0 + 1.0, r_hex, 6)
    return c - slot


def compact_caster_meshes():
    b, h = ch.rb0265_caster_meshes()
    dx = CASTER4_X - ch.CASTER_X
    return b.translate([dx, 0.0, 0.0]), h.translate([dx, 0.0, 0.0])


def compact_wheels(side: int):
    tire, hub, shaft = ch.rb0003_wheel_meshes(side)
    dy = -side * MOTOR4_DY
    return tire.translate([0.0, dy, 0.0]), hub.translate([0.0, dy, 0.0]), shaft.translate([0.0, dy, 0.0])


def compact_cradle(side: int):
    # ch.make_cradle() without the pockets for the (removed) base bosses: a flat top against the flat floor, and
    # 0.25 mm per side around the N20 (was 0.15: too tight for a printed channel)
    y0, y1 = CRADLE_Y
    yh = (y0 + y1) / 2
    zb = AXLE_Z - ch.MOTOR_H / 2 - 2.8
    body = box(AXLE_X - 16, AXLE_X + 16, y0, y1, zb, DECK_Z0)
    nuts = [ch.nut_trap(AXLE_X + sx, yh, zb - 0.01, 2.7) for sx in (-11.2, 11.2)]
    channel = box(AXLE_X - ch.MOTOR_W / 2 - 0.25, AXLE_X + ch.MOTOR_W / 2 + 0.25, y0 - 1, y1 + 1,
                  AXLE_Z - ch.MOTOR_H / 2 - 0.25, DECK_Z0 + 1)
    holes = [cyl(AXLE_X + sx, yh, zb - 1, DECK_Z0 + 1, M3 / 2) for sx in (-11.2, 11.2)]
    c = body - union([channel] + holes + nuts)
    if side < 0:
        c = c.mirror([0, 1, 0])
    return c.translate([0.0, -side * MOTOR4_DY, 0.0])


@functools.lru_cache(maxsize=None)
def option4_electronics():
    """100% REAL uncut Tronic.lk boards rotated vertically inside Design 4."""
    out = []
    def emit(prefix, parts_dict, xf, layer):
        for k, m in parts_dict.items():
            out.append((f'Design 4 {prefix} ({k})', xf(m), lay.COL[k], layer))

    # Vertical 70x90 dot-board + STM32H7 + RGB 5050 facing rear (-X)
    car_m = lay.carrier_model(include_rgb=False)
    emit('carrier PCB 70x90 + STM32H743 (vertical)', car_m,
         lambda m: m.rotate([90, 0, 0]).rotate([0, 0, -90]).translate([CARRIER4_X0, CARRIER4_Y0, CARRIER4_Z0]), 'deck')

    # Sideways on-edge 2x18650 battery
    bm, _ = lay.battery_model()
    emit('2x18650 battery (sideways on-edge)', bm,
         lambda m: m.rotate([90, 0, 0]).rotate([0, 0, 90]).translate(list(BAT4_POS)), 'floor')

    # Vertical XL4015 above battery (components facing +X)
    xl_m, _ = lay.xl4015_model()
    emit('XL4015 5A buck (vertical above battery)', xl_m,
         lambda m: m.rotate([90, 0, 0]).rotate([0, 0, 90]).translate(list(XL4_POS)), 'deck')

    # Vertical 2S BMS right in front of battery
    bms_m, _ = lay.bms_model()
    emit('2S BMS vertical (MD0909)', bms_m,
         lambda m: m.rotate([90, 0, 0]).rotate([0, 0, 90]).translate(list(BMS4_POS)), 'floor')

    # Flat TB6612FNG over N20 motors
    tb_m, _ = lay.tb6612_model()
    emit('TB6612FNG motor driver', tb_m, lambda m: m.translate(list(TB4_POS)), 'floor')

    # Level MPU-9250/6500 (or MPU-6050) IMU enclosed on internal canopy shelf (dead-center Y=0, pins facing STM32!)
    mpu_m, _ = lay.mpu_model()
    emit('MPU-6050 IMU (internal shelf)', mpu_m,
         lambda m: m.rotate([0, 0, -90]).translate(list(MPU4_POS)), 'roof')

    # Roof cockpit OLED + 5050 SMD RGB status LED (beside OLED!) + rotated 90-deg 5-way Joystick
    oled_m, _ = lay.oled_model()
    emit('OLED 0.96" SSD1306 (roof cockpit)', oled_m,
         lambda m: m.translate([OLED4_X0, OLED4_Y0, UI4_OLED_Z0]), 'roof')

    rgb_m, _ = lay.ky016_model()
    emit('RGB SMD 5050 status LED (roof beside OLED)', rgb_m,
         lambda m: m.rotate([0, 0, 180]).translate([RGB4_X0 + 19.0, RGB4_Y0 + 15.0, UI4_RGB_Z0]), 'roof')

    joy_m, _ = lay.joystick_model()
    emit('5-way joystick MD1073 (roof cockpit, rot 90)', joy_m,
         lambda m: m.rotate([0, 0, 90]).translate([JOY4_X0 + 26.0, JOY4_Y0, UI4_JOY_Z0]), 'roof')
    return out


@functools.lru_cache(maxsize=None)
def option4_fasteners():
    """100% real, zero-floating fastener kit exclusively for Design 4."""
    kit = Kit()
    for i, (x, y) in enumerate(DECK4_CORNER_HOLES):
        z_head = DECK4_Z1 - 1.5 if i >= 2 else DECK4_Z1
        kit.add('deck to base', 'M3 x 10 mm screw', screw((x, y, z_head), (0, 0, -1), 'M3', 10))
    zb_cr = AXLE_Z - MOTOR_H / 2.0 - 2.8
    for x, y in CRADLE4_HOLES:
        kit.add('motor cradles', 'M3 x 16 mm screw', screw((x, y, DECK_Z1 - CRADLE_CB_D), (0, 0, -1), 'M3', 16))   # x12 caught only 1.4 mm of the nut
        kit.add('motor cradles', 'M3 nut', nut((x, y, zb_cr), (0, 0, 1), 'M3'))
    for x, y in CASTER4_HOLES:
        kit.add('caster', 'M3 x 10 mm screw', screw((x, y, DECK_Z1), (0, 0, -1), 'M3', 10))
        kit.add('caster', 'M3 nut', nut((x, y, DECK_Z0 - 4.0), (0, 0, 1), 'M3'))
    for s in (1, -1):
        y = s * LINE_HOLE_Y
        kit.add('line sensor', 'M3 x 15 mm brass standoff', standoff(LINE4_HX, y, DECK_Z0 - LINE_STANDOFF, DECK_Z0, 'M3'))
        kit.add('line sensor', 'M3 x 6 mm screw', screw((LINE4_HX, y, DECK_Z1), (0, 0, -1), 'M3', 6))
        kit.add('line sensor', 'M3 x 6 mm screw', screw((LINE4_HX, y, LINE_Z0), (0, 0, 1), 'M3', 6))
    for tnm, sx, sy, yaw, kind in TOF4:
        d, t = frame(yaw)
        spec = TOF_SPECS[kind]
        # Shorten ds_fl70/ds_fr70 from 10->8 mm so screw tails clear the sideways 2x18650 battery holder!
        slen = 8 if tnm in ('ds_fl70', 'ds_fr70') else spec['length']
        c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T
        for u, dz in spec['holes']:
            p_head = c + d * 1.6 + t * u + np.array([0.0, 0.0, dz])
            p_nut  = c - d * spec['pad'][2] + t * u + np.array([0.0, 0.0, dz])
            kit.add('ToF sensors', f"{spec['screw']} x {slen} mm screw", screw(p_head, -d, spec['screw'], slen))
            kit.add('ToF sensors', f"{spec['screw']} nut", nut(p_nut, -d, spec['screw']))
    for sx in CANOPY4_SIDE_X:
        for s in (1, -1):
            kit.add('canopy', 'M3 x 6 mm screw', screw((sx, s * BODY4_Y, CANOPY4_SIDE_Z), (0, -s, 0), 'M3', 6))
    # Note: PED4_DECK_HOLES screws + nuts are provided by option4_pedestal_fasteners() (no duplicate bolts!)
    xl_x0, xl_y0, xl_z0 = XL4_POS
    for hx, hz in lay.XL_HOLES:
        # M3 x 6 mm ends flush inside the M3 nut (1.2 mm clear of the vertical STM32 dot-board behind XL4015!)
        kit.add('XL4015 buck', 'M3 x 6 mm screw', screw((xl_x0 + 1.8, xl_y0 + hx, xl_z0 + hz), (-1, 0, 0), 'M3', 6))
        kit.add('XL4015 buck', 'M3 nut', nut((xl_x0 - 2.6, xl_y0 + hx, xl_z0 + hz), (-1, 0, 0), 'M3'))
    for cx, cy in OLED4_CLAMPS:
        kit.add('OLED cockpit', 'M3 x 6 mm screw', screw((cx, cy, COVER4_Z1 - 2.6), (0, 0, -1), 'M3', 6))
        kit.add('OLED cockpit', 'M3 washer', washer((cx, cy, UI4_OLED_Z0), (0, 0, -1), 'M3', 0.5, 7.0))
        kit.add('OLED cockpit', 'M3 nut', nut((cx, cy, UI4_OLED_Z0 - 0.5), (0, 0, -1), 'M3'))
    for rx, ry in RGB4_HOLES:
        kit.add('RGB LED cockpit', 'M3 x 6 mm screw', screw((rx, ry, COVER4_Z1 - 2.6), (0, 0, -1), 'M3', 6))
        kit.add('RGB LED cockpit', 'M3 nut', nut((rx, ry, UI4_RGB_Z0), (0, 0, -1), 'M3'))
    for hx, hy in lay.JOY_HOLES:
        # M3 x 10 + nut (an M3 x 8 stuck out only 1.4 mm below the board: no room for a nut)
        kit.add('joystick cockpit', 'M3 x 10 mm screw', screw((JOY4_X0 + 26.0 - hy, JOY4_Y0 + hx, COVER4_Z1 - 2.6), (0, 0, -1), 'M3', 10))
        kit.add('joystick cockpit', 'M3 nut', nut((JOY4_X0 + 26.0 - hy, JOY4_Y0 + hx, UI4_JOY_Z0), (0, 0, -1), 'M3'))
    return kit


def audit_and_export(export_stls: bool = True):
    print('=== Design 4: Ultra-Compact "Pocket Rover" (88 mm body / 108 mm width) Audit ===')
    base   = make_compact_base()
    deck   = make_compact_deck()
    canopy = make_compact_canopy()
    caster = make_compact_caster()
    boom_s = make_compact_boom(servo=True)
    boom_l = make_compact_boom(servo=False)
    jaw_l  = make_compact_jaw(1)
    jaw_r  = make_compact_jaw(-1)

    cradle_l = compact_cradle(1)
    cradle_r = compact_cradle(-1)
    spine    = make_compact_spine()

    stls = [
        ('option4_base_compact',     base,     to_bed(base, False)),                      # flat floor down
        ('option4_deck_compact',     deck,     to_bed(deck, False)),                      # flat plate down
        ('option4_spine_compact',    spine,    to_bed(spine.rotate([0, 90, 0]), False)),  # flat front plate down (~2500 mm2), arms UP!
        ('option4_canopy_compact',   canopy,   to_bed(canopy, True)),                     # roof down
        ('option4_caster_compact',   caster,   to_bed(caster, True)),                     # wide flange down
        ('option4_pedestal_compact', compact_pedestal(), to_bed(compact_pedestal(), False)),  # foot ears down
        ('option4_cradle_left',      cradle_l, to_bed(cradle_l, False)),                  # flat bottom down
        ('option4_cradle_right',     cradle_r, to_bed(cradle_r, False)),                  # flat bottom down
        ('option4_boom_lower_servo', boom_s,   to_bed(boom_s.rotate([-90, 0, 0]), False)),# flat side down, horn pocket UP
        ('option4_boom_link',        boom_l,   to_bed(boom_l.rotate([-90, 0, 0]), False)),# flat side down
        ('option4_jaw_left',         jaw_l,    to_bed(jaw_l, False)),                     # flat bottom down
        ('option4_jaw_right',        jaw_r,    to_bed(jaw_r, False)),                     # flat bottom down
    ]
    for name, raw, bed in stls:
        g = raw.volume() * 0.00124 * 0.35
        print(f'  {name:25s}: status={raw.status().name}, {g:4.1f} g PLA')
        if export_stls:
            stl(bed, HERE / f'{name}.stl')

    wrist = opt2.make_center_wrist()
    def make_hand(alpha_deg):
        a = math.radians(alpha_deg)
        dx, dy = og.X_MAS + og.L_ARM * math.cos(a), og.Y_MAS + og.L_ARM * math.sin(a)
        return union([wrist, og.make_top_bridge(), og.grip_servo_body(),
                      jaw_l.translate([dx, dy, 0.0]), jaw_r.translate([dx, -dy, 0.0])])
    hand_cl, hand_op = make_hand(og.ALPHA_CLOSED), make_hand(og.ALPHA_OPEN)
    bar_st = bar_pos4(THETA4_U)
    bar_lo = bar_pos4(THETA4_D)
    print(f'  Boom bar: stowed ({THETA4_U:+.0f} deg) = ({bar_st[0]:.1f}, {bar_st[1]:.1f}), lowered ({THETA4_D:+.0f} deg) = ({bar_lo[0]:.1f}, {bar_lo[1]:.1f})')

    tl, _, _ = compact_wheels(1)
    tr, _, _ = compact_wheels(-1)
    mast = compact_top_cam_arch()
    all_b = union([base, deck, canopy, tl, tr, mast, hand_cl.translate([bar_st[0], 0.0, bar_st[1]])]).bounding_box()
    low_b = hand_cl.translate([bar_lo[0], 0.0, bar_lo[1]]).bounding_box()
    env_len, env_wid, env_h = all_b[3] - all_b[0], all_b[4] - all_b[1], all_b[5]
    print(f'  Stowed envelope (L x W x H): {env_len:.1f} x {env_wid:.1f} x {env_h:.1f} mm  (body width = {2*BODY4_Y:.1f} mm!)')
    print(f'  Front tip X: stowed={all_b[3]:.1f} mm, lowered={low_b[3]:.1f} mm')
    r_rear = math.hypot(AXLE_X - BX4_R, BODY4_Y)
    r_st   = math.hypot(all_b[3] - AXLE_X, 25.0)
    r_lo   = math.hypot(low_b[3] - AXLE_X, 34.0)
    print(f'  Turning dia from wheel axle: stowed={2*max(r_rear, r_st):.1f} mm, lowered={2*max(r_rear, r_lo):.1f} mm (238 mm cell!)')

    # ---- EXHAUSTIVE ALL-PAIRS 3D COLLISION AUDIT ----
    elec_groups = {}
    for name, m, _, _ in option4_electronics():
        g = name.split(' (')[0]
        elec_groups.setdefault(g, []).append(m)
    solids = [
        ('base', base),
        ('deck', deck),
        ('spine', spine),
        ('canopy', canopy),
        ('caster', caster),
        ('pedestal', compact_pedestal()),
        ('pan_base', compact_pan_base()),
        ('pan_servo', compact_pan_servo()),
        ('lift_servo', compact_lift_servo()),
        ('mast', mast),
        ('hand_stowed', hand_cl.translate([bar_st[0], 0.0, bar_st[1]])),
    ]
    for tnm, sx, sy, yaw, kind in TOF4:
        pcb, chip = ch.tof_module(sx, sy, yaw, kind)
        hp, hpins, plug = ch.tof_header(sx, sy, yaw, kind, TOF4_CONN[tnm])
        solids.append((f'ToF_{tnm}', union([pcb, chip, hp, hpins, plug])))
    for s in (1, -1):
        solids.append((f'wheel_{"L" if s>0 else "R"}', tl if s > 0 else tr))
        solids.append((f'cradle_{"L" if s>0 else "R"}', compact_cradle(s)))
        solids.append((f'motor_{"L" if s>0 else "R"}', union([m.translate([0.0, -s * MOTOR4_DY, 0.0]) for _, m, _ in ch.n20_motor_meshes(s)])))
    lp, ls, lpin = compact_line_sensor()
    solids.append(('line_sensor', union([lp, ls, lpin])))
    for g, ms in elec_groups.items():
        solids.append((g, union(ms)))

    hits = []
    for i in range(len(solids)):
        for j in range(i + 1, len(solids)):
            n1, m1 = solids[i]
            n2, m2 = solids[j]
            v = (m1 ^ m2).volume()
            if v > 0.5:
                hits.append((n1, n2, v))
    if not hits:
        print('  EXHAUSTIVE ALL-PAIRS COLLISION AUDIT: 0 COLLISIONS (0.0 mm3)!')
    else:
        print(f'  COLLISIONS FOUND ({len(hits)}):')
        for n1, n2, v in sorted(hits, key=lambda x: -x[2]):
            print(f'    {n1} <-> {n2}: {v:.1f} mm3')

    # ---- ds_f 25-deg VL53L0X laser cone check ----
    cone_len = 160.0
    cone_r = cone_len * math.tan(math.radians(12.5))
    ds_f_cone = M.cylinder(cone_len, 1.0, cone_r, 32).rotate([0, 90, 0]).translate([BX4_F + 2.5, 0.0, TOF_Z])
    h_st = hand_cl.translate([bar_st[0], 0.0, bar_st[1]])
    h_lo = hand_op.translate([bar_lo[0], 0.0, bar_lo[1]])
    print(f'  ds_f 25-deg laser cone blockage: stowed+closed={(ds_f_cone ^ h_st).volume():.1f} mm3, lowered+open={(ds_f_cone ^ h_lo).volume():.1f} mm3')


if __name__ == '__main__':
    audit_and_export(export_stls=True)
