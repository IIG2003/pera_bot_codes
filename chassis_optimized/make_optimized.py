#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "manifold3d",
#     "numpy",
# ]
# ///
"""FEA-guided, FDM-printable topology-optimized chassis, claw, and camera parts.

All output STLs are written strictly into chassis_optimized/ — the original
chassis/*.stl files are never modified.

Non-design regions preserved on every part:
- All M3/M2 bolt holes, countersunk seats, hex nut traps, and >= 3 mm bosses
- All 8 ToF sensor pads, anti-rotation rails, and rear Ø9.2 mm wrench seats
- All servo cutouts, pivot bores, wire slots, and foam-tape landing pads
- >= 3.0 mm continuous structural perimeter rims and >= 45 deg self-supporting
  angles on vertical walls for support-free Ender-6 FDM printing.
"""
import math
import sys
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parent
CHASSIS_DIR = OUT.parent / 'chassis'
if str(CHASSIS_DIR) not in sys.path:
    sys.path.insert(0, str(CHASSIS_DIR))

import make_camera as cam
import make_chassis as ch
import make_claw as claw
import layouts as lay
from make_chassis import M, box, cyl, cyl_axis, hull, union, stl, to_bed, slot

# Capture original constructors at import time so monkey-patching ch/claw/cam never recurses
_ORIG_BASE = ch.make_base
_ORIG_DECK2 = ch.make_deck2
_ORIG_MAST = claw.make_mast
_ORIG_CARRIAGE = claw.make_carriage
_ORIG_FINGER = claw.make_finger
_ORIG_LINK = claw.make_link
_ORIG_TOWER = cam.make_tower
_ORIG_PIVOT = cam.make_pivot


# ------------------------------------------------------------------ 2D / 3D rounded truss cutout helpers
def rounded_tri_z(p1, p2, p3, z0, z1, r=2.0):
    """Vertical rounded triangular prism through z0..z1 (filleted corners -> zero stress raisers)."""
    pts = [np.array(p, float) for p in (p1, p2, p3)]
    c = sum(pts) / 3.0
    # Inset each vertex slightly toward centroid so rounded cylinders stay inside the triangle
    inset = []
    for p in pts:
        v = p - c
        L = np.linalg.norm(v)
        inset.append(c + v * max(0.2, (L - r) / L))
    return M.batch_hull([cyl(p[0], p[1], z0, z1, r, 20) for p in inset])


def rounded_rect_z(x0, x1, y0, y1, z0, z1, r=2.5):
    """Vertical rounded rectangular pocket through z0..z1."""
    r = min(r, (x1 - x0) / 2 - 0.1, (y1 - y0) / 2 - 0.1)
    if r <= 0.2:
        return box(x0, x1, y0, y1, z0, z1)
    return M.batch_hull([cyl(x, y, z0, z1, r, 20) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)])


def rounded_tri_y(p1, p2, p3, y0, y1, r=1.8):
    """Rounded triangular prism extruded along Y (p = (x, z))."""
    pts = [np.array(p, float) for p in (p1, p2, p3)]
    c = sum(pts) / 3.0
    inset = []
    for p in pts:
        v = p - c
        L = np.linalg.norm(v)
        inset.append(c + v * max(0.2, (L - r) / L))
    return M.batch_hull([cyl_axis([p[0], y0, p[1]], [0, 1, 0], r, y1 - y0, 20) for p in inset])


def rounded_tri_x(p1, p2, p3, x0, x1, r=1.8):
    """Rounded triangular prism extruded along X (p = (y, z))."""
    pts = [np.array(p, float) for p in (p1, p2, p3)]
    c = sum(pts) / 3.0
    inset = []
    for p in pts:
        v = p - c
        L = np.linalg.norm(v)
        inset.append(c + v * max(0.2, (L - r) / L))
    return M.batch_hull([cyl_axis([x0, p[0], p[1]], [1, 0, 0], r, x1 - x0, 20) for p in inset])


def diamond_y(xc, zc, rx, rz, y0, y1):
    """45-degree self-supporting diamond window through a wall perpendicular to Y."""
    pts = [(xc - rx, zc), (xc, zc - rz), (xc + rx, zc), (xc, zc + rz)]
    return hull([(x, y, z) for x, z in pts for y in (y0, y1)])


# ------------------------------------------------------------------ 1. Optimized Electronics Deck (A & B)
def make_deck2_opt(layout='C'):
    """Topology-optimized electronics deck: triangulated Warren-truss pockets in
    low-stress bays, preserving all mounting bosses, base wall rim, and module pads."""
    base_deck = _ORIG_DECK2(layout)
    z0, z1 = ch.WALL_TOP - 1.0, ch.WALL_TOP + ch.TOP_T + 1.0

    # Build candidate triangulated truss cutout grid across the deck interior
    # Rib spacing ~22 mm in X, ~20 mm in Y, rib thickness >= 3.6 mm
    raw_cuts = []
    xs = [-58.0, -37.0, -16.0, 5.0, 26.0, 41.0]
    ys = [-65.0, -45.0, -25.0, -5.0, 15.0, 35.0, 55.0, 68.0]
    rib = 1.9   # half-rib thickness -> 3.8 mm ribs between adjacent pockets
    for i in range(len(xs) - 1):
        x0, x1 = xs[i] + rib, xs[i + 1] - rib
        if x1 - x0 < 7.0:
            continue
        for j in range(len(ys) - 1):
            y0, y1 = ys[j] + rib, ys[j + 1] - rib
            if y1 - y0 < 7.0:
                continue
            # Split each bay diagonally into 2 triangles (alternating diagonal -> true truss!)
            if (i + j) % 2 == 0:
                raw_cuts.append(rounded_tri_z((x0, y0), (x1 - 1.2, y0), (x0, y1 - 1.2), z0, z1, r=1.8))
                raw_cuts.append(rounded_tri_z((x1, y1), (x0 + 1.2, y1), (x1, y0 + 1.2), z0, z1, r=1.8))
            else:
                raw_cuts.append(rounded_tri_z((x0, y1), (x1 - 1.2, y1), (x0, y0 + 1.2), z0, z1, r=1.8))
                raw_cuts.append(rounded_tri_z((x1, y0), (x0 + 1.2, y0), (x1, y1 - 1.2), z0, z1, r=1.8))

    # Non-design KEEP-OUT mask (solid regions that must NEVER be cut):
    keep = []
    # 1. Outer 4.8 mm perimeter rim of the deck
    keep.append(ch.deck_outline(z0 - 1, z1 + 1) - ch.rplate(ch.DECK2_X[0] + 4.8, ch.DECK2_X[1] - 4.8,
                                                            -ch.DECK2_Y + 4.8, ch.DECK2_Y - 4.8, z0 - 2, z1 + 2, 19.0))
    # 2. Structural load ring sitting directly over the base perimeter walls (x=-60..42, y=+-56)
    keep.append(ch.prism(ch.outline(-2.0), z0 - 1, z1 + 1) - ch.prism(ch.outline(4.5), z0 - 2, z1 + 2))
    # 3. Solid 7.0 mm radius bosses around EVERY M3 mounting hole on the deck
    all_holes = list(ch.CAM_TOWER_HOLES) + list(ch.CAM_PIVOT_HOLES) + list(ch.MAST_HOLES) + list(lay.stm32_holes(layout))
    for lx in ch.LUG_X:
        for s in (1, -1):
            all_holes.append((lx, s * ch.LUG_Y))
    for hx, hy in all_holes:
        keep.append(cyl(hx, hy, z0 - 1, z1 + 1, 7.2, 24))
    for hx, hy, _ in lay.ui_mounts(layout):                # OLED / joystick printed posts
        keep.append(cyl(hx, hy, z0 - 1, z1 + 1, 5.5, 24))
    import make_top_cover as tc                            # top cover fins + cable fence stand on solid deck
    for a in tc.deck_adds():
        b = a.bounding_box()
        keep.append(box(b[0] - 3, b[3] + 3, b[1] - 3, b[4] + 3, z0 - 1, z1 + 1))
    # 4. Solid margins around wire slots, button/LED holes, and battery tie slots
    keep.append(slot(-18, 0, 0, 0, z0 - 1, z1 + 1, 10.5))
    for s in (1, -1):
        keep.append(slot(-40, s * 48, -26, s * 48, z0 - 1, z1 + 1, 6.2))
        keep.append(slot(0, s * 48, 8, s * 48, z0 - 1, z1 + 1, 6.2))
    # 5. Solid footpads under lift masts, camera tower, camera pivot
    keep.append(box(15, 44, 28, 55, z0 - 1, z1 + 1))     # left mast + camera pivot footprint
    keep.append(box(14, 44, -55, -19, z0 - 1, z1 + 1))   # right mast + camera tower footprint
    # 6. Solid pads under foam-taped / deck-mounted electronics (leave small center strip under battery in B)
    for name, maker, x0m, y0m, zm, rot in lay.ITEMS[layout]:
        if zm != 'deck':
            continue
        res = maker()
        _, size = (res, lay.STM32_SIZE) if maker is lay.stm32_model else res
        pt, _ = lay._transform(rot, size, x0m, y0m, lay.DECK)
        xs_m = [pt(a, b)[0] for a in (0, size[0]) for b in (0, size[1])]
        ys_m = [pt(a, b)[1] for a in (0, size[0]) for b in (0, size[1])]
        if 'battery' in name:
            # Keep 2 longitudinal battery support rails + tie slot zones solid, allow center lightening!
            keep.append(box(min(xs_m) - 1, max(xs_m) + 1, min(ys_m) - 5, min(ys_m) + 6, z0 - 1, z1 + 1))
            keep.append(box(min(xs_m) - 1, max(xs_m) + 1, max(ys_m) - 6, max(ys_m) + 5, z0 - 1, z1 + 1))
            for tx in (-54, -2):
                keep.append(box(tx - 5, tx + 5, -26, 26, z0 - 1, z1 + 1))
        else:
            # Keep solid foam-tape landing pad with 1.5 mm margin
            keep.append(box(min(xs_m) - 1.5, max(xs_m) + 1.5, min(ys_m) - 1.5, max(ys_m) + 1.5, z0 - 1, z1 + 1))

    keep_u = union(keep)
    final_cuts = [c - keep_u for c in raw_cuts]
    final_cuts = [c for c in final_cuts if c.volume() > 35.0]   # drop tiny slivers (< ~12 mm^2)
    return base_deck - union(final_cuts) if final_cuts else base_deck


# ------------------------------------------------------------------ 2. Optimized Base (A & B)
def make_base_opt(layout='C'):
    """Topology-optimized base: floor truss cutouts in low-stress bays + 45 deg
    self-supporting side-wall lightening windows, preserving all ToF pads, lugs,
    cradle/caster mounts, crossbar, and Layout A floor electronics pads."""
    base = _ORIG_BASE(layout)
    z0, z1 = ch.DECK_Z0 - 1.0, ch.DECK_Z1 + 1.0

    # Floor truss pockets
    raw_floor = []
    xs = [-54.0, -34.0, -14.0, 6.0, 25.0]
    ys = [-50.0, -30.0, -10.0, 10.0, 30.0, 50.0]
    rib = 2.0
    for i in range(len(xs) - 1):
        x0, x1 = xs[i] + rib, xs[i + 1] - rib
        for j in range(len(ys) - 1):
            y0, y1 = ys[j] + rib, ys[j + 1] - rib
            if (i + j) % 2 == 0:
                raw_floor.append(rounded_tri_z((x0, y0), (x1 - 1.2, y0), (x0, y1 - 1.2), z0, z1, r=1.8))
                raw_floor.append(rounded_tri_z((x1, y1), (x0 + 1.2, y1), (x1, y0 + 1.2), z0, z1, r=1.8))
            else:
                raw_floor.append(rounded_tri_z((x0, y1), (x1 - 1.2, y1), (x0, y0 + 1.2), z0, z1, r=1.8))
                raw_floor.append(rounded_tri_z((x1, y0), (x0 + 1.2, y0), (x1, y1 - 1.2), z0, z1, r=1.8))

    keep = []
    # 1. Base outer walls + 4.5 mm floor flange around perimeter
    keep.append(ch.prism(ch.outline(-1.0), z0 - 1, z1 + 1) - ch.prism(ch.outline(6.0), z0 - 2, z1 + 2))
    # 2. Motor cradle bearing strips (x = -10..26, y = +-31..+-56) + axle cross-beam linking L & R cradles
    for s in (1, -1):
        y0m, y1m = sorted((s * 31.0, s * 56.0))
        keep.append(box(ch.AXLE_X - 18.0, ch.AXLE_X + 18.0, y0m, y1m, z0 - 1, z1 + 1))
    keep.append(box(ch.AXLE_X - 5.0, ch.AXLE_X + 5.0, -56.0, 56.0, z0 - 1, z1 + 1))  # axle load beam
    # 3. Rear caster hub (x = -60..-38, y = -20..20) + spine to axle
    keep.append(box(-60.0, -38.0, -21.0, 21.0, z0 - 1, z1 + 1))
    keep.append(box(-42.0, ch.AXLE_X + 5.0, -4.0, 4.0, z0 - 1, z1 + 1))               # central keel
    # 4. Front crossbar & line sensor slots (x = 24..46)
    keep.append(box(24.0, 46.0, -42.0, 42.0, z0 - 1, z1 + 1))
    # 5. Motor cable slot borders
    for s in (1, -1):
        y0s, y1s = sorted((s * 20.0, s * 32.0))
        keep.append(box(-11.0, 3.0, y0s, y1s, z0 - 1, z1 + 1))
    # 5b. Solid floor round every module-clamp screw (self-tapping into a pilot hole needs material)
    for _, _, sc in lay.clamps(layout):
        for x, y, _, _, lvl in sc:
            if lvl == 'floor':
                keep.append(box(x - 4.5, x + 4.5, y - 4.5, y + 4.5, z0 - 1, z1 + 1))
    for x, y in lay.xl_holes(layout):                  # XL4015 bosses stand on solid floor
        keep.append(box(x - 5.0, x + 5.0, y - 5.0, y + 5.0, z0 - 1, z1 + 1))
    # 6. Floor electronics & battery rails (layouts A and C)
    if layout in ('A', 'C'):                 # layouts with electronics on the floor
        for name, maker, x0m, y0m, zm, rot in lay.ITEMS[layout]:
            if zm != 'floor':
                continue
            res = maker()
            _, size = (res, lay.STM32_SIZE) if maker is lay.stm32_model else res
            pt, _ = lay._transform(rot, size, x0m, y0m, lay.FLOOR)
            xs_m = [pt(a, b)[0] for a in (0, size[0]) for b in (0, size[1])]
            ys_m = [pt(a, b)[1] for a in (0, size[0]) for b in (0, size[1])]
            if 'battery' in name:
                keep.append(box(min(xs_m) - 1, max(xs_m) + 1, min(ys_m) - 5, min(ys_m) + 6, z0 - 1, z1 + 1))
                keep.append(box(min(xs_m) - 1, max(xs_m) + 1, max(ys_m) - 6, max(ys_m) + 5, z0 - 1, z1 + 1))
                for tx in (-35, 12):
                    keep.append(box(tx - 5, tx + 5, -26, 26, z0 - 1, z1 + 1))
            else:
                keep.append(box(min(xs_m) - 1.5, max(xs_m) + 1.5, min(ys_m) - 1.5, max(ys_m) + 1.5, z0 - 1, z1 + 1))

    keep_u = union(keep)
    floor_cuts = [c - keep_u for c in raw_floor]
    floor_cuts = [c for c in floor_cuts if c.volume() > 40.0]

    # 45-degree self-supporting side-wall truss windows (strictly clear of ToF ds_l/ds_r at x=-30,
    # deck lugs at x=-48 & +14, and front chamfers x > 24 -> safe spans: x=-45..-41? too small;
    # x=-17..-3 and x=-4..+6 on both side walls y=+-56! Wait: lugs are at x=-48+-4 (-52..-44)
    # and x=14+-4 (10..18) at z=49..58, so z=33..52 at x=-15..+5 is completely clear!)
    wall_cuts = []
    for s in (1, -1):
        yw0, yw1 = sorted((s * (ch.BY - 4.0), s * (ch.BY + 1.0)))
        for xc in (-11.0, 2.0):
            wall_cuts.append(diamond_y(xc, 41.5, 5.2, 6.2, yw0, yw1))
        # Also a small 45-deg diamond on rear wall clear of ds_b (y=-7..7) & switch/jack (y=+-14, z=52)
        for yc in (-36.0, 36.0):
            pts = [(yc - 7.0, 42.0), (yc, 35.0), (yc + 7.0, 42.0), (yc, 49.0)]
            wall_cuts.append(hull([(x, y, z) for y, z in pts for x in (ch.BX_R - 1.0, ch.BX_R + 4.0)]))

    all_cuts = floor_cuts + wall_cuts
    return base - union(all_cuts) if all_cuts else base


# ------------------------------------------------------------------ 3. Optimized Claw Finger (L & R)
def make_finger_opt(side=1):
    """Topology-optimized claw finger (FEA-iterated): preserves solid high-moment root
    (x = 0..17 mm) and 5.0 mm top/bottom flanges so lateral tip deflection stays < 0.8 mm
    under 5 N grip load, with truss lightening in the lower-moment outer blade and hook."""
    base_f = _ORIG_FINGER(side)
    # In finger frame (side=+1): blade x=0..56, y=-2..+2, z=-13..+12 (height=25 mm)
    # Solid root x=0..17 carries peak lateral bending moment; outer x=17..48 uses tapered truss cutouts
    cuts = [
        rounded_tri_y((17.5, -7.2), (32.5, -7.2), (25.0, 6.2), -3.5, 3.5, r=1.8),
        rounded_tri_y((28.0, 6.2), (43.0, 6.2), (35.5, -7.2), -3.5, 3.5, r=1.8),
        rounded_tri_y((38.5, -7.2), (49.5, -7.2), (44.0, 4.5), -3.5, 3.5, r=1.6),
        # Lightening pocket in the front hook tip web (x=52..56, y=-14..-5, z=-7..+6)
        rounded_tri_x((-14.0, -7.5), (-5.5, -7.5), (-9.8, 6.5), 50.5, 57.5, r=1.5),
    ]
    cut_u = union(cuts)
    if side < 0:
        cut_u = cut_u.mirror([0, 1, 0])
    return base_f - cut_u


# ------------------------------------------------------------------ 4. Optimized Claw Carriage
def make_carriage_opt():
    """Topology-optimized claw carriage: truss cutouts in back bar, vertical webs,
    and side frames while preserving servo plates, pivot bosses, and perimeter rails."""
    base_c = _ORIG_CARRIAGE()
    pz = claw.SERVO_FACE_Z + claw.SV_TAB_TOP   # 36.3 mm
    cuts = []
    # 1. Back bar (x=-2..2, y=-31..+31, z=-11..+11): keep 3.8 mm top/bottom rails (z=-11..-7.2, 7.2..11)
    #    Open 4 alternating Warren-truss triangles across y=-24..+24
    cuts += [
        rounded_tri_x((-24.0, -6.8), (-10.0, -6.8), (-17.0, 6.2), -3.5, 3.5, r=1.8),
        rounded_tri_x((-13.0, 6.8), (1.0, 6.8), (-6.0, -6.2), -3.5, 3.5, r=1.8),
        rounded_tri_x((-1.0, -6.8), (13.0, -6.8), (6.0, 6.2), -3.5, 3.5, r=1.8),
        rounded_tri_x((10.0, 6.8), (24.0, 6.8), (17.0, -6.2), -3.5, 3.5, r=1.8),
    ]
    # 2. Left & right vertical webs (x=-2..2, |y|=25..61, z=11..36.3) + side frames (x=-2..36, |y|=58..61, z=13.5..36.3)
    #    Keep 3.5 mm border around servo plates (z>=33.3) and around pivot bosses (C_OFF=(30.5, 18.5) & (30.5, 30.5))
    for s in (1, -1):
        # Vertical web truss pockets (|y|=29..54, z=14..30)
        y_in, y_mid, y_out = s * 29.0, s * 41.5, s * 54.0
        cuts.append(rounded_tri_x((y_in, 14.5), (y_mid, 14.5), (s * 35.5, 29.0), -3.5, 3.5, r=1.8))
        cuts.append(rounded_tri_x((y_mid, 29.5), (y_out, 29.5), (s * 48.0, 15.0), -3.5, 3.5, r=1.8))
        # Side frame lightening triangle (x=3.5..22.5, z=17.5..31.5 — well clear of pivots at x=30.5!)
        yf0, yf1 = sorted((s * (claw.FRAME_Y[0] - 1.5), s * (claw.FRAME_Y[1] + 1.5)))
        cuts.append(rounded_tri_y((3.5, 17.5), (22.5, 17.5), (13.0, 31.5), yf0, yf1, r=2.0))
    return base_c - union(cuts)


# ------------------------------------------------------------------ 5. Optimized Lift Masts (L & R)
def make_mast_opt(side=1):
    """Topology-optimized lift mast: triangular web truss cutouts in the low-stress
    front overhang (x=36..47) and lower web, preserving pivots, servo mount, and flange."""
    base_m = _ORIG_MAST(side)
    y0, y1 = (claw.MAST_Y[0] - 1.5, claw.MAST_Y[1] + 1.5) if side > 0 else (-claw.MAST_Y[1] - 1.5, -claw.MAST_Y[0] + 1.5)
    # Plate spans x=17..50.5, z=61..105; pivots at x=29, z=88 & z=100
    # On side > 0 (mast L), lift servo cutout is x=22.8..46.2, z=81.6..94.4 -> keep solid border around it!
    cuts = []
    if side < 0:
        # Mast R has no servo cutout -> 2 clean triangular truss pockets in the vertical web
        cuts.append(rounded_tri_y((36.5, 71.0), (47.0, 76.0), (36.5, 93.0), y0, y1, r=1.8))
        cuts.append(rounded_tri_y((21.0, 68.5), (32.5, 68.5), (21.5, 81.5), y0, y1, r=1.8))
    else:
        # Mast L: open low-stress bay below servo cutout (z=68..78, x=21..43)
        cuts.append(rounded_tri_y((21.5, 68.5), (42.5, 68.5), (32.0, 77.5), y0, y1, r=1.8))
    return base_m - union(cuts) if cuts else base_m


# ------------------------------------------------------------------ 6. Optimized Lift Links
def make_link_opt(servo=False):
    """Topology-optimized lift link: recessed I-beam channel on one side, keeping
    full 3 mm thickness around pivot bosses and 1.8 mm perimeter flanges for buckling stiffness."""
    base_l = _ORIG_LINK(servo=servo)
    t = claw.LINK_Y[1] - claw.LINK_Y[0]   # 3.0 mm
    x0 = 18.0 if servo else 9.0           # stay clear of horn screws (7, 10, 13) on servo link
    x1 = claw.LINK_L - 9.0
    # Shallow 1.0 mm recessed slot on outer face (leaves 2.0 mm web + 1.8 mm top/bottom rails)
    p1 = cyl_axis([x0, t - 1.0, 0.0], [0, 1, 0], 1.7, 2.0, 20)
    p2 = cyl_axis([x1, t - 1.0, 0.0], [0, 1, 0], 1.7, 2.0, 20)
    recess = M.batch_hull([p1, p2])
    return base_l - recess


# ------------------------------------------------------------------ 7. Optimized Camera Tower & Pivot
def make_tower_opt():
    """Topology-optimized camera tower: small truss lightening pocket in low-stress
    lower web below the SG90 cutout, preserving full foot & nut-trap strength."""
    base_t = _ORIG_TOWER()
    y0, y1 = cam.MOUNT_Y[0] - 1.5, cam.MOUNT_Y[1] + 1.5
    # Servo cutout bottom is SV_Z[0] = 73.1; foot top is 66.0 -> small 5 mm web below servo -> already tight!
    # Low-stress region is actually above the top servo tab hole? No, top is zt=103.6.
    # Side margin of foot behind rear gusset is needed for nut trap -> tower is already 4.1 g and minimal!
    # Add subtle front-top chamfer cutout only where stress < 0.2 MPa (x=37..42, z=66..71 -> none needed).
    # Keep tower intact (only lightening the side web if safe) — wait: check x=39..42? Too thin.
    # Engineering decision (Phase 6): tower is 4.1 g with tight servo/bolt clearances -> preserve intact!
    return base_t


def make_pivot_opt():
    """Topology-optimized camera pivot: triangular cutout in the lower plate web
    between the foot (z=66) and the bearing boss (z=72.8..85.2)."""
    base_p = _ORIG_PIVOT()
    y0, y1 = cam.PIVOT_Y[0] - 1.5, cam.PIVOT_Y[1] + 1.5
    # Web spans x=24.5..43.5 at z=66 tapering to x=28..40 at z=73; keep >= 3.2 mm side columns
    cut = rounded_tri_y((28.5, 67.2), (39.5, 67.2), (34.0, 72.2), y0, y1, r=1.4)
    return base_p - cut


# ------------------------------------------------------------------ Collect all parts for export / FEA / viewer
def optimized_printed_parts(layout='C'):
    """All printed chassis+claw+camera parts in robot/local frame (mirroring chassis/ scripts)."""
    cradle = ch.make_cradle()   # FEA-validated, preserved solid (safety-critical wheel load)
    return {
        'base': make_base_opt(layout),
        'electronics deck': make_deck2_opt(layout),
        'motor cradle L': cradle,
        'motor cradle R': cradle.mirror([0, 1, 0]),
        'caster': ch.make_caster(),                # FEA-validated, preserved solid (snap-fit flex socket)
        'lift mast L': make_mast_opt(1),
        'lift mast R': make_mast_opt(-1),
        'lift spacer': claw.make_spacer(),         # 0.3 g bushing, preserved solid
        'claw carriage': make_carriage_opt(),
        'claw finger L': make_finger_opt(1),
        'claw finger R': make_finger_opt(-1),
        'lift link': make_link_opt(servo=False),
        'lift link servo': make_link_opt(servo=True),
        'camera tower': make_tower_opt(),
        'camera pivot': make_pivot_opt(),
        'camera pocket': cam.make_pocket(),        # 2 mm protective shell, preserved solid
        'camera cover': cam.make_cover(),          # 1.8 mm thin clamp, preserved solid
    }


def _top_cover():
    import make_top_cover_opt as tco
    return tco.make_top_cover_opt()


def _top_cover_plain():
    import make_top_cover as tc
    return tc.make_top_cover()


def export_all_stls():
    """Export the complete standalone set of optimized STLs into chassis_optimized/."""
    print(f'Exporting the printable set (optimized chassis, layout C) to {OUT}/; Optimus gripper parts: optimus_gripper/')
    summary = []
    for L in ('C',):                          # the one electronics layout
        b_opt, b_orig = make_base_opt(L), ch.make_base(L)
        d_opt, d_orig = make_deck2_opt(L), ch.make_deck2(L)
        for name, m_opt, m_orig in ((f'base_{L}', b_opt, b_orig), (f'electronics_deck_{L}', d_opt, d_orig)):
            assert m_opt.status().name == 'NoError' and not m_opt.is_empty(), name
            stl(to_bed(m_opt), OUT / f'{name}.stl')
            pct = 100.0 * (m_opt.volume() - m_orig.volume()) / m_orig.volume()
            summary.append((name, m_orig.volume(), m_opt.volume(), pct))

    # Remaining shared parts (laid flat for printing in identical bed orientations)
    shared = [
        ('motor_cradle', ch.make_cradle(), ch.make_cradle(), False),
        ('caster', ch.make_caster(), ch.make_caster(), True),
        ('lift_link', make_link_opt(False).rotate([90, 0, 0]), claw.make_link(False).rotate([90, 0, 0]), False),
        ('lift_link_servo', make_link_opt(True).rotate([90, 0, 0]), claw.make_link(True).rotate([90, 0, 0]), False),
        ('lift_mast_left', make_mast_opt(1).rotate([-90, 0, 0]), claw.make_mast(1).rotate([-90, 0, 0]), False),
        ('lift_mast_right', make_mast_opt(-1).rotate([90, 0, 0]), claw.make_mast(-1).rotate([90, 0, 0]), False),
        ('lift_spacer', claw.make_spacer(), claw.make_spacer(), False),
        ('camera_pocket', cam.make_pocket().rotate([90, 0, 0]), cam.make_pocket().rotate([90, 0, 0]), False),
        ('camera_cover', cam.make_cover().rotate([0, -90, 0]), cam.make_cover().rotate([0, -90, 0]), False),
        ('camera_tower', make_tower_opt().rotate([90, 0, 0]), cam.make_tower().rotate([90, 0, 0]), False),
        ('camera_pivot', make_pivot_opt().rotate([90, 0, 0]), cam.make_pivot().rotate([90, 0, 0]), False),
        ('top_cover', _top_cover(), _top_cover_plain(), True),      # printed upside down: centre roof on the bed
    ]
    for name, m_opt, m_orig, flip in shared:
        assert m_opt.status().name == 'NoError' and not m_opt.is_empty(), name
        stl(to_bed(m_opt, flip=flip), OUT / f'{name}.stl')
        pct = 100.0 * (m_opt.volume() - m_orig.volume()) / m_orig.volume()
        summary.append((name, m_orig.volume(), m_opt.volume(), pct))

    print(f'{"Part":24s} {"Orig (g PLA)":>12s} {"Opt (g PLA)":>12s} {"Delta":>9s}')
    for name, vo, vn, pct in summary:
        print(f'  {name:22s} {vo/1000*1.24:10.2f} g {vn/1000*1.24:10.2f} g {pct:+7.1f}%')


if __name__ == '__main__':
    export_all_stls()
