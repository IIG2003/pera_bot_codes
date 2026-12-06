#!/usr/bin/env python3
"""Topology-optimized top cover (FEA-guided, like the rest of chassis_optimized/).

FEA of the plain 1.8 mm shell (chassis/make_top_cover.py) under a 40 N hand press on the big roof plus 3 g
shock: 8.1 mm sag, 65 MPa peak, FoS 0.6 -> it would crack. A flat plate is the weak point, so material
moves from where the strain energy is low into ribs where the load runs:

  - rib grid under the big roof (2.0 mm wide, 7 mm deep; the DevEBox is 13 mm below the roof) plus a
    perimeter rib, carrying the press load into the walls
  - the roof skin between the ribs and the low-stress middles of the walls are perforated: 4.5 mm hex
    holes in the roofs (print on the bed / bridge cleanly), 4.5 mm diamond holes in the walls (self-
    supporting); they replace the vent slots and are too small for a finger or a pen
  - non-design (kept solid): 5 mm bands along every roof edge and step, wall bottoms (8 mm), wall tops,
    vertical corners, the 4 screw points, the OLED window frame, the joystick / button holes, the LED pipe

Same outline, openings, screw positions and deck fins as the plain cover, so the collision check and the
deck do not change. Validate: python run_cover_fea.py
"""
import functools
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
for p in (str(HERE), str(HERE.parent / 'chassis')):
    if p not in sys.path:
        sys.path.insert(0, p)

import make_top_cover as tc
from make_chassis import M, box, cyl, union, hull
from layouts import DECK

HEX_AF = 4.5          # hole across flats
WEB = 1.6             # web between holes
RIB_W, RIB_D = 2.0, 5.0
EDGE = 5.0            # solid band along roof edges / steps
ROOF_C = 115.0        # centre roof top
X0, XI, YI = tc.X0, tc.XI, tc.YI
FRONT_CI = tc.FRONT_C - tc.WALL        # centre section inner front face

RIB_X = [-44.0, -26.0, -8.0]           # ribs across the centre roof (constant x)
RIB_Y = [-24.0, 0.0, 24.0]


def _hex_grid(x0, x1, y0, y1, z0, z1, keep):
    """Hex holes (axis z) on a staggered grid inside the rectangle, skipping those that hit `keep`."""
    r = HEX_AF / 2 / math.cos(math.pi / 6)
    px, py = HEX_AF + WEB, (HEX_AF + WEB) * math.sqrt(3) / 2
    holes = []
    j, y = 0, y0 + r
    while y <= y1 - r:
        x = x0 + r + (px / 2 if j % 2 else 0.0)
        while x <= x1 - r:
            h = M.cylinder(z1 - z0, r, r, 6).rotate([0, 0, 30]).translate([x, y, z0])   # flats along x
            holes.append(h)
            x += px
        y += py
        j += 1
    if not holes:
        return None
    holes = union(holes)
    return holes - keep if keep is not None else holes


def _diamond_grid(axis, plane, u0, u1, z0, z1, keep):
    """Diamond holes through a wall: axis 'x' (wall at x = plane, u = y) or 'y' (wall at y = plane, u = x)."""
    d = HEX_AF / 2 * math.sqrt(2)              # half diagonal: 4.5 mm square turned 45 deg
    pu, pz = HEX_AF + WEB + 1.0, HEX_AF + WEB + 1.0
    holes = []
    j, z = 0, z0 + d
    while z <= z1 - d:
        u = u0 + d + (pu / 2 if j % 2 else 0.0)
        while u <= u1 - d:
            pts = []
            for du, dz in ((d, 0), (-d, 0), (0, d), (0, -d)):
                for n in (plane - 3.0, plane + 3.0):
                    pts.append((n, u + du, z + dz) if axis == 'x' else (u + du, n, z + dz))
            holes.append(hull(pts))
            u += pu
        z += pz / 2
        j += 1
    if not holes:
        return None
    holes = union(holes)
    return holes - keep if keep is not None else holes


@functools.lru_cache(maxsize=None)
def make_top_cover_opt():
    plain = tc.make_top_cover()
    # vents are replaced by the perforation: start from the shell without them
    tc_vents = union([hull([(x + dx, y, z) for dx in (-1.0, 1.0) for y in (ya, yb) for z in (110.0, 120.0)])
                      for x, ya, yb in tc.VENTS])
    shell = plain + (tc_vents ^ box(XI, FRONT_CI, -45.7, 45.7, ROOF_C - tc.WALL, ROOF_C))

    # ---- ribs under the centre roof (inside the cavity, joined to roof and walls)
    zr1 = ROOF_C - tc.WALL
    zr0 = zr1 - RIB_D
    ribs = [box(x - RIB_W / 2, x + RIB_W / 2, -45.7, 45.7, zr0, zr1 + 0.1) for x in RIB_X]
    ribs += [box(XI, FRONT_CI, y - RIB_W / 2, y + RIB_W / 2, zr0, zr1 + 0.1) for y in RIB_Y]
    ribs += [box(XI, FRONT_CI, s * 45.7 - (RIB_W if s > 0 else 0), s * 45.7 + (0 if s > 0 else RIB_W), zr0, zr1 + 0.1)
             for s in (1, -1)]                                                   # side perimeter ribs
    ribs += [box(XI, XI + RIB_W, -45.7, 45.7, zr0, zr1 + 0.1),                   # rear and front perimeter ribs
             box(FRONT_CI - RIB_W, FRONT_CI, -45.7, 45.7, zr0, zr1 + 0.1)]
    ribs = union(ribs) - cyl(*tc.KY_LED, 90.0, 120.0, 3.0, 32)                  # keep the light pipe open
    part = union([shell, ribs])

    # ---- non-design keep zones (solid)
    keep = [cyl(*tc.KY_LED, 80.0, 120.0, 7.5, 32),
            cyl(tc.STICK[0], tc.STICK[1], 70.0, 90.0, tc.STICK[2] + 3.5, 32)]
    keep += [cyl(x, y, 70.0, 90.0, 4.6, 24) for x, y in tc.BUTTONS]
    for _, p, ax in tc.FINS:                                                    # screw bosses in the walls
        keep.append(cyl(p[0], p[1], p[2] - 7.0, p[2] + 7.0, 7.0, 24))
    x0, x1, y0, y1 = tc.OLED_WIN
    keep.append(box(x0 - 4, x1 + 4, y0 - 4, y1 + 4, 60, 120))
    keep_u = union(keep)

    # ---- roof perforation between the ribs (centre roof), 5 mm solid edge band
    cuts = []
    rib_keep = union([box(x - RIB_W / 2 - 0.8, x + RIB_W / 2 + 0.8, -60, 60, 60, 120) for x in RIB_X]
                     + [box(-70, 20, y - RIB_W / 2 - 0.8, y + RIB_W / 2 + 0.8, 60, 120) for y in RIB_Y])
    g = _hex_grid(XI + EDGE, FRONT_CI - EDGE, -45.7 + EDGE, 45.7 - EDGE, zr1 - 1.0, ROOF_C + 1.0, union([keep_u, rib_keep]))
    if g is not None:
        cuts.append(g)
    # wing roofs: left joystick roof (z 84) and right MPU roof (z 90)
    for (xa, xb, ya, yb, top) in ((XI, 14.7, 47.7, YI, 84.0), (XI, -12.8, -YI, -47.7, 90.0)):
        g = _hex_grid(xa + EDGE, xb - EDGE, ya + EDGE - 1.0, yb - EDGE + 1.0, top - tc.WALL - 1.0, top + 1.0, keep_u)
        if g is not None:
            cuts.append(g)

    # ---- wall perforation (low-stress middles); bottoms 8 mm, tops 5 mm, corners 6 mm solid
    walls = [
        ('x', X0 + tc.WALL / 2, -20.0, 20.0, 61.0 + 8.0, ROOF_C - 5.0),         # rear wall, flat part
        ('y', 45.7 + tc.WALL / 2 + 0.1, -58.0, 4.0, 84.0 + 5.0, ROOF_C - 5.0),  # centre side wall above the left wing
        ('y', -45.7 - tc.WALL / 2 - 0.1, -58.0, -17.0, 90.0 + 5.0, ROOF_C - 5.0),   # above the MPU roof
        ('y', tc.YO - tc.WALL / 2, -36.0, 8.0, 61.0 + 8.0, 84.0 - 5.0),        # left wing outer wall
        ('y', -tc.YO + tc.WALL / 2, -36.0, -15.0, 61.0 + 8.0, 90.0 - 5.0),     # right wing outer wall (MPU bay)
    ]
    for axis, plane, ua, ub, za, zb in walls:
        g = _diamond_grid(axis, plane, ua, ub, za, zb, keep_u)
        if g is not None:
            cuts.append(g)
    return part - union(cuts)


if __name__ == '__main__':
    a, b = tc.make_top_cover(), make_top_cover_opt()
    print('plain', round(a.volume()), 'opt', round(b.volume()), f'{100 * (b.volume() - a.volume()) / a.volume():+.1f}%',
          b.status().name, 'pieces', len(b.decompose()))
