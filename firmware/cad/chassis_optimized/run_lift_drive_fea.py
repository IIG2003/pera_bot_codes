#!/usr/bin/env python3
"""One-sided lift drive check: only the LEFT lower lift link is driven (MG90S); the right links are free
hinges, which can only push along their own length. So the hand's weight on the right half crosses the
Optimus base plate to the left ear. Worst case modelled here: the left ear pivots hold everything, the
right ear carries nothing. 3 g bump, hand + 50 g block.

Reports the right-ear droop (the hand tilts by droop / 122 mm) and the plate's FoS.
Run:  python run_lift_drive_fea.py
"""
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
for p in (str(HERE), str(HERE.parent / 'chassis')):
    if p not in sys.path:
        sys.path.insert(0, p)

import fea_engine as fe
import make_claw as claw
import make_optimus_gripper as og

SHOCK, G = 3.0, 9.81
HAND_G, BLOCK_G = 49.0, 50.0


def ear(side):
    cx, cz = claw.C_OFF
    def f(c):
        near = ((c[:, 0] - cx) ** 2 + (c[:, 2] - cz) ** 2 <= 4.5 ** 2) | ((c[:, 0] - cx) ** 2 + (c[:, 2] - cz - claw.LINK_H) ** 2 <= 4.5 ** 2)
        return near & (side * c[:, 1] >= claw.FRAME_Y[0] - og.EAR_PAD - 0.5)
    return f


def run(m, label, fixed, vox=(1.2, 1.2, 1.0)):
    occ, org, d = fe.voxelize_manifold(m, vox)
    load = (lambda c: (c[:, 0] >= 8) & (c[:, 0] <= 36) & (np.abs(c[:, 1]) <= 22) & (c[:, 2] >= og.Z_BASE_BOT + og.Z_BASE_T - 1.2),
            np.array([0.0, 0.0, -(HAND_G + BLOCK_G) / 1000 * SHOCK * G]))
    t = time.time()
    r = fe.solve_fea('optimus base', label, occ, org, d, fe.FDMMaterial(), 2, fixed, [load],
                     gravity_vec=np.array([0, 0, -SHOCK * G]))   # m/s^2
    # droop of the right ear relative to the left
    print(f'  {label}: max vM {r.max_von_mises_mpa:5.1f} MPa (p99 {r.p99_von_mises_mpa:4.1f}), FoS {r.fos_overall:4.1f}, '
          f'max disp {r.max_disp_mm:.3f} mm -> hand tilt {math.degrees(math.atan(r.max_disp_mm / 122.0)):.2f} deg  [{time.time() - t:.0f} s]',
          flush=True)
    hot = r.elem_vm > 0.5 * r.max_von_mises_mpa
    pts = r.elem_centers[hot]; v = r.elem_vm[hot]; o = np.argsort(-v)[:5]
    print('     hot spots:', '; '.join(f'({pts[i][0]:.0f},{pts[i][1]:.0f},{pts[i][2]:.0f}) {v[i]:.0f}' for i in o), flush=True)
    return r


if __name__ == '__main__':
    base = og.make_base_plate()
    print(f'optimus base plate {base.volume():.0f} mm3; load {(HAND_G + BLOCK_G):.0f} g x {SHOCK:g} g')
    run(base, 'one-sided drive (left ear only)', ear(1))
    run(base, 'both ears held (ideal)', lambda c: ear(1)(c) | ear(-1)(c))
