#!/usr/bin/env python3
"""FEA check of the top cover, plain vs topology-optimized (H8 voxel FEA, fea_engine.py).

Load cases (cover screwed down; wall bottoms resting on the deck are held):
  press  40 N on a 30 mm disc in the middle of the big roof (someone leaning on it / a bag on the bus) + 3 g
  side   20 N push on the left wing wall + 20 N on the rear wall (squeezed in a bag) + 3 g
Pass: FoS >= 2 (FDM PLA, in-plane and layer adhesion) and roof sag well clear of the DevEBox (13 mm below).
Run:  python run_cover_fea.py [plain|opt|both]   (about 6 min per solve)
"""
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
for p in (str(HERE), str(HERE.parent / 'chassis')):
    if p not in sys.path:
        sys.path.insert(0, p)

import fea_engine as fe
import make_top_cover as tc
import make_top_cover_opt as tco

VOX = (1.0, 1.0, 0.9)
G = np.array([0.0, 0.0, -3 * 9.81])          # m/s^2 (fea_engine units)
CASES = {
    'press': [(lambda c: (c[:, 2] >= 114.0) & ((c[:, 0] + 27) ** 2 + c[:, 1] ** 2 <= 15 ** 2), np.array([0, 0, -40.0]))],
    'side': [(lambda c: (c[:, 1] >= tc.YO - 1.0) & (c[:, 0] > -40) & (c[:, 0] < 0) & (c[:, 2] > 66), np.array([0, -20.0, 0])),
             (lambda c: (c[:, 0] <= tc.X0 + 1.0) & (np.abs(c[:, 1]) < 25) & (c[:, 2] > 75), np.array([20.0, 0, 0]))],
}


def run(name, m):
    occ, org, vox = fe.voxelize_manifold(m, VOX)
    mat = fe.FDMMaterial()
    out = {}
    for case, loads in CASES.items():
        t = time.time()
        r = fe.solve_fea(f'top cover ({name})', case, occ, org, vox, mat, 2,
                         lambda c: c[:, 2] <= 61.0 + VOX[2], loads, gravity_vec=G)
        out[case] = r
        print(f'  {name:5s} {case:5s}: max vM {r.max_von_mises_mpa:5.1f} MPa (p99 {r.p99_von_mises_mpa:4.1f}), '
              f'sag {r.max_disp_mm:5.2f} mm, FoS {r.fos_overall:4.1f}  [{time.time() - t:.0f} s]', flush=True)
        hot = r.elem_vm > 0.5 * r.max_von_mises_mpa                    # where the peak stresses are
        if hot.any():
            pts = r.elem_centers[hot]
            order = np.argsort(-r.elem_vm[hot])[:8]
            print('        hot spots (x, y, z mm: MPa):', '; '.join(
                f'({pts[i][0]:.0f}, {pts[i][1]:.0f}, {pts[i][2]:.0f}): {r.elem_vm[hot][i]:.0f}' for i in order), flush=True)
        print(f'        elements above 19 MPa (FoS < 2): {(r.elem_vm > 19.0).sum()} of {len(r.elem_vm)}', flush=True)
    return out


if __name__ == '__main__':
    which = sys.argv[1] if len(sys.argv) > 1 else 'both'
    parts = {'plain': tc.make_top_cover, 'opt': tco.make_top_cover_opt}
    for n in (('plain', 'opt') if which == 'both' else (which,)):
        m = parts[n]()
        print(f'{n}: {m.volume():.0f} mm3 = {m.volume() / 1000 * 1.24:.1f} g solid PLA', flush=True)
        run(n, m)
