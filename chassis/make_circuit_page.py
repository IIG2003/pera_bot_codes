#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["manifold3d", "numpy"]
# ///
"""Builds the carrier PCB circuit page from the same CAD model the robot viewer uses.

Writes:
  pcb/carrier_circuit/index.html + carrier.json   (the published page: html fetches the json)
  pcb/carrier_circuit.html                        (one self-contained file to open locally)

Parts, pads and nets come from layouts.py (carrier_components, carrier_pins, carrier_nets,
CARRIER_PARTS), so a change there shows up in the robot model and on this page together.
Run:  uv run make_circuit_page.py
"""
import base64
import json
import math
from pathlib import Path

import numpy as np

import layouts as L

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
OUT_DIR = ROOT / 'pcb' / 'carrier_circuit'
TEMPLATE = HERE / 'circuit_page_template.html'


def mesh(m):
    msh = m.to_mesh()
    v = np.asarray(msh.vert_properties, np.float32)[:, :3].copy()
    v[:, 0] -= L.CARRIER_SIZE[0] / 2
    v[:, 1] -= L.CARRIER_SIZE[1] / 2
    v = np.round(v, 3).astype(np.float32)
    f = np.asarray(msh.tri_verts, np.uint32)
    return {'v': base64.b64encode(v.tobytes()).decode(), 'f': base64.b64encode(f.tobytes()).decode()}


def mst(points):
    """Edges of a minimum spanning tree over pads (KiCad-style ratsnest)."""
    n = len(points)
    if n < 2:
        return []
    inside, edges = {0}, []
    best = {j: (math.dist(points[0], points[j]), 0) for j in range(1, n)}
    while best:
        j = min(best, key=lambda k: best[k][0])
        edges.append([best[j][1], j])
        inside.add(j)
        del best[j]
        for k in best:
            d = math.dist(points[j], points[k])
            if d < best[k][0]:
                best[k] = (d, j)
    return edges


def build():
    comps = L.carrier_components()
    parts = []
    for ref, title, value, side, tier, info in L.CARRIER_PARTS:
        ms = [dict(key=k, colour=L.COL[k], **mesh(m)) for r, k, m in comps if r == ref]
        parts.append(dict(ref=ref, title=title, value=value, side=side, tier=tier, info=info, meshes=ms))
    P = L.carrier_pins()
    t = L.CARRIER_T
    nets = []
    for name, group, refs in L.carrier_nets():
        pins = [[r, p, round(P[(r, p)][0] - 38.0, 2), round(P[(r, p)][1] - 39.0, 2), P[(r, p)][2]] for r, p in refs]
        pts = [(a[2], a[3], 0.0) for a in pins]
        mcu = ''
        for r, p in refs:
            if r == 'J2':
                mcu = L.J2_PINS[int(p) - 1]
            elif r == 'J3':
                mcu = L.J3_PINS[int(p) - 1]
            if mcu and mcu[0] == 'P':
                break
        nets.append(dict(name=name, group=group, mcu=mcu if mcu.startswith('P') else '', pins=pins, edges=mst(pts)))
    conn = {k: v for k, v in L.CONN.items()}
    conn['J12'] = [f'{s} {n}' for s in ('S1', 'S2', 'S3') for n in ('GND', 'V+', 'SIG')]
    return dict(size=list(L.CARRIER_SIZE), t=t, parts=parts, nets=nets, conn=conn,
                j2=L.J2_PINS, j3=L.J3_PINS)


def main():
    data = build()
    js = json.dumps(data, separators=(',', ':'))
    tpl = TEMPLATE.read_text(encoding='utf-8')
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    (OUT_DIR / 'carrier.json').write_text(js, encoding='utf-8')
    (OUT_DIR / 'index.html').write_text(tpl.replace('/*INLINE*/null', 'null'), encoding='utf-8')
    (ROOT / 'pcb' / 'carrier_circuit.html').write_text(tpl.replace('/*INLINE*/null', js.replace('</', '<\\/')), encoding='utf-8')
    n_pins = sum(len(n['pins']) for n in data['nets'])
    print(f"{len(data['parts'])} parts, {len(data['nets'])} nets, {n_pins} pin connections, "
          f"carrier.json {len(js) / 1e6:.2f} MB -> {OUT_DIR}")


if __name__ == '__main__':
    main()
