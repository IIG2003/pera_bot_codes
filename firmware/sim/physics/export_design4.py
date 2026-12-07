#!/usr/bin/env python3
"""Design 4 "Pocket" (108 mm) for the physics simulator: the same exporter as Design 3 (export_design3.py), fed with
cad/chassis_optimized/make_option4_compact.py through a small adapter (Design 4 names its parts compact_* / *4
where Design 3 has slim_* / *3; the arm, wrist, jaws and camera head are the same parts).

  sim/physics/perabots_d4.xml, perabots_d4_flat.xml, meshes_d4/*.stl
Run:  cd cad/chassis && uv run --with manifold3d --with numpy --with matplotlib --with scipy python ../../sim/physics/export_design4.py
Firmware for it: build with -DPB_DESIGN=4 (stm32h7/app/control/robot_geometry.hpp).
"""
import sys
import types
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
for p in (str(HERE), str(ROOT / 'cad' / 'chassis_optimized'), str(ROOT / 'cad' / 'chassis')):
    if p not in sys.path:
        sys.path.insert(0, p)

import make_option4_compact as d4   # noqa: E402
import export_design3 as e           # noqa: E402

A = types.SimpleNamespace(
    # parts
    slim_wheels=d4.compact_wheels, make_slim_base=d4.make_compact_base, make_slim_deck=d4.make_compact_deck,
    make_slim_canopy=d4.make_compact_canopy, make_slim_caster=d4.make_compact_caster, slim_pedestal=d4.compact_pedestal,
    slim_pan_base=d4.compact_pan_base, slim_pan_servo=d4.compact_pan_servo, slim_top_cam_arch=d4.compact_top_cam_arch,
    slim_lift_servo=d4.compact_lift_servo, slim_line_sensor=d4.compact_line_sensor, slim_cradle=d4.compact_cradle,
    make_slim_boom=d4.make_compact_boom, make_slim_jaw=d4.make_compact_jaw, option3_electronics=d4.option4_electronics,
    bar_pos3=d4.bar_pos4,
    # numbers
    THETA3_U=d4.THETA4_U, THETA3_D=d4.THETA4_D, PIV3_X=d4.PIV4_X, PIV3_Z=d4.PIV4_Z, LINK_H3=d4.LINK_H4,
    AX3=d4.AX4, AZ3=d4.AZ4, PAN3_X=d4.PAN4_X, PAN3_Y=d4.PAN4_Y, MOTOR3_DY=d4.MOTOR4_DY, WHEEL3_Y=d4.WHEEL4_Y,
    CASTER3_X=d4.CASTER4_X, LINE3_DX=d4.LINE4_DX, TOF3=d4.TOF4,
)

if __name__ == '__main__':
    e.d3 = A
    e.NAME = 'd4'
    e.VIS = HERE / 'meshes_d4'
    e.QTR_X = 41.3 + d4.LINE4_DX
    e.THETA = d4.THETA4_U
    e.main()
