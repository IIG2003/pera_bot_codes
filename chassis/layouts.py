"""Electronics layouts: where each bought module sits, and the holes it needs.

Two layouts to choose from (the 3D viewer switches between them):
  A  low centre of gravity: battery, BMS, buck converters and motor driver
     inside the base; STM32, I/O expander and IMU on the deck.
  B  everything on the deck: easy to reach and rewire, base holds only the
     motors and wiring. Centre of gravity about 25 mm higher.

Module sizes are the usual ones for the parts in docs/BILL_OF_MATERIALS.md
(low-cost version). The STM32H743 board is the DevEBox STM32H7XX-M:
stm32-base.org gives its outline (68 x 40 mm), 4 x M3 holes and header types;
the hole and part positions here are scaled from its photo (+-1 mm), so measure
your board and correct STM32_HOLES if they differ.

Modules without mounting holes (buck, motor driver, BMS, IMU, expander) are
held with double-sided foam tape. The battery holder uses 2 cable ties.
Robot frame as in make_chassis.py: x forward, y left, z up, mm.
"""
import math

import numpy as np

from make_chassis import M, box, cyl, union, slot, WALL_TOP, TOP_T, DECK_Z1, M3
from fasteners import screw, standoff, zip_tie

DECK = WALL_TOP + TOP_T            # top of the electronics deck
FLOOR = DECK_Z1                    # top of the base floor plate
PIN, PITCH = 0.64, 2.54
STM32_STANDOFF = 10.0              # exact tronic.lk M3 hex standoff (gives clean thread room for both M3x6 screws)

COL = {'pcb_black': '#151515', 'pcb_blue': '#1f4fa8', 'pcb_red': '#a82424', 'pcb_green': '#1f7a3a',
       'headers': '#2b2b2b', 'pins': '#d9b44a', 'metal': '#c8ccd2', 'chips': '#333333',
       'holder': '#1b1b1b', 'cells': '#3a66c4', 'cap': '#e0e0e0', 'led_blue': '#2f6bff', 'led_green': '#22c35a'}


# ------------------------------------------------------------------ module models (local frame, min corner at 0)
def header_pins(x0, y0, n, along='x', up=8.5, tail=0.0, z=0.0):
    """One straight male header row standing on z: plastic + pins."""
    pts = [(x0 + k * PITCH, y0) if along == 'x' else (x0, y0 + k * PITCH) for k in range(n)]
    pins = [box(x - PIN / 2, x + PIN / 2, y - PIN / 2, y + PIN / 2, z - tail, z + up) for x, y in pts]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    body = box(min(xs) - PITCH / 2, max(xs) + PITCH / 2, min(ys) - PITCH / 2, max(ys) + PITCH / 2, z, z + 2.5)
    return body, union(pins)


def stm32_model():
    L, W, t = 68.0, 40.0, 1.6
    pcb = box(0, L, 0, W, 0, t) - union([cyl(x, y, -1, t + 1, 1.6) for x, y in STM32_HOLES])
    black, gold = [], []
    for y0 in (1.4, W - 1.4 - PITCH):                                  # 2 x 22 headers on the long edges
        for r in range(2):
            b, p = header_pins(6.06 + PITCH / 2, y0 + r * PITCH, 22, z=t, tail=3.0)
            black.append(b); gold.append(p)
    black.append(box(62.0, 64.54, 9.0, 29.3, t, t + 8.5))              # LCD / OLED 8-pin female header
    black.append(box(65.8, 68.3, 7.6, 20.3, t, t + 2.5))               # SWD 5-pin right-angle header ...
    gold += [box(66.5, 75.3, y - PIN / 2, y + PIN / 2, t + 0.95, t + 1.6) for y in (8.9 + k * PITCH for k in range(5))]
    metal = [box(-0.5, 14.8, 19.1, 33.9, t, t + 1.9),                  # microSD
             box(65.7, 70.5, 25.5, 33.3, t, t + 2.8),                  # micro-USB
             box(18.2, 24.8, 10.2, 13.6, t, t + 1.5)]                  # 25 MHz crystal
    chips = [box(29.7, 43.7, 13.8, 27.8, t, t + 1.4), box(28.7, 44.7, 12.8, 28.8, t, t + 0.5),   # LQFP100
             box(19.5, 24.5, 27.2, 33.2, t, t + 1.75), box(51.0, 57.5, 14.9, 21.9, t, t + 1.8)]  # flash, LDO
    chips += [box(0.6, 6.6, yc - 1.75, yc + 1.75, t, t + 2.5) for yc in (8.6, 12.5, 16.6)]     # RST, K1, K2
    return {'pcb_black': pcb, 'headers': union(black), 'pins': union(gold), 'metal': union(metal), 'chips': union(chips)}


STM32_HOLES = [(3.3, 3.2), (64.7, 3.2), (3.3, 36.8), (64.7, 36.8)]
STM32_SIZE = (68.0, 40.0)


def battery_model():
    L, W, H = 77.0, 41.0, 20.0
    shell = box(0, L, 0, W, 0, H) - box(1.5, L - 1.5, 1.5, W - 1.5, 1.5, H + 1)
    cells = union([M.cylinder(65, 9.1, 9.1, 32).rotate([0, 90, 0]).translate([6, y, 10.6]) for y in (10.4, 30.6)])
    return {'holder': shell, 'cells': cells}, (L, W)


def module(L, W, pcb_col, parts=(), headers=()):
    """Generic module: PCB plus component boxes and header rows (pins up)."""
    t = 1.6
    out = {pcb_col: box(0, L, 0, W, 0, t), 'chips': [], 'metal': [], 'headers': [], 'pins': []}
    for kind, (x0, x1, y0, y1, h) in parts:
        out[kind].append(box(x0, x1, y0, y1, t, t + h))
    for x0, y0, n, along in headers:
        b, p = header_pins(x0, y0, n, along, z=t)
        out['headers'].append(b); out['pins'].append(p)
    return {k: union(v) if isinstance(v, list) else v for k, v in out.items() if not (isinstance(v, list) and not v)}, (L, W)


def buck_model():          # MP1584EN, 22 x 17 mm
    return module(22, 17, 'pcb_blue', [('chips', (8, 13, 6, 11, 4.0)), ('metal', (15, 21, 2, 6, 2.5)), ('chips', (2, 6, 6, 10, 1.2))])


def tb6612_model():        # TB6612FNG breakout, 20.3 x 20.3 mm, pins up
    return module(20.3, 20.3, 'pcb_red', [('chips', (7.2, 13.2, 7, 13.4, 1.2))],
                  [(1.27 + 1.9, 1.27, 7, 'x'), (1.27 + 1.9, 19.03, 7, 'x')])


def pcf_model():           # PCF8574 I/O expander, 41 x 20 mm
    return module(41, 20, 'pcb_blue', [('chips', (11, 31, 6.7, 13.3, 4.5))],
                  [(1.27, 3.8, 5, 'y'), (39.7, 3.8, 5, 'y')])


def mpu_model():           # MPU-6050 GY-521, 21 x 16 mm
    return module(21, 16, 'pcb_blue', [('chips', (8.5, 12.5, 7, 11, 1.0))], [(1.6, 1.27, 8, 'x')])


def bms_model():           # 2S BMS
    return module(40, 16, 'pcb_green', [('chips', (5, 11, 5, 11, 1.2)), ('chips', (16, 34, 4, 12, 1.0))])


def button_model():
    return {'chips': box(0, 12, 0, 12, 0, 3.5), 'cap': cyl(6, 6, 3.5, 7.5, 3.5, 24)}, (12, 12)


def led_model(col):
    return {col: cyl(2.5, 2.5, 0, 8.6, 2.5, 24)}, (5, 5)


# ------------------------------------------------------------------ layouts
LAYOUTS = {
    'A': dict(label='A: low centre of gravity',
              note='Battery, BMS, buck converters and motor driver inside the base. STM32, I/O expander and IMU on the deck.'),
    'B': dict(label='B: everything on the deck',
              note='All electronics on the deck: easy to reach and rewire. The base holds only the motors and wiring.'),
}

# (name, model, x0, y0, z0 or level, rotation deg): x0, y0 = PCB min corner after rotating
COMMON = [
    ('start button', button_model, 30.5, 54.3, 'deck', 0),
    ('calibrate button', button_model, 17.5, 54.3, 'deck', 0),
    ('blue LED', lambda: led_model('led_blue'), 20.0, 66.5, 'deck', 0),
    ('green LED', lambda: led_model('led_green'), 28.0, 66.5, 'deck', 0),
]
ITEMS = {
    'A': [
        ('2x18650 battery holder', battery_model, -50, -20.5, 'floor', 0),
        ('2S BMS', bms_model, -46, 30, 'floor', 0),
        ('TB6612FNG motor driver', tb6612_model, 4, 30, 'floor', 0),
        ('buck 5 V logic (MP1584)', buck_model, -46, -47, 'floor', 0),
        ('buck 5 V servos (MP1584)', buck_model, -18, -47, 'floor', 0),
        ('STM32H743 board', stm32_model, -58, -34, 'stm32', 90),
        ('PCF8574 I/O expander', pcf_model, -16, 22, 'deck', 90),
        ('MPU-6050 IMU', mpu_model, -16, -40, 'deck', 0),
    ] + COMMON,
    'B': [
        ('2x18650 battery holder', battery_model, -65, -20.5, 'deck', 0),
        ('2S BMS', bms_model, -48, -8, DECK + 20, 0),
        ('STM32H743 board', stm32_model, -55, 28, 'stm32', 180),
        ('buck 5 V logic (MP1584)', buck_model, -60, -43, 'deck', 0),
        ('buck 5 V servos (MP1584)', buck_model, -44, -69, 'deck', 0),
        ('TB6612FNG motor driver', tb6612_model, -35, -45.5, 'deck', 0),
        ('MPU-6050 IMU', mpu_model, 18, -71, 'deck', 0),
        ('PCF8574 I/O expander', pcf_model, -12, -66, 'deck', 90),
    ] + COMMON,
}


def _level(z):
    return {'deck': DECK, 'floor': FLOOR, 'stm32': DECK + STM32_STANDOFF}.get(z, z)


def _transform(rot, size, x0, y0, z0):
    """Function mapping local (x, y, z) to robot coordinates, and the Manifold version."""
    L, W = size
    a = math.radians(rot)
    c, s = round(math.cos(a)), round(math.sin(a))
    corners = [(c * x - s * y, s * x + c * y) for x in (0, L) for y in (0, W)]
    mx, my = min(p[0] for p in corners), min(p[1] for p in corners)

    def pt(x, y, z=0.0):
        return (c * x - s * y - mx + x0, s * x + c * y - my + y0, z + z0)

    def man(m):
        return m.rotate([0, 0, rot]).translate([x0 - mx, y0 - my, z0])
    return pt, man


def _placed(L):
    for name, maker, x0, y0, z, rot in ITEMS[L]:
        res = maker()
        parts, size = (res, STM32_SIZE) if maker is stm32_model else res
        pt, man = _transform(rot, size, x0, y0, _level(z))
        yield name, parts, pt, man


def layout_parts(L):
    """[(name, solid, colour)] of every module in layout L, robot coordinates."""
    out = []
    for name, parts, pt, man in _placed(L):
        for k, m in parts.items():
            out.append((f'{name} ({k})', man(m), COL[k]))
    return out


def stm32_holes(L):
    for name, parts, pt, man in _placed(L):
        if name.startswith('STM32'):
            return [pt(x, y)[:2] for x, y in STM32_HOLES]
    return []


def deck_cuts(L):
    z0, z1 = WALL_TOP - 1, DECK + 1
    cuts = [cyl(x, y, z0, z1, M3 / 2) for x, y in stm32_holes(L)]
    cuts += [cyl(23.5, 60.3, z0, z1, 2.0), cyl(36.5, 60.3, z0, z1, 2.0)]      # button wires
    cuts += [cyl(22.5, 69.0, z0, z1, 1.2), cyl(30.5, 69.0, z0, z1, 1.2)]      # LED legs
    if L == 'A':
        cuts.append(slot(-18, 0, 0, 0, z0, z1, 7))                       # wires up from the base
    if L == 'B':
        for x in (-54, -2):                                              # battery cable ties
            for s in (1, -1):
                cuts.append(box(x - 2, x + 2, s * 23 - 1.5, s * 23 + 1.5, z0, z1))
    return cuts


def base_cuts(L):
    cuts = []
    if L == 'A':
        for x in (-35, 12):                                              # battery cable ties
            for s in (1, -1):
                cuts.append(box(x - 2, x + 2, s * 23 - 1.5, s * 23 + 1.5, FLOOR - 4, FLOOR + 1))
    return cuts


def layout_fasteners(L, kit):
    """Add layout L's screws, standoffs and cable ties to a fasteners.Kit."""
    zs = DECK + STM32_STANDOFF
    for x, y in stm32_holes(L):
        kit.add('STM32 mounting', 'M3 x 10 mm standoff (female-female)', standoff(x, y, DECK, zs))
        kit.add('STM32 mounting', 'M3 x 6 mm screw', screw((x, y, zs + 1.6), (0, 0, -1), 'M3', 6))
        kit.add('STM32 mounting', 'M3 x 6 mm screw', screw((x, y, WALL_TOP), (0, 0, 1), 'M3', 6))
    if L == 'A':
        for x in (-35, 12):
            kit.add('battery ties', 'cable tie 3.6 mm', zip_tie(x, -21.8, 21.8, FLOOR - 3, FLOOR + 20))
    else:
        for x in (-54, -2):
            kit.add('battery ties', 'cable tie 3.6 mm', zip_tie(x, -21.8, 21.8, WALL_TOP, DECK + 20))
