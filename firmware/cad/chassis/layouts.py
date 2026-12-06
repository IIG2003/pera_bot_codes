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
       'holder': '#1b1b1b', 'cells': '#3a66c4', 'cap': '#e0e0e0', 'led_blue': '#2f6bff', 'led_green': '#22c35a',
       'carrier_pcb': '#1d6b3a', 'copper': '#c98a3b', 'terminal': '#1f6fd1', 'jst': '#efe7d4', 'pcb_red_mod': '#a82424',
       'pcb_blue_mod': '#1f4fa8', 'elcap': '#27408b'}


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
                  [(1.27, 1.27, 8, 'x'), (1.27, 19.03, 8, 'x')])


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


# ------------------------------------------------------------------ carrier PCB (pcb/perabots-carrier, pcb/view_pcb_3d.py)
# 76 x 78 mm, 3 x 0.6 mm pressed (1.8 mm). Local frame: u along 76 mm (robot x, u = 76 is the front edge),
# v along 78 mm (robot y), z up, z = 0 at the underside of the carrier.
# TOP:    DevEBox STM32H743 on J2 / J3 (2 x 22 female), MPU-6050 on J4, sensor, motor, UI and servo connectors.
# BOTTOM: TB6612FNG (U2) and 2 x MP1584 (U3 5 V logic, U4 5 V servos) soldered upside down on short pin headers.
# On the robot the ESP32-CAM stays in the tilting camera pocket (its ribbon cable is too short to reach a board on
# the deck), so the carrier carries J5, a 4-pin JST-XH lead to it, plus the 470 uF reservoir C1 next to J5.
CARRIER_SIZE = (76.0, 78.0)
CARRIER_T = 1.8
CARRIER_HOLES = [(4.0, 4.0), (72.0, 4.0), (4.0, 74.0), (72.0, 74.0)]
CARRIER_STANDOFF = 10.0            # M3 x 10 mm hex standoffs (bottom modules hang down at most 8.1 mm)
FEMALE_H = 8.5                     # 2.54 mm female header height
STM_U = 28.0                       # STM32 centre line (u); J2 / J3 at STM_U -/+ 17.65
STM_V0 = 39.0 - 34.0               # STM32 68 mm board starts here (v)
J_U = {'J2': STM_U - 17.65, 'J3': STM_U + 17.65}
J_OUT = {'J2': -1, 'J3': 1}        # odd pins on the outer row

# DevEBox STM32H7XX-M header pin-out (pins 1..44), same as tools/circuit/index.html
J2_PINS = ['+5V', '+5V', '3V3', '3V3', 'GND', 'GND', 'PD9', 'PD8', 'PD11', 'PD10', 'PD13', 'PD12', 'PD15', 'PD14', 'PC7', 'PC6',
           'PC9', 'PC8', 'PA9', 'PA8', 'PA11', 'PA10', 'PA15', 'PA12', 'PC11', 'PC10', 'PD0', 'PC12', 'PD2', 'PD1', 'PD4', 'PD3',
           'PD6', 'PD5', 'PB3', 'PD7', 'PB5', 'PB4', 'PB7', 'PB6', 'PB9', 'PB8', 'PE1', 'PE0']
J3_PINS = ['3V3', '3V3', 'GND', 'GND', 'VDDA', 'VREF+', 'PB15', 'PB14', 'PB13', 'PB12', 'PB11', 'PB10', 'PE15', 'PE14', 'PE13',
           'PE12', 'PE11', 'PE10', 'PE9', 'PE8', 'PE7', 'PB2', 'PB1', 'PB0', 'PC5', 'PC4', 'PA7', 'PA6', 'PA5', 'PA4', 'PA3', 'PA2',
           'PA1', 'PA0', 'PC3', 'PC2', 'PC1', 'PC0', 'PC13', 'PE6', 'PE5', 'PE4', 'PE3', 'PE2']

# connector pin names, in pin order
CONN = {
    'J4': ['VCC', 'GND', 'SCL', 'SDA', 'XDA', 'XCL', 'AD0', 'INT'],
    'J5': ['5V', 'GND', 'TX', 'RX'],
    'J6': ['3V3', 'GND', 'SCL', 'SDA'] + [f'XS{k}' for k in range(1, 9)],
    'J7': ['5V', 'GND', 'IR'] + [f'D{k}' for k in range(1, 9)],
    'J8': ['M1', 'M2', 'VCC', 'GND', 'C1', 'C2'],
    'J9': ['M1', 'M2', 'VCC', 'GND', 'C1', 'C2'],
    'J10': ['VCC', 'GND', 'SCL', 'SDA'],
    'J11': ['COM', 'UP', 'DWN', 'LFT', 'RHT', 'MID', 'SET', 'RST'],
    'TB1': ['VBAT', 'GND'],
    'U2': ['VM', 'VCC', 'GND', 'AO1', 'AO2', 'BO2', 'BO1', 'GND2', 'PWMA', 'AIN2', 'AIN1', 'STBY', 'BIN1', 'BIN2', 'PWMB', 'GND3'],
    'U3': ['IN+', 'IN-', 'OUT+', 'OUT-'],
    'U4': ['IN+', 'IN-', 'OUT+', 'OUT-'],
    'C1': ['+', '-'],
    'R1': ['1', '2'],
}
TB_U, TB_V = 8.5, 10.5             # U2 TB6612FNG min corner (underside)
BUCK_AT = {'U3': (8.5, 36.0), 'U4': (8.5, 55.0)}


def carrier_pins():
    """{(ref, pin): (u, v, side)} for every pad the carrier's nets use. side: +1 top, -1 bottom."""
    P = {}
    for J, names in (('J2', J2_PINS), ('J3', J3_PINS)):
        for n in range(1, 45):
            r, odd = (n - 1) // 2, n % 2 == 1
            u = J_U[J] + (J_OUT[J] if odd else -J_OUT[J]) * PITCH / 2
            P[(J, str(n))] = (u, STM_V0 + 6.06 + PITCH / 2 + r * PITCH, 1)
    for k, n in enumerate(CONN['J4']):
        P[('J4', n)] = (53.0 + 1.6 + k * PITCH, 12.5 + PITCH / 2, 1)
    for k, n in enumerate(CONN['J5']):
        P[('J5', n)] = (58.9, 41.45 + k * 2.5, 1)
    for k, n in enumerate(CONN['J6']):
        P[('J6', n)] = (73.0, 36.0 + k * PITCH, 1)
    for k, n in enumerate(CONN['J7']):
        P[('J7', n)] = (73.0 - PITCH, 36.0 + k * PITCH, 1)
    for J, v0 in (('J8', 67.5), ('J9', 5.5)):
        for k, n in enumerate(CONN[J]):
            P[(J, n)] = (63.0, v0 + k * 1.0, 1)
    for k, n in enumerate(CONN['J10']):
        P[('J10', n)] = (3.0, 58.0 + k * PITCH, 1)
    for k, n in enumerate(CONN['J11']):
        P[('J11', n)] = (3.0, 22.0 + k * PITCH, 1)
    for r, sv in enumerate(('S1', 'S2', 'S3')):
        for k, n in enumerate(('GND', 'V+', 'SIG')):
            P[('J12', f'{sv} {n}')] = (1.6 + r * PITCH, 46.0 + k * PITCH, 1)
    P[('TB1', 'VBAT')] = (3.9, 9.0 + 2.54, 1)
    P[('TB1', 'GND')] = (3.9, 9.0 + 2.54 + 5.08, 1)
    for k, n in enumerate(CONN['U2']):
        row = k // 8
        P[('U2', n)] = (TB_U + PITCH / 2 + (k % 8) * PITCH, TB_V + (PITCH / 2 if row == 0 else 20.3 - PITCH / 2), -1)
    for U, (u0, v0) in BUCK_AT.items():
        P[(U, 'IN+')] = (u0 + 1.5, v0 + 15.5, -1)
        P[(U, 'IN-')] = (u0 + 1.5, v0 + 1.5, -1)
        P[(U, 'OUT+')] = (u0 + 20.5, v0 + 15.5, -1)
        P[(U, 'OUT-')] = (u0 + 20.5, v0 + 1.5, -1)
    P[('C1', '+')] = (54.75, 33.5, 1)
    P[('C1', '-')] = (57.25, 33.5, 1)
    P[('R1', '1')] = (TB_U + 21.6, TB_V + 18.0, -1)
    P[('R1', '2')] = (TB_U + 21.6, TB_V + 15.0, -1)
    return P


def _jp(pin):
    """J2 / J3 pad of an STM32 pin name, e.g. 'PD8' -> ('J2', '8')."""
    if pin in J2_PINS:
        return ('J2', str(J2_PINS.index(pin) + 1))
    return ('J3', str(J3_PINS.index(pin) + 1))


def carrier_nets():
    """[(net, group, [(ref, pin), ...])]: the carrier's netlist."""
    G = lambda *refs: list(refs)
    nets = [
        ('VBAT 7.4 V', 'power', G(('TB1', 'VBAT'), ('U2', 'VM'), ('U3', 'IN+'), ('U4', 'IN+'))),
        ('+5V logic', 'power', G(('U3', 'OUT+'), ('J2', '1'), ('J2', '2'), ('J5', '5V'), ('C1', '+'), ('J7', '5V'))),
        ('+5V servo', 'power', G(('U4', 'OUT+'), ('J12', 'S1 V+'), ('J12', 'S2 V+'), ('J12', 'S3 V+'))),
        ('3V3', 'power', G(('J2', '3'), ('J2', '4'), ('J3', '1'), ('J3', '2'), ('U2', 'VCC'), ('J4', 'VCC'), ('J6', '3V3'),
                           ('J8', 'VCC'), ('J9', 'VCC'), ('J10', 'VCC'))),
        ('GND', 'gnd', G(('TB1', 'GND'), ('U2', 'GND'), ('U2', 'GND2'), ('U2', 'GND3'), ('U3', 'IN-'), ('U3', 'OUT-'),
                         ('U4', 'IN-'), ('U4', 'OUT-'), ('J2', '5'), ('J2', '6'), ('J3', '3'), ('J3', '4'), ('J4', 'GND'),
                         ('J4', 'AD0'), ('J5', 'GND'), ('C1', '-'), ('J6', 'GND'), ('J7', 'GND'), ('J8', 'GND'), ('J9', 'GND'),
                         ('J10', 'GND'), ('J11', 'COM'), ('J12', 'S1 GND'), ('J12', 'S2 GND'), ('J12', 'S3 GND'), ('R1', '2'))),
    ]
    for sig, mcu in (('AIN1', 'PD8'), ('AIN2', 'PD9'), ('BIN1', 'PD10'), ('BIN2', 'PD11'), ('PWMA', 'PD14'), ('PWMB', 'PD15')):
        nets.append((f'{sig} {mcu}', 'motor', G(_jp(mcu), ('U2', sig))))
    nets.append(('STBY PD12', 'motor', G(_jp('PD12'), ('U2', 'STBY'), ('R1', '1'))))
    for o, j, p in (('AO1', 'J8', 'M1'), ('AO2', 'J8', 'M2'), ('BO1', 'J9', 'M1'), ('BO2', 'J9', 'M2')):
        nets.append((f'Motor {o}', 'motor', G(('U2', o), (j, p))))
    for name, mcu, j, p in (('Left enc C1', 'PC6', 'J8', 'C1'), ('Left enc C2', 'PC7', 'J8', 'C2'),
                            ('Right enc C1', 'PA8', 'J9', 'C1'), ('Right enc C2', 'PA9', 'J9', 'C2')):
        nets.append((f'{name} {mcu}', 'encoder', G(_jp(mcu), (j, p))))
    nets.append(('I2C4 SCL PB6', 'i2c', G(_jp('PB6'), ('J4', 'SCL'), ('J10', 'SCL'))))
    nets.append(('I2C4 SDA PB7', 'i2c', G(_jp('PB7'), ('J4', 'SDA'), ('J10', 'SDA'))))
    nets.append(('I2C1 SCL PB8', 'tof', G(_jp('PB8'), ('J6', 'SCL'))))
    nets.append(('I2C1 SDA PB9', 'tof', G(_jp('PB9'), ('J6', 'SDA'))))
    for k, mcu in enumerate(('PB2', 'PE8', 'PE10', 'PE12', 'PE14', 'PB10', 'PB12', 'PB14')):
        nets.append((f'XSHUT T{k + 1} {mcu}', 'tof', G(_jp(mcu), ('J6', f'XS{k + 1}'))))
    for k, mcu in enumerate(('PC0', 'PC2', 'PA0', 'PA2', 'PA4', 'PA6', 'PC4', 'PB0')):
        nets.append((f'QTR D{k + 1} {mcu}', 'qtr', G(_jp(mcu), ('J7', f'D{k + 1}'))))
    nets.append(('QTR IR PE6', 'qtr', G(_jp('PE6'), ('J7', 'IR'))))
    nets.append(('UART2 TX PD5', 'uart', G(_jp('PD5'), ('J5', 'TX'))))
    nets.append(('UART2 RX PD6', 'uart', G(_jp('PD6'), ('J5', 'RX'))))
    for key, mcu in (('UP', 'PB15'), ('DWN', 'PB13'), ('LFT', 'PB11'), ('RHT', 'PE15'), ('MID', 'PE13'), ('SET', 'PE11'),
                     ('RST', 'PE9')):
        nets.append((f'Joystick {key} {mcu}', 'ui', G(_jp(mcu), ('J11', key))))
    for sv, mcu, what in (('S1', 'PB4', 'lift'), ('S2', 'PB5', 'grip'), ('S3', 'PB1', 'tilt')):
        nets.append((f'Servo {what} {mcu}', 'servo', G(_jp(mcu), ('J12', f'{sv} SIG'))))
    return nets


# (ref, title, value, side, tier, info)
CARRIER_PARTS = [
    ('PCB', 'Carrier PCB', '76 x 78 mm, 3 x 0.6 mm pressed (1.8 mm)', 0, 0,
     '4 x M3 holes at 4 mm from the corners, on M3 x 10 mm standoffs on the deck.'),
    ('U1', 'DevEBox STM32H743VIT6 board', '68 x 40 mm', 1, 2, 'Plugs into J2 / J3. microSD, USB and K1 / K2 stay reachable.'),
    ('J2', '2 x 22 female header (J2)', '2.54 mm, 8.5 mm', 1, 1, 'STM32 header J2: drive train, I2C buses, UART2, servos.'),
    ('J3', '2 x 22 female header (J3)', '2.54 mm, 8.5 mm', 1, 1, 'STM32 header J3: ToF XSHUT, QTR, joystick.'),
    ('U5', 'MPU-6050 (GY-521)', '21 x 16 mm', 1, 2, 'Gyro for odometry on I2C4, address 0x68, near the axle line.'),
    ('J4', '1 x 8 female header (J4)', 'MPU-6050 socket', 1, 1, 'Holds the GY-521 flat, 10.3 mm above the carrier.'),
    ('J5', 'JST-XH 4P (J5)', 'ESP32-CAM link', 1, 1, '5 V, GND, PD5 TX -> IO14, PD6 RX <- IO13. Lead to the tilting camera.'),
    ('C1', '470 uF 16 V electrolytic (C1)', '8 x 12 mm', 1, 1, 'Reservoir for the ESP32-CAM 5 V feed (TX bursts).'),
    ('J6', '1 x 12 header (J6)', 'ToF bus', 1, 1, '3V3, GND, I2C1 PB8 / PB9, XSHUT T1..T8 to the 8 VL53L0X.'),
    ('J7', '1 x 11 header (J7)', 'QTR-8RC', 1, 1, '5 V, GND, IR PE6, D1..D8 to the line array.'),
    ('J8', 'JST-SH 6P (J8)', 'left motor', 1, 1, 'Takes the RB0267 harness as it comes: M1 M2 VCC GND C1 C2.'),
    ('J9', 'JST-SH 6P (J9)', 'right motor', 1, 1, 'Takes the RB0267 harness as it comes: M1 M2 VCC GND C1 C2.'),
    ('J10', '1 x 4 header (J10)', 'OLED', 1, 1, 'SSD1306 on I2C4 (shared with the gyro), 3V3.'),
    ('J11', '1 x 8 header (J11)', 'joystick', 1, 1, 'MD1073 5-way joystick, COM to GND, internal pull-ups.'),
    ('J12', '3 x 3 header (J12)', 'servos', 1, 1, 'S1 lift PB4, S2 grip PB5, S3 camera tilt PB1. Power from U4.'),
    ('TB1', '2P screw terminal 5.08 mm (TB1)', 'battery in', 1, 1, 'From the BMS and power switch in the base.'),
    ('U2', 'TB6612FNG module', '20.3 x 20.3 mm', -1, 1, 'Dual H-bridge, VM from VBAT, logic 3V3, 20 kHz PWM.'),
    ('U3', 'MP1584 buck (5 V logic)', '22 x 17 mm', -1, 1, 'Feeds the STM32 5 V pin, QTR and the ESP32-CAM (J5).'),
    ('U4', 'MP1584 buck (5 V servos)', '22 x 17 mm', -1, 1, 'Feeds J12 only, so servo stalls cannot brown out the logic.'),
    ('R1', '10 k pull-down (R1)', '0805', -1, 1, 'Holds STBY low while the STM32 resets or is flashed.'),
]

CARRIER_CONTENTS = ['carrier PCB 76 x 78 mm (3 x 0.6 mm pressed)', 'DevEBox STM32H743 board (on J2 / J3)',
                    'MPU-6050 IMU (on J4)', 'TB6612FNG motor driver (U2, underside)', 'buck 5 V logic (MP1584, U3, underside)',
                    'buck 5 V servos (MP1584, U4, underside)', '2x22 female header x 2', 'JST-SH 6P socket x 2 (motors)',
                    'JST-XH 4P (ESP32-CAM link)', '470 uF 16 V capacitor', '10 k resistor (STBY pull-down)',
                    '2P 5.08 mm screw terminal (battery)', 'headers: 1x12 ToF, 1x11 QTR, 1x8 joystick, 1x4 OLED, 3x3 servos']


def _flip(m, u0, v0):
    """A module upside down under the carrier on 2.5 mm pin headers: component side faces down."""
    return m.mirror([0, 0, 1]).translate([u0, v0, -2.5])


def carrier_components():
    """[(ref, colour key, solid)] in the carrier frame. Several entries can share a ref (one per colour)."""
    t = CARRIER_T
    P = carrier_pins()
    out = []
    add = lambda ref, key, m: out.append((ref, key, m))
    holes = union([cyl(x, y, -1, t + 1, 1.7) for x, y in CARRIER_HOLES])
    add('PCB', 'carrier_pcb', box(0, 76, 0, 78, 0, t) - holes)
    pads = [cyl(x, y, t, t + 0.05, 3.0) - cyl(x, y, t - 1, t + 1, 1.7) for x, y in CARRIER_HOLES]
    pads += [cyl(x, y, -0.05, 0, 3.0) - cyl(x, y, -1, 1, 1.7) for x, y in CARRIER_HOLES]
    for (ref, pin), (u, v, side) in P.items():
        if ref in ('J8', 'J9'):
            continue                                                   # SMD socket: no through pads
        z0 = t if side > 0 else -0.05
        pads.append(cyl(u, v, z0, z0 + 0.05, 0.85, 12))
    add('PCB', 'copper', union(pads))
    # J2 / J3 and the STM32 on top
    for J in ('J2', 'J3'):
        ju, y0 = J_U[J], STM_V0 + 6.06
        add(J, 'headers', box(ju - PITCH, ju + PITCH, y0, y0 + 22 * PITCH, t + 0.05, t + FEMALE_H))
    st = stm32_model()
    z_st = t + FEMALE_H + 2.5
    rot = lambda m: m.rotate([0, 0, 90]).translate([STM_U + 20.0, STM_V0, z_st])
    male = [box(J_U[J] - PITCH, J_U[J] + PITCH, STM_V0 + 6.06, STM_V0 + 6.06 + 22 * PITCH, t + FEMALE_H, z_st) for J in J_U]
    add('U1', 'headers', union(male))
    for k in ('pcb_black', 'chips', 'metal'):
        add('U1', k, rot(st[k]))
    # MPU-6050 on J4
    mpu, _ = mpu_model()
    add('J4', 'headers', box(53.0 + 1.6 - PITCH / 2, 53.0 + 1.6 + 7.5 * PITCH, 12.5, 12.5 + PITCH, t + 0.05, t + FEMALE_H))
    add('U5', 'pcb_blue_mod', mpu['pcb_blue'].translate([53.0, 12.5, t + FEMALE_H]))
    add('U5', 'chips', mpu['chips'].translate([53.0, 12.5, t + FEMALE_H]))
    # J5 JST-XH 4P (opening to the front) + C1
    add('J5', 'jst', box(56.0, 61.75, 40.0, 52.4, t + 0.05, t + 7.0) - box(57.0, 62.5, 41.0, 51.4, t + 1.0, t + 6.0))
    add('J5', 'pins', union([box(58.6, 59.2, P[('J5', n)][1] - 0.3, P[('J5', n)][1] + 0.3, t + 1.05, t + 5.5)
                              for n in CONN['J5']]))
    add('C1', 'elcap', cyl(56.0, 33.5, t + 0.05, t + 12.0, 4.0, 32))
    add('C1', 'metal', cyl(56.0, 33.5, t + 12.0, t + 12.3, 3.4, 32))
    # pin header rows: J6, J7, J10, J11 (vertical), J12 (3 x 3)
    for J, along in (('J6', 'y'), ('J7', 'y'), ('J10', 'y'), ('J11', 'y')):
        u, v, _ = P[(J, CONN[J][0])]
        b, p = header_pins(u, v, len(CONN[J]), along, z=t + 0.05)
        add(J, 'headers', b); add(J, 'pins', p)
    bs, ps = [], []
    for r in range(3):
        b, p = header_pins(1.6 + r * PITCH, 46.0, 3, 'y', z=t + 0.05)
        bs.append(b); ps.append(p)
    add('J12', 'headers', union(bs)); add('J12', 'pins', union(ps))
    # J8 / J9 JST-SH 6P side-entry sockets (8.0 x 4.25 x 2.9 mm), openings face the front edge
    for J, v0 in (('J8', 66.0), ('J9', 4.0)):
        add(J, 'jst', box(62.0, 66.25, v0, v0 + 8.0, t + 0.05, t + 2.95) - box(63.0, 66.6, v0 + 0.6, v0 + 7.4, t + 0.5, t + 2.5))
        add(J, 'pins', union([box(61.2, 61.95, v0 + 1.25 + k - 0.15, v0 + 1.25 + k + 0.15, t + 0.06, t + 0.3) for k in range(6)]))
    # TB1 screw terminal
    v0 = 9.0
    term = box(0.3, 7.5, v0, v0 + 10.16, t + 0.05, t + 10.0) - union([cyl(3.9, v0 + 2.54 + k * 5.08, t + 7.5, t + 11, 1.4, 16)
                                                                       for k in range(2)])
    add('TB1', 'terminal', term)
    add('TB1', 'metal', union([cyl(3.9, v0 + 2.54 + k * 5.08, t + 8.6, t + 9.6, 1.1, 16) for k in range(2)]))
    # underside: U2, U3, U4 upside down on pins, R1
    tb, tbs = tb6612_model()
    add('U2', 'pcb_red_mod', _flip(tb['pcb_red'], TB_U, TB_V))
    add('U2', 'chips', _flip(tb['chips'], TB_U, TB_V))
    add('U2', 'headers', union([box(TB_U + 0.2, TB_U + tbs[0] - 0.2, TB_V + y - 1.27, TB_V + y + 1.27, -2.5, -0.06)
                                for y in (PITCH / 2, 20.3 - PITCH / 2)]))
    bk, bks = buck_model()
    for U, (u0, v0) in BUCK_AT.items():
        add(U, 'pcb_blue_mod', _flip(bk['pcb_blue'], u0, v0))
        add(U, 'chips', _flip(bk['chips'], u0, v0))
        add(U, 'metal', _flip(bk['metal'], u0, v0))
        add(U, 'pins', union([cyl(u0 + x, v0 + y, -2.49, -0.06, 0.5, 10) for x in (1.5, 20.5) for y in (1.5, 15.5)]))
    add('R1', 'chips', box(TB_U + 20.9, TB_U + 22.3, TB_V + 14.6, TB_V + 18.4, -0.5, -0.06))
    return out


def carrier_model():
    """Carrier assembly grouped by colour (robot viewer, fit checks), z = 0 at the carrier underside."""
    by = {}
    for ref, key, m in carrier_components():
        by.setdefault(key, []).append(m)
    return {k: union(v) for k, v in by.items()}


# ------------------------------------------------------------------ layouts
LAYOUTS = {
    'C': dict(label='C: carrier PCB (recommended)',
              note='One 76 x 78 mm carrier PCB on the deck: STM32H743 + MPU-6050 on top, TB6612FNG and both MP1584 bucks '
                   'underneath. Battery and BMS stay low in the base. The ESP32-CAM stays in the tilting pocket and '
                   'plugs into the carrier with one JST-XH lead.'),
    'A': dict(label='A: low centre of gravity',
              note='Battery, BMS, buck converters and motor driver inside the base. STM32H743 and IMU on the deck (no PCF8574 needed).'),
    'B': dict(label='B: everything on the deck',
              note='All electronics on the deck: easy to reach and rewire. The base holds only the motors and wiring.'),
}

CARRIER_X0, CARRIER_Y0 = -64.0, -39.0     # carrier min corner on the deck (front edge at x = 12)

# (name, model, x0, y0, z0 or level, rotation deg): x0, y0 = PCB min corner after rotating
COMMON = [
    ('start button', button_model, 30.5, 54.3, 'deck', 0),
    ('calibrate button', button_model, 17.5, 54.3, 'deck', 0),
    ('blue LED', lambda: led_model('led_blue'), 20.0, 66.5, 'deck', 0),
    ('green LED', lambda: led_model('led_green'), 28.0, 66.5, 'deck', 0),
]
ITEMS = {
    'C': [
        ('2x18650 battery holder', battery_model, -50, -20.5, 'floor', 0),
        ('2S BMS', bms_model, -46, 30, 'floor', 0),
        ('carrier PCB', carrier_model, CARRIER_X0, CARRIER_Y0, 'carrier', 0),
    ] + COMMON,
    'A': [
        ('2x18650 battery holder', battery_model, -50, -20.5, 'floor', 0),
        ('2S BMS', bms_model, -46, 30, 'floor', 0),
        ('TB6612FNG motor driver', tb6612_model, 4, 30, 'floor', 0),
        ('buck 5 V logic (MP1584)', buck_model, -46, -47, 'floor', 0),
        ('buck 5 V servos (MP1584)', buck_model, -18, -47, 'floor', 0),
        ('STM32H743 board', stm32_model, -58, -34, 'stm32', 90),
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
    ] + COMMON,
}


def _level(z):
    return {'deck': DECK, 'floor': FLOOR, 'stm32': DECK + STM32_STANDOFF, 'carrier': DECK + CARRIER_STANDOFF}.get(z, z)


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
        parts, size = (res, BOARD_SIZE[maker]) if maker in BOARD_SIZE else res
        pt, man = _transform(rot, size, x0, y0, _level(z))
        yield name, parts, pt, man


def layout_parts(L):
    """[(name, solid, colour)] of every module in layout L, robot coordinates."""
    out = []
    for name, parts, pt, man in _placed(L):
        for k, m in parts.items():
            out.append((f'{name} ({k})', man(m), COL[k]))
    return out


BOARD_SIZE = {stm32_model: STM32_SIZE, carrier_model: CARRIER_SIZE}
BOARD_HOLES = {stm32_model: STM32_HOLES, carrier_model: CARRIER_HOLES}


def board_mount(L):
    """(holes in robot xy, standoff length, board thickness) of the standoff-mounted board in layout L."""
    for name, maker, x0, y0, z, rot in ITEMS[L]:
        if maker in BOARD_HOLES:
            pt, _ = _transform(rot, BOARD_SIZE[maker], x0, y0, _level(z))
            st = CARRIER_STANDOFF if maker is carrier_model else STM32_STANDOFF
            t = CARRIER_T if maker is carrier_model else 1.6
            return [pt(x, y)[:2] for x, y in BOARD_HOLES[maker]], st, t
    return [], 0.0, 0.0


def stm32_holes(L):
    return board_mount(L)[0]


def deck_cuts(L):
    z0, z1 = WALL_TOP - 1, DECK + 1
    cuts = [cyl(x, y, z0, z1, M3 / 2) for x, y in stm32_holes(L)]
    cuts += [cyl(23.5, 60.3, z0, z1, 2.0), cyl(36.5, 60.3, z0, z1, 2.0)]      # button wires
    cuts += [cyl(22.5, 69.0, z0, z1, 1.2), cyl(30.5, 69.0, z0, z1, 1.2)]      # LED legs
    if L in ('A', 'C'):
        cuts.append(slot(-18, 0, 0, 0, z0, z1, 7))                       # wires up from the base
    if L == 'B':
        for x in (-54, -2):                                              # battery cable ties
            for s in (1, -1):
                cuts.append(box(x - 2, x + 2, s * 23 - 1.5, s * 23 + 1.5, z0, z1))
    return cuts


def base_cuts(L):
    cuts = []
    if L in ('A', 'C'):
        for x in (-35, 12):                                              # battery cable ties
            for s in (1, -1):
                cuts.append(box(x - 2, x + 2, s * 23 - 1.5, s * 23 + 1.5, FLOOR - 4, FLOOR + 1))
    return cuts


def layout_fasteners(L, kit):
    """Add layout L's screws, standoffs and cable ties to a fasteners.Kit."""
    holes, st, t = board_mount(L)
    zs = DECK + st
    g = 'carrier mounting' if L == 'C' else 'STM32 mounting'
    for x, y in holes:
        kit.add(g, f'M3 x {st:.0f} mm standoff (female-female)', standoff(x, y, DECK, zs))
        kit.add(g, 'M3 x 6 mm screw', screw((x, y, zs + t), (0, 0, -1), 'M3', 6))
        kit.add(g, 'M3 x 6 mm screw', screw((x, y, WALL_TOP), (0, 0, 1), 'M3', 6))
    if L in ('A', 'C'):
        for x in (-35, 12):
            kit.add('battery ties', 'cable tie 3.6 mm', zip_tie(x, -21.8, 21.8, FLOOR - 3, FLOOR + 20))
    else:
        for x in (-54, -2):
            kit.add('battery ties', 'cable tie 3.6 mm', zip_tie(x, -21.8, 21.8, WALL_TOP, DECK + 20))
