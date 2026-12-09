#!/usr/bin/env python3
"""Checks the KATI dot board (board_dot.json) against the firmware, the real DevEBox and the 3D labels.

  python3 tools/circuit/check_board.py          # exit 0 = all pass, 1 = something is wrong (each failure is listed)

1. connectivity: no hole on two nets (short), every net in one piece (open); the DevEBox joins its own same-name
   power pins internally (its 5V / GND / 3V3 pins are one copper net on the module)
2. firmware: every STM32 pin the drivers use is wired to the signal the driver expects
3. DevEBox pin names: the board's pin table == the manufacturer's silkscreen (photo of our board, 9 Dec 2026)
4. physical fit (hole names as printed on our board: rows count from the bottom, 30 at the top): OUR DevEBox has its male pins soldered on the CHIP side, so it plugs in chip side DOWN with the
   USB / pin-1 end at row 1. From the photos: J2 (the 5V header) has its odd pins on the outer (edge) row - the
   PA9(TX1) / PA11 leader lines go to the edge row; J3 has pin 1 (square pad) on the inner row. Seen from above the
   dot board (= the DevEBox's back, as in the back photo turned so pin 1 is at the top) J2 is on the right. Every
   DevEBox pin must then land in the socket hole the board wires for it.
5. 3D labels: the pin names drawn on the 3D DevEBox (cad/chassis_optimized/make_viewer_tabs.py devebox_silk) are
   the board's pin names, one per socket hole (needs manifold3d / numpy: skipped if those are not installed)
"""
import collections
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
COLS = 'ABCDEFGHIJKLMNOPQRSTUVWX'
fails = []


def check(ok, what):
    print(('  ok    ' if ok else '  FAIL  ') + what)
    if not ok:
        fails.append(what)


d = json.loads((HERE / 'board_dot.json').read_text())
sock = {(s['ref'], s['pin']): s for s in d['sockets']}

# ---------------------------------------------------------------- 1. connectivity
print('1. connectivity')
par = {}


def find(x):
    par.setdefault(x, x)
    while par[x] != x:
        par[x] = par[par[x]]
        x = par[x]
    return x


def span(a, b):
    ca, ra, cb, rb = a[0], int(a[1:]), b[0], int(b[1:])
    if ca == cb:
        return [f'{ca}{r}' for r in range(min(ra, rb), max(ra, rb) + 1)]
    i, j = sorted((COLS.index(ca), COLS.index(cb)))
    return [f'{COLS[k]}{ra}' for k in range(i, j + 1)]


hole_nets, pins = collections.defaultdict(set), collections.defaultdict(list)
for s in d['sockets']:
    if s['net']:
        hole_nets[s['hole']].add(s['net']); pins[s['net']].append(('DevEBox', s['hole']))
for h in d['headers']:
    for p in h['pins']:
        if p['net']:
            hole_nets[p['hole']].add(p['net']); pins[p['net']].append((h['ref'], p['hole']))
for link in d['links']:
    pts = span(*link['holes']) if link['kind'] == 'bus' else link['holes']
    if link['kind'] == 'bus':                       # a bare wire touches every hole along it
        for x in pts:
            hole_nets[x].add(link['net'])
    for x in pts[1:]:
        par[find(x)] = find(pts[0])
for net, lst in pins.items():                       # inside the DevEBox
    dv = [h for r, h in lst if r == 'DevEBox']
    for x in dv[1:]:
        par[find(x)] = find(dv[0])
shorts = {h: sorted(n) for h, n in hole_nets.items() if len(n) > 1}
opens = [n for n, lst in pins.items() if len({find(h) for _, h in lst}) > 1]
check(not shorts, f'no shorts {shorts or ""}')
check(not opens, f'no opens {opens or ""}')
check(len(pins) == d['check']['nets'], f'{len(pins)} nets (the page counted {d["check"]["nets"]})')

# ---------------------------------------------------------------- 2. firmware
print('2. firmware pins -> board nets')
FW = {   # STM32 pin: net, from the drivers in stm32h7/app/drivers (motor, servo, qtr8rc, joystick, rgb_led, i2c4_bus,
         # vl53l0x, vision_uart)
    'PD8': 'MOT_AIN1', 'PD9': 'MOT_AIN2', 'PD10': 'MOT_BIN1', 'PD11': 'MOT_BIN2', 'PD12': 'MOT_STBY', 'PD14': 'MOT_PWMA',
    'PD15': 'MOT_PWMB', 'PC6': 'ENC_L_A', 'PC7': 'ENC_L_B', 'PA8': 'ENC_R_A', 'PA9': 'ENC_R_B',
    'PB4': 'SERVO1', 'PB5': 'SERVO2', 'PB3': 'SERVO3', 'PA15': 'SERVO4',
    'PC0': 'QTR_D1', 'PC2': 'QTR_D2', 'PA0': 'QTR_D3', 'PA2': 'QTR_D4', 'PA4': 'QTR_D5', 'PA6': 'QTR_D6', 'PC4': 'QTR_D7',
    'PB0': 'QTR_D8', 'PE6': 'QTR_IR',
    'PB15': 'JOY_UP', 'PB13': 'JOY_DWN', 'PB11': 'JOY_LFT', 'PE15': 'JOY_RHT', 'PE13': 'JOY_MID', 'PE11': 'JOY_SET',
    'PE9': 'JOY_RST', 'PE7': 'LED_R', 'PB1': 'LED_G', 'PA7': 'LED_B',
    'PB6': 'I2C4_SCL', 'PB7': 'I2C4_SDA', 'PB8': 'I2C1_SCL', 'PB9': 'I2C1_SDA',
    'PB2': 'XSHUT1', 'PE8': 'XSHUT2', 'PE10': 'XSHUT3', 'PE12': 'XSHUT4', 'PE14': 'XSHUT5', 'PB10': 'XSHUT6',
    'PB12': 'XSHUT7', 'PB14': 'XSHUT8', 'PD5': 'UART2_TX', 'PD6': 'UART2_RX'}
by_mcu = {s['mcu']: s['net'] for s in d['sockets']}
bad = {p: (want, by_mcu.get(p)) for p, want in FW.items() if by_mcu.get(p) != want}
check(not bad, f'{len(FW) - len(bad)} / {len(FW)} firmware pins on their signal {bad or ""}')

# ---------------------------------------------------------------- 3. DevEBox pin names = the silkscreen
print('3. DevEBox pin names vs the manufacturer silkscreen')
SILK = {   # odd pins, even pins - the two printed lines along each header (back of our board)
    'J2': ('5V 3V3 GND PD9 PD11 PD13 PD15 PC7 PC9 PA9 PA11 PA15 PC11 PD0 PD2 PD4 PD6 PB3 PB5 PB7 PB9 PE1',
           '5V 3V3 GND PD8 PD10 PD12 PD14 PC6 PC8 PA8 PA10 PA12 PC10 PC12 PD1 PD3 PD5 PD7 PB4 PB6 PB8 PE0'),
    'J3': ('3V3 GND VDDA PB15 PB13 PB11 PE15 PE13 PE11 PE9 PE7 PB1 PC5 PA7 PA5 PA3 PA1 PC3 PC1 PC13 PE5 PE3',
           '3V3 GND VREF+ PB14 PB12 PB10 PE14 PE12 PE10 PE8 PB2 PB0 PC4 PA6 PA4 PA2 PA0 PC2 PC0 PE6 PE4 PE2')}
for j, (odd, even) in SILK.items():
    want = {}
    for k, name in enumerate(odd.split()): want[2 * k + 1] = name
    for k, name in enumerate(even.split()): want[2 * k + 2] = name
    got = {n: sock[(j, n)]['mcu'].replace('+5V', '5V') for n in range(1, 45)}
    diff = {n: (want[n], got[n]) for n in want if want[n] != got[n]}
    check(not diff, f'{j}: all 44 pin names match the silkscreen {diff or ""}')

# ---------------------------------------------------------------- 4. physical fit of OUR DevEBox
print('4. our DevEBox (pins on the chip side) plugged in chip side DOWN, USB / pin-1 end at the top (row 30 as printed)')
# columns seen from above: J3 on the left (outer E, inner F), J2 on the right (inner S, outer T)
OUTER = {'J2': 'odd', 'J3': 'even'}                 # from the photos (leader lines / square pin-1 pad)
COL = {('J2', 'outer'): 'T', ('J2', 'inner'): 'S', ('J3', 'outer'): 'E', ('J3', 'inner'): 'F'}
wrong = []
for (j, n), s in sock.items():
    row_kind = 'outer' if (n % 2 == 1) == (OUTER[j] == 'odd') else 'inner'
    top_row = (n - 1) // 2 + 1                         # pin pairs counted from the USB / pin-1 end = the top
    expect = f'{COL[(j, row_kind)]}{d["board"]["rows"] + 1 - top_row if d["board"].get("rows_from_bottom") else top_row}'
    if s['hole'] != expect:
        wrong.append(f'{j} pin {n} ({s["mcu"]}) is in {s["hole"]}, our board puts it in {expect}')
check(not wrong, f'all 88 DevEBox pins land in the socket wired for them {wrong[:4] or ""}')
top_name = str(d['board']['rows']) if d['board'].get('rows_from_bottom') else '1'
check(sock[('J2', 1)]['net'] == '+5V' and sock[('J2', 1)]['hole'][1:] == top_name,
      f'J2 pin 1 (5V) is in the top row (row {top_name} as printed; USB end at the top)')

# ---------------------------------------------------------------- 5. 3D labels
print('5. 3D pin labels on the DevEBox')
try:
    sys.path.insert(0, str(ROOT / 'cad' / 'chassis_optimized'))
    _argv = sys.argv; sys.argv = ['x']
    import make_viewer_tabs as mvt    # noqa: E402
    sys.argv = _argv
    silk = mvt.devebox_silk()
    import layouts as lay             # noqa: E402  (on the path via make_viewer_tabs)
    ue, v1 = lay.hole_uv(lay.hole_top('E', 1)); ut, _ = lay.hole_uv(lay.hole_top('T', 1))
    u0 = (ue + ut) / 2 - 20.0; vtop = v1 + 7.33
    labels = {(round(l[1], 2), l[2]) for l in silk['labels']}
    missing = []
    for s in d['sockets']:
        u, v = lay.hole_uv(s['hole'])
        name = s['mcu'].replace('+5V', '5V')
        if (round(vtop - v, 2), name) not in labels:
            missing.append(f'{s["ref"]} pin {s["pin"]} {name}')
    check(len(silk['labels']) == 88 and not missing, f'88 labels, each at its pin row with its name {missing[:4] or ""}')
    side_ok = all((l[0] < silk['w_mm'] / 2) == (l[3] == 'L') for l in silk['labels'])
    check(side_ok, 'each label on its own header side (J3 left, J2 right)')
except ImportError as e:
    print(f'  skip  (needs manifold3d + numpy: {e}); run with  uv run --with manifold3d --with numpy python ...')

print('\nALL PASS' if not fails else f'\n{len(fails)} FAILED')
sys.exit(1 if fails else 0)
