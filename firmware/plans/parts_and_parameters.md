# KATI (Design 4): parts and the parameters we assume (and what to measure)

> Design 3 is retired (8 Dec): rows that still say Design 3 apply to Design 4 unless a Design 4 value is given.

Status: **D** datasheet / register setting · **C** CAD · **G** guess · **S** tuned in the simulator (not on the robot) · **R** rulebook.
Fill **Measured** during the hardware session (plan H5); everything measured goes to `calib/robot_calib.json`.
As of 7 Dec nothing below has been measured on the real robot.

## Problems found while making this list (fix or measure first)

| # | Problem | Where | Effect | Action |
|---|---|---|---|---|
| 1 | ~~QTR pitch 8 mm vs Pololu 9.525 mm~~ **resolved**: the board bought is Tronic MD0167 (66 mm wide), 8 mm pitch - the firmware's 8 mm is right | `motion_ctrl.hpp:185` | - | none |
| 2 | Kinematic simulator still uses the **139 mm** track (Option 1) | `sim/stm32shim/phys.h:55` `kTrueBaseMm` | the non-MuJoCo kinematic yaw is wrong | set to 105 mm (or the fitted track) |
| 3 | BOM buys **PETG**, masses assume **PLA** (1.24 g/cm³ × 0.35 infill) | `export_design3.py:45` | small mass / CoG error | weigh the real robot; use PETG 1.27 |
| 4 | Camera FOV given three ways (57° / 65° / 66°), vertical FOV unknown | `make_camera.py:38`, `vision_cv.cpp:279,329` | blob distance and gap table off | ruler photo (H5) |
| 5 | Camera height 158.5 mm (CAD) but gap table made for 147 mm | `vision_cv.cpp:328-374` | gap distances off ~8 % | regenerate `kRowDistCm` from the measured height / FOV |
| 6 | Shopping list says "139 mm track" for the N20 row | `tools/circuit/shopping.html` | documentation | update to 105 mm |
| 7 | **Rulebook: an attempt is stopped after 15 s without progress** | rulebook | long recovery loops / re-planning lose the attempt | cap every recovery so the robot always makes progress within ~10 s |
| 8 | Rulebook robot limit 200 × 200 × 200 mm | rulebook | Design 4 is 108 × ~168.5 mm stowed: OK; check the arm/mast pose at the start box | measure in the start pose |

## Drive: GA12-N20 50:1 with Hall encoder (×2, RB0267), TB6612FNG, wheels 43 × 19 mm (RB0003, out of stock)

| Parameter | Assumed | Where | Status | Measured |
|---|---|---|---|---|
| Wheel diameter | 43.8 mm | `robot_geometry.hpp:12`, `odometry.cppm:18` | C | |
| Track | 105 mm | `robot_geometry.hpp:11`, `odometry.cppm:19` | C | |
| Encoder ticks / wheel rev | 1400 (7 PPR × 50 × 4) | `odometry.cppm:20`, `motion_ctrl.hpp:30` | D (ratio unverified) | |
| Top speed at 100 % duty | 2840 ticks/s ≈ 280 mm/s; right × 0.96 | `phys.h:18-19`; ff_vmax 279 / 268 mm/s `motion_tuned.hpp:14-15` | G / S | |
| Time constant driven / coast | 80 / 150 ms | `phys.h:20`, `motion_ctrl.hpp:41` | G | |
| Dead zone | 0 (stm32_sim); 0.02–0.08 (trainer) | `phys_mujoco.cpp:271-273`, `motion_bench.cpp:74-90` | G | |
| Battery sag | none (stm32_sim); 0.90–1.04 (trainer) | same | G | |
| PWM | 20 kHz, 255 steps, slew 2 / ms, 1 kHz ISR, 1 s fail-safe | `motor.cppm:31-36` | design | — |
| Tyre friction / rolling | 1.0 / 0.00085, radius 21.9 mm | `arena_template.xml:161` | G | |
| Controller gains | trained, then capped (h_kp ≤ 8, w_kp ≤ 0.003, w_max ≤ 2.5, alpha ≤ 20) | `motion_tuned.hpp`, `app_main.cpp:195-203` | S | retrain after H5 |
How to measure: task `C` facing a wall ~70 cm away → `tools/calib/fit_drive.py`.

## Gyro: GY-521 MPU-6050 (main) - GY-9250 MPU-9250/6500 (spare)

Which one: compared for what the robot uses (Z gyro for heading only), the **MPU-6050 is the better fit** - gyro rate
noise ~0.005 vs ~0.01 deg/s/sqrt(Hz), FIFO 1024 vs 512 B (a loop pause of 2.5 s vs 1.3 s loses no rotation), 4 wires
(the GY-9250 also needs NCS -> 3V3, FSYNC -> GND). The MPU-6500/9250's better zero-rate offset and temperature drift are
cancelled by the boot calibration and the bias re-tracking at every stop; its magnetometer is unusable next to the
motors. The firmware accepts both (WHO_AM_I 0x68 / 0x70 / 0x71 / 0x73), so the spare swaps in with no code change.


| Parameter | Assumed | Where | Status | Measured |
|---|---|---|---|---|
| Range / scale | ±500 °/s, 65.5 LSB/(°/s) | `mpu6050.cppm:26,71` | D | scale ±% |
| Filter / rate | 44 Hz DLPF, 200 Hz FIFO, Z only | `mpu6050.cppm:69-70` | D | |
| Bias | calibrated 1 s at boot, re-tracked when still | `mpu6050.cppm:18` | runtime | drift °/min |
| Sim bias / noise | 0.53 °/s, σ 3 LSB | `stm32_core.cpp:492-502` | G | |
| Delay to controller | 3–12 ms (trainer) | `motion_bench.cpp` | G | from `C` |
How: still second of `C` (bias, noise); spins vs encoders (delay); 4 hand-turned full turns against a wall line (scale).

## Distance: 8 × VL53L0X (GY-530)

| Parameter | Assumed | Where | Status | Measured |
|---|---|---|---|---|
| Timing budget | 33 ms (~30 Hz) | `vl53l0x.cppm:39` | D | |
| Valid range | status 11, 15–1800 mm used | `vl53l0x.cppm:44,389-394`, `sensing.hpp` | D / G | |
| Mount poses x, y, yaw | table | `robot_geometry.hpp:18-20` | C | |
| Field of view | ±12.5° cone (sim: 9 rays 0/±6/±12°) | `phys_mujoco.cpp:174-176` | D / G | |
| Noise | σ 4 mm + ±3 mm | `phys_mujoco.cpp:191`, `stm32_core.cpp:374` | G | per sensor |
| Offset / scale per sensor | none (0 / 1) | — | G | per sensor |
| Black cube range | not seen beyond 0.42 m | `phys_mujoco.cpp:187-188` | G | |
| Floor hits | ignored below 12 mm | `phys_mujoco.cpp:185` | G | |
How: robot square to a white wall and to a black cube at 50 / 100 / 200 / 400 / 800 mm, each sensor → `fit_tof.py`.

## Line: Pololu QTR-8RC

| Parameter | Assumed | Where | Status | Measured |
|---|---|---|---|---|
| Sensor pitch | **8 mm** (real 9.525 mm?) | `motion_ctrl.hpp:185` | **likely wrong** | |
| Position | x = 41.3 + LINE3_DX, z 5.9 mm, D1 left | `export_design3.py` | C | |
| RC timeout | 2500 µs | `qtr8rc.cppm:23` | G | |
| Calibration min / max | 150 / 2000 µs, all channels | `qtr8rc.cppm:33-34` | G (OLED recalibrates) | per channel |
| Thresholds | channel > 100, seen > 300, wide (junction) > 500 | `motion_ctrl.hpp:181-184` | G | |
| Line | 20 mm black | rulebook | R | |
| Sim model | 180 + (1 − reflectance) × 1700 µs ± 25 | `stm32_core.cpp:299-301`, `phys_mujoco.cpp:193-201` | G | |
How: white floor / black line / each coloured tile under the sensor, plus a slow sweep across the line → `fit_qtr.py`.

## Camera: AI-Thinker ESP32-CAM + OV3660

| Parameter | Assumed | Where | Status | Measured |
|---|---|---|---|---|
| Image | 160 × 120 RGB565, ~25 fps, 2 frame buffers | `camera_app.cpp:45,187-192` | design | fps |
| Horizontal FOV | 57° / 65° / 66° (conflicting); vertical unknown | `make_camera.py:38`, `vision_cv.cpp:279,329` | **conflicting** | ruler photo |
| Lens distortion | k1 = −0.15 (claimed) | `vision_cv.cpp:328` | G | |
| Lens height / offset | 158.5 mm; 10.5 mm ahead of the tilt axis; pan axis x 15.5 mm | CAD | C | |
| White balance | gains Q8, red 1.14; 'W' = grey-world | `vision_cv.hpp:45`, `vision_cv.cpp:132,190-201` | G | |
| Colour classes | red hue < 18 or ≥ 338, yellow 22–69, green 85–150, blue 195–250; colour needs max ≥ 64, chroma ≥ 35, sat ≥ 40 % | `vision_cv.cpp:16-41` | G | from photos |
| Floor black / white | max < 52 / min > 130 and spread < 48 | `vision_cv.cpp:165-166` | G | |
| Floor patch | grid cols 6–13, rows 10–14; colour ≥ 28 %, black/white ≥ 45 % | `vision_cv.cpp:133,319-325` | G | |
| Line scan | rows 50 / 68 / 85 %, threshold 62 % of row mean, width 6–145 (of 160) | `vision_cv.cpp:59-91,289-315` | G | |
| Blob distance | 3900 / span (cm) for a 5 cm cube | `vision_cv.cpp:279-282` | G | pairs at 10–60 cm |
| Gap table | `kRowDistCm` {90 … 8} for 147 mm height, tilt 34° | `vision_cv.cpp:328-374` | G (wrong height) | regenerate |
| Link | USART2 115200, `$PB,…` per frame | `vision_uart.cppm:42-53,107-123`, `camera_app.cpp:407` | design | |
How: photo set (tiles, pieces at 10–60 cm, line, junctions, corridors, ruler) under the arena lighting → `tools/calib/vision/`.

## Servos (50 Hz)

| Channel | Part | Degrees | Pulse µs | Slew °/s | Status | Measured |
|---|---|---|---|---|---|---|
| Lift | MG90S (RB0057) | −48 … 62 | 919 … 2081 | 180 | D / G | |
| Grip (12T → 20T) | MG90S | 10 … 60 (jaws 21.6 … 57.6 mm) | 1060 … 1940 | 240 | D / G / C | |
| Tilt | SG90 (RB0007) | 0 … 75 | 1104 … 1896 | 260 | G | |
| Pan | SG90 | −90 … 90 | 550 … 2450 | 360 | G | |
Defined in `servo.cppm` (`kDefaultCal`, boot 62 / 10 / 34 / 0); the simulator copies them (`phys_mujoco.cpp` `kServoCal`).
Every channel uses 10.56 µs per servo degree, centred on 1500 µs at the middle of its range. **Fit each horn while
the servo holds 1500 µs** with the joint at mid-range: lift +7°, jaws 35°, tilt 37.5°, pan 0°. (Until 8 Dec lift, grip
and tilt used 14–19 µs/°, which would over-swing a real servo; the lift alone would have gone ~170° instead of 110°.)

**MG90S, Tronic RB0057 "Servo Motor Metal Wheel MG90 Full Set"** (Tronic page + components101 MG90S datasheet):

| Spec | Tronic | Datasheet | CAD (`make_claw.py`) | Fit |
|---|---|---|---|---|
| Body L × W | 21.5 × 11.8 mm | 22.5 × 12 mm | 22.8 × 12.2 (pocket +0.5) | fits, ≥ 0.3 mm slack |
| Body height | 22.7 mm | — | `SV_H` 22.7 | matches |
| Over the tabs | — | 32.5 mm | holes 27.8 apart | matches the usual 27.5–28 |
| Height with horn | — | 35.5 mm | — | — |
| Speed | 0.1 s/60° at 4.8 V | 0.1 s/60° (4.8 V), 0.08 (6 V) | slew 180 / 240 °/s | no-load 600 °/s; ours is slower on purpose (load, current spikes) |
| Torque | 2.2 kgf·cm | 1.8 (4.8 V), 2.2 (6 V) kgf·cm | — | lift needs ~0.4 kgf·cm (65 g at 60 mm): 4× margin |
| Pulse | — | 1–2 ms = ±90° (min.) | 10.56 µs/° | bench check |
| Wires | orange signal, red +, brown − | same | — | — |

The pedestal is printable as is: the servo height and footprint match the CAD, so the caliper check is no longer
needed. The tab-to-spline height is the one value no doc gives exactly; check that the horn seats fully on the
spline when you assemble.
How: protractor sweep per servo, timing of a 90° move, settle; safe stand (arm −48, jaws 60) floor clearance ≥ 10 mm; grab cube and cylinder.

## Body and power

| Parameter | Assumed | Where | Status | Measured |
|---|---|---|---|---|
| Mass | 445 g | `export_design3.py` | C + D masses | scale |
| Centre of gravity | 26 mm behind the axle | same | C | balance point |
| Outline / spin radius | rectangles; 105.6 mm | `robot_geometry.hpp` | C | |
| Bought masses | 2×18650 105 g, carrier + STM32 45, XL4015 15, BMS 6, TB6612 4, OLED 5, joystick 5, MPU 3, wiring 30, wheels 12 each | `export_design3.py:46,54-57,165` | G | |
| Battery | 2S 18650, 2S BMS 20 A, XL4015 5 V for all 5 V loads | BOM | D | voltage under 4-servo load |

## Arena (rulebook vs simulator)

| Item | Rulebook | Simulator |
|---|---|---|
| Arena | 2.44 × 3.66 m, 3 sections of 2.44 × 1.22 m, ±2 mm / ±1 % | same |
| Section 1 | 10 cm cubes | 0.1 m black |
| Maze | 9 × 4, 250 mm pitch, walls 12 × 100 mm, ~238 mm clear | same, white walls, black floor |
| Line | 20 mm | 20 mm |
| Pieces | blue cylinder Ø50 × 50, green cube 50 mm | same, 40 g, friction 0.6 |
| Board | 3 × 3, 400 × 300 mm spacing, 1220 × 920 mm | — (to model in Phase D) |
| Robot | ≤ 200 × 200 × 200 mm | — |
| Timing | 15 min total, ≤ 3 attempts, stopped after 15 s without progress, 2 min calibration before the slot | — |
| Colours | tile colours not specified in the text | blue 0 0 0.5, green 0 0.6 0 (replace with measured) |
