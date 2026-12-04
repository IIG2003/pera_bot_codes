# Printed chassis (8-sensor build)

The chassis is built around the simulated robot (`protos/FinalRobot.proto`): the axle sits 8 mm ahead of centre, the wheels are 40 mm, the line bar is 36 mm ahead of the axle, and the rear caster is at x = −30. On top, a deck tower holds the three `pcb_final` boards on their own M3 holes.

All dimensions are set at the top of `make_chassis.py` (chassis) and `make_claw.py` (claw and lift). After changing one, run `python make_chassis.py` and then `python make_claw.py` to rebuild every STL and preview. `make_claw.py` also sweeps the lift through its full travel and reports any collision. The scripts need `numpy`, `matplotlib` and `manifold3d`.

![assembly](chassis_preview.png)

## Parts to print

| File | Qty | Size (mm) | Notes |
|---|---|---|---|
| `base.stl` | 1 | 89 × 80 × 33 | Lower deck, sensor walls with the 8 VL53L0X mounts, line-bar crossbar. Already lying deck-down; no supports needed |
| `electronics_deck.stl` | 1 | 111 × 96 × 25 | Board deck with the tilted camera mount and the 4 mast holes. Prints flat |
| `motor_cradle.stl` | 2 | 28 × 18 × 13 | Channel facing up. The same part works on both sides |
| `caster.stl` | 1 | 18 × 30 × 21 | Holds a ½″ (12.7 mm) steel ball: press it in, the slits let it snap past the lip |
| `chassis_assembly.stl` | – | – | Every chassis part in its place. Import it to look at the fit; don't print it |
| `lift_mast_left.stl`, `lift_mast_right.stl` | 1 each | 44 × 34 × 16 | Lying on the outer face. The left one has the window for the MG90S |
| `lift_link.stl` | 3 | 76 × 7 × 3 | Plain links, M3 holes at both ends |
| `lift_link_servo.stl` | 1 | 76 × 7 × 3 | Left lower link: screw the MG90S single-arm horn to it |
| `lift_spacer.stl` | 3 | Ø7 × 7.5 | Between the mast and the link on the 3 bolted mast pivots |
| `claw_carriage.stl` | 1 | 90 × 38 × 47 | Back bar, two finger-servo plates and the side frames. Already upside down (servo plates on the bed). The back bar bridges 50 mm |
| `claw_finger_left.stl`, `claw_finger_right.stl` | 1 each | 61 × 23 × 40 | Print standing up, as they are in the file |

Print settings: PLA or PETG, 0.2 mm layers, 3 walls, 25–30 % infill, no supports. The chassis uses about 85 g of plastic and the claw and lift about 65 g.

**Tinkercad:** Import each STL with units set to **mm**. You can add text or holes, then export as STL for your slicer. If you change a hole, keep the same position for its matching part (deck ↔ base lugs, deck ↔ cradles/caster).

## Hardware

| Where | What |
|---|---|
| Motor cradles → base deck | 4 × M3×16 countersunk from inside the base, nuts in the cradle's hex pockets |
| Caster → base deck | 2 × M3×8 countersunk, nuts in the flange pockets |
| Electronics deck → base | 4 × M3×10 screwed into the side lugs (2.8 mm holes, self-tapping) |
| Power board | 4 × M3 standoffs **10 mm** |
| Sensor board | 4 × M3 standoffs **30 mm** (they pass beside the power board) |
| Main board | 4 × M3 standoffs **55 mm**, e.g. 25 + 30 stacked (they pass beside both boards) |
| Line sensor board | M3 standoffs from the crossbar slots, about 12 mm. Set them so the sensor faces are 3–5 mm above the floor |
| VL53L0X modules | M2×6 + nuts. The holes are 20 mm apart, one above the other (GY-530 style module standing on end). Glue other modules |
| Battery | 2 × 18650 holder (77 × 41 × 20) inside the base, held with 2 cable ties through the deck slots |
| Rear wall | 6.5 mm hole for a mini toggle switch, 8 mm hole for the DC charge jack |
| Masts → electronics deck | 4 × M3×10 + nuts |
| Mast pivots | Left lower: the MG90S shaft (servo tabs against the inside of the mast, M2 screws from the servo bag). Other 3: M3×20 + spacer + nyloc nut, not over-tightened |
| Carriage pivots | 4 × M3×10 + a washer between link and frame + nyloc nut |
| Finger servos | 2 × SG90 dropped into the carriage plates shaft-down, tab screws from the servo bag. Screw each horn to the top of its finger (pilot holes along the finger), then push it on the spline and fit the centre screw through the hole in the finger's bottom |

## Changes from the simulation

The real parts didn't fit the simulated dimensions exactly. `controllers/final_robot/config.py` has these values: set `REAL_ROBOT = True` on the real robot and leave it `False` for Webots.

- **Wheel track 76 mm instead of 64 mm.** Two N20 motors with encoders are about 31 mm long each, so back to back they don't fit inside a 64 mm track. `AXLE_TRACK = 0.076`. If your motors are a different length, change `MOTOR_LEN` in the script and update this value too.
- **Distance sensor positions** (`DISTANCE_SENSORS`). The base is 84 mm long so the 18650 holder fits, and the angled modules sit on the chamfered corners:

  | Sensor | x, y (m) | was |
  |---|---|---|
  | `ds_f` | 0.044, 0 | 0.041, 0 |
  | `ds_fl45` / `ds_fr45` | 0.0435, ±0.022 | 0.041, ±0.018 |
  | `ds_fl70` / `ds_fr70` | 0.030, ±0.0279 | 0.030, ±0.026 |
  | `ds_l` / `ds_r` | 0, ±0.026 | same |
  | `ds_b` | −0.044, 0 | −0.041, 0 |

  `OFF_F` and `OFF_B` are 0.044, and `END_STOP_X` is 0.150 so the longer body still stops inside END.
- **Width:** the top deck and the main board are 96 mm wide, and the robot is 86 mm wide over the wheels (simulation: 74 mm). It's still well inside the 20 cm limit, and the 25 cm maze cells leave plenty of room. Without the claw the robot is 113 × 96 × about 135 mm.

## Claw and lift

![claw](claw_preview.png)

The lift is a parallelogram on the left and right of the deck front, as in `docs/robot_3d.html`. Two 68.6 mm links per side keep the carriage level as it swings from −45° (lowered) to +45° (raised). The MG90S drives the left lower link directly. At both ends of the travel the claw sits where the simulated slider puts it:

| | Bar centre (x, z) | Fingers above the floor |
|---|---|---|
| Lowered (`LIFT_DOWN`) | 47, 21 mm | 8–33 mm (plus the horn blocks up to 47 mm, outside the piece) |
| Raised (`LIFT_UP`) | 47, 118 mm | from 105 mm, clear of the 10 cm walls and obstacles |

The two fingers are 56 mm long with a 16 mm hook. They are 58 mm apart (inner faces), so a 50 mm cube or cylinder has 4 mm of play each side. Fully open (0.70 rad) the claw is 137 mm wide.

**Size:** stowed or lowered, the robot is 179 × 97 × 173 mm. Mid-swing the finger tips reach 133 mm ahead of centre, 199 mm from the rear of the deck. That keeps it inside 200 mm all the time.

**Checked by `make_claw.py`:** sweeping the lift from −45° to +45° in 5° steps, nothing on the carriage, fingers, finger servos or links touches the chassis, boards and their standoffs (with room for parts on each board), camera, sensor modules, masts or lift servo. With a 50 mm piece in place, the fingers clear it both open and straight.

**Setting up the servos:**
- **Lift:** fit the horn so the links are level (0°) at servo mid-travel. `LIFT_UP` is then +45° and `LIFT_DOWN` is −45°. In the port of `hardware.py`, map slider position 0 → +45° and −0.095 → −45°.
- **Fingers:** `FINGER_OPEN` 0.70 rad = 40° outward, and `FINGER_CLOSED` −0.06 rad = 3.4° inward from straight ahead. Fit each finger pointing straight ahead at the servo angle you choose for 0. The left and right servos turn in opposite directions.

**Controller values for the real robot** (also under `REAL_ROBOT` in `config.py`; `LIFT_SERVO_DEG` gives the lift servo angles):
- The bar's front face is at x = 49 mm (simulation: 46), so `PIECE_OFFSET` is 0.074.
- `ds_f` (now at x = 44 mm) reads about 5 mm when a piece touches the bar, so `GRAB_TOUCH = 0.006` still works on paper. However, a VL53L0X is not accurate below about 30 mm. Test this reading on the real robot early. If it isn't reliable, use a micro switch on the bar or a fixed drive-in distance.
- When lowered, the finger-servo plates sit in the beams of `ds_fl45`/`ds_fr45`. Section 3 only uses `ds_f`, `ds_l` and `ds_r` while the claw is down, so that's fine. Raised, the claw is above every sensor beam.

## Not included yet

- **Camera cable.** The OV2640 mount is at the deck front, looking 34° down, as in the simulation. The ESP32-S3 sits on the main board about 55 mm higher, so the camera needs a 100 mm FPC version or an extension cable. The lift servo sits just above the camera mount.
