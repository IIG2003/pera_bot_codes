# Printed chassis, version 2 (wide and low)

> **One build only.** The robot is the topology-optimized chassis + the Optimus geared 4-bar gripper + the
> dot-board electronics layout. The Normal / Optimized-claw variants and electronics layouts A / B were removed
> (they remain in git history). Printable STLs: `chassis_optimized/*.stl` + `chassis_optimized/optimus_gripper/*.stl`
> (regenerate: `python chassis_optimized/make_optimized.py`). Viewer: `python chassis_optimized/make_viewer_tabs.py`
> (writes both `robot_assembly.html` files). Collision check: `uv run chassis/check_collisions.py --fasteners`.


Version 1 had a tall stack of three boards on 10–55 mm standoffs. Version 2 uses the space the rules and the arena allow. The body is wider, the battery and power modules sit low in the base, and the controller boards lie on one flat top deck.

Run the scripts in this order: `python make_chassis.py`, `python make_claw.py`, `python make_camera.py`, `python make_viewer.py`. They need `numpy`, `matplotlib` and `manifold3d`. Each script checks its parts for collisions:

- **Chassis:** printed parts against every bought part, in both electronics layouts.
- **Claw:** the lift through its full travel.
- **Camera:** every tilt angle (wires included) combined with every lift position.

**`robot_assembly.html`** shows the assembled robot in 3D in a browser. It has sliders for the camera tilt, the claw lift, the fingers and an exploded view. It also has the electronics layout picker, all the screws, nuts and standoffs, an *Electronics & screws* view, a parts list, the competition arena around the robot, a height ruler and the 20 cm limit box.

![assembly](chassis_preview.png)

## Size, and why

| | v1 | v2 |
|---|---|---|
| Body (deck) | 113 × 96 mm, boards up to 135 mm high | **110 × 144 mm, deck top at 61 mm** |
| Base | 84 × 48 mm | 102 × 112 mm |
| Wheel track | 76 mm | **125 mm** |
| Highest point | 173 mm (finger servos, claw raised) | 173 mm (same claw) |

- **Length:** the robot can't get longer. At mid-swing the claw tips are 199 mm from the back of the deck, so the length is already at the 200 mm limit.
- **Width:** the limit is turning. In the maze the walls are about 119 mm from the cell centre. In the obstacle field, the widest robot that gets from the start to the goal is about 230 mm across. So every point must stay inside a circle of about 110 mm around the axle. The deck reaches 93 mm (rounded rear corners), and the claw tips reach 109 mm.
- **Centre of gravity:**
  - In layout A, the battery (the heaviest part) sits on the floor plate, between z = 28 and 48 mm.
  - The deck is 61 mm up, and the only tall parts are the claw and the camera.

## Electronics layouts (pick one in the viewer)

| | A: low centre of gravity | B: everything on the deck |
|---|---|---|
| Inside the base | 2 × 18650 holder, 2S BMS, 2 × MP1584 buck, TB6612FNG | only the motors and wiring |
| On the deck | STM32H743 board (on 6 mm standoffs), PCF8574, MPU-6050 | battery (BMS on top), STM32, 2 × buck, TB6612FNG, MPU-6050, PCF8574 |
| Good for | Stability: the claw lifts weight up front, so a low battery helps | Reaching and rewiring everything without opening the base |
| Print | `base_A.stl`, `electronics_deck_A.stl` | `base_B.stl`, `electronics_deck_B.stl` |

Both layouts have the start and calibrate buttons and the blue and green LEDs at the front left of the deck. The switch and charge jack are in the rear wall of the base.

- **Holding the parts:**
  - The battery holder is held with 2 cable ties through slots.
  - The modules without mounting holes (buck converters, TB6612FNG, BMS, MPU-6050, PCF8574) are held with double-sided foam tape.
- **The STM32 board:** a DevEBox STM32H7XX-M, 68 × 40 mm. stm32-base.org gives only its outline, 4 M3 holes and header types. The hole and part positions in `layouts.py` are scaled from its photo (±1 mm). Measure your board and correct `STM32_HOLES` if they differ.
- **Changing a layout:** module positions are in `layouts.py` (`ITEMS`). Move a module and rerun: the fit check reports overlaps, and the deck holes follow.

## Tilting ESP32-CAM

![camera](camera_preview.png)

The ESP32-CAM's camera cable is short, so the **whole board tilts with the camera**. The board lies sideways in `camera_pocket.stl`:
- The board has no screw holes. It sits in a two-piece case with rounded corners that **snaps shut without screws**, after the Mini Pan-Tilt ESP32-CAM case (printables 459191, CC BY-SA 4.0). The board drops into the back shell (`camera_pocket.stl`) from the front, and the front shell (`camera_cover.stl`) clips on with four latch fingers that hook into a groove along both long sides. It clamps the board's two end strips and has a 10 mm camera opening, a flash window and air slots. To open it, lever a finger out with a fingernail.
- The pocket's right end wall screws to the horn of a **standard 180° SG90**. A continuous-rotation SG90 can't hold an angle, so it won't work here.
- The SG90 stands in `camera_tower.stl` at the front right of the deck.
- The header pins point out of the open back half of the pocket, and the wires (Dupont fits) leave backwards over the deck. Leave about 40 mm of slack for the tilt.

| Tilt (down from horizontal) | Use | Floor it sees (claw raised) |
|---|---|---|
| 34° | Colour checks, as in the simulation | 91 to 384 mm ahead, 100 % open floor |
| **50°** | **Line following** | 73 to 176 mm ahead, image centre at 100 mm, 101 mm wide, 86 % open floor |
| above 60° | – | the deck edge fills the bottom of the picture |

- **Where it sits:** the tilt axis is at x = 34, z = 79 mm. The lens is at y = −3.75 mm (the board is off-centre so the servo fits), and the firmware has to allow for that offset.
- **With the IR bar:** at 50° the camera sees bends and junctions 40–140 mm ahead of the IR bar (x = 36), while the bar keeps the robot on the line.
- **Claw lowered:** the claw blocks most of the floor view, so follow lines with the claw raised.

To make room for the 49 mm-wide pocket and its servo, the claw masts and links moved out 16 mm each side compared with v1. The claw is now 129 mm wide over the links, and the carriage is wider to match. The claw positions and finger travel are unchanged.

## Parts to print

| File | Qty | Notes |
|---|---|---|
| `base_A.stl` or `base_B.stl` | 1 | Floor plate, walls, 8 VL53L0X mounts, line-bar crossbar. Lies deck-down, no supports |
| `electronics_deck_A.stl` or `_B.stl` | 1 | 110 × 144 mm, prints flat |
| `motor_cradle.stl` | 2 | Same part both sides |
| `caster.stl` | 1 | Holds a ½″ steel ball |
| `camera_tower.stl`, `camera_pocket.stl`, `camera_cover.stl` | 1 each | Tower and pocket lie on their flat faces; the front shell prints face-down, fingers up |
| `lift_mast_left.stl`, `lift_mast_right.stl` | 1 each | |
| `lift_link.stl` × 3, `lift_link_servo.stl` × 1, `lift_spacer.stl` × 3 | | |
| `claw_carriage.stl`, `claw_finger_left.stl`, `claw_finger_right.stl` | 1 each | |

Print settings: PLA or PETG, 0.2 mm layers, 3 walls, 25–30 % infill, no supports.

## Top cover

`top_cover.stl` (chassis_optimized/, 69 g) is a hood over everything behind the camera / mast line, so nobody
can poke the boards on the bus or in the pits. It never touches a moving part (camera tilt, lift links and
the hand all stay in front of x = 12.8 mm). Stepped roofs: dot board 115 mm, MPU 90, OLED 74 (with a
window), OLED plug strip 96, joystick 84 (stick hole; SET / RST are pin holes, so a pen is needed and they
can't be pressed by accident). Light pipe over the RGB LED, 2 mm vent slots over the DevEBox. The front is
open under z = 76 for the camera / servo / hand cables; a fence printed on the deck closes the bottom, leaving
a 3.5 mm cable slot. 4 x M3x10 screws go in sideways (2 rear, 1 each side) into fins printed on the deck.
Print it upside down (the high roof on the bed). The viewer has a "Top cover" checkbox.

## Screws and hardware

The viewer's parts list has every piece. For buying, `firmware/tools/circuit/shopping.html` merges them into seven bulk items (M3×20 and M3×10 cut down to the shorter lengths, M3 nuts, M3 nylocs, M2×8 self-tapping, two standoff lengths) with exact counts. Where this table differs, the viewer and the shopping page are right.

| Where | What |
|---|---|
| Deck → base | 4 × M3×10 into the side lugs (self-tapping) |
| Motor cradles | M3×16 pan head (cut from M3×20) sunk in a floor counterbore, nut in the cradle's hex pocket |
| Caster | M3×10 pan head on the floor, nuts in the hex pockets |
| OLED, joystick | Straight into posts printed on the deck: M2×8 (OLED), M3×10 (joystick) |
| Masts, camera tower → deck | M3×10 from under the deck, nuts on top |
| Mast pivots | 3 × M3×20 + spacer + nyloc (the 4th pivot is the MG90S shaft) |
| Carriage pivots | 4 × M3×10 + nyloc |
| Servo tabs (lift, fingers, tilt) | M2 self-tapping screws from the servo bag |
| VL53L0X modules | 2 × M2×8 + nut each |
| Line sensor board | 2 × M3 standoffs (14 mm) under the crossbar |
| STM32 board | 4 × M3×6 standoffs + 8 × M3×6 screws |
| ESP32-CAM cover | none: snap fit |

## Controller values

`controllers/final_robot/config.py` (`REAL_ROBOT = True`) has the new values:
- `AXLE_TRACK` 0.125
- `ROBOT_RADIUS` 0.088
- the new VL53L0X positions (the side sensors are now at x = −30 mm, behind the wheels)
- `OFF_B` 0.062 and `OFF_SIDE` 0.058

The claw values (`PIECE_OFFSET`, `LIFT_SERVO_DEG`, finger angles) are unchanged.
