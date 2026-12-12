# KATI / PeraBots 2026 — Complete Project Guide

> One consolidated document: every Markdown file in the repository (merged, duplicates removed) plus a catalogue of every script and build file. Generated from the repo; source files stay where they are.

## Contents

### Part A — Documentation

1. [🤖 KATI — PeraBots 2026 Autonomous Robot](#a1) — `README.md`
2. [🤖 KATI — Autonomous Competition Robot](#a2) — `firmware/README.md`
3. [KATI — Printed Chassis CAD Library (cad/chassis/)](#a3) — `chassis/README.md`
4. [Mechanical FEA Validation & Topology Optimization Report](#a4) — `chassis_optimized/FEA_VALIDATION_REPORT.md`
5. [KATI — Stress-Tested & Topology-Optimized Chassis (chassis_optimized/)](#a5) — `chassis_optimized/README.md`
6. [KATI — Custom PCB Carrier & DIY UV/CNC PCB Machine](#a6) — `firmware/pcb/README.md`
7. [KATI — ADAS Anti-Collision & Maze Safety Upgrade Plan](#a7) — `firmware/plans/adas_maze_safety_plan.md`
8. [PeraBots Design 3: full mission port + sim-to-real calibration and training plan](#a8) — `firmware/plans/full_port_and_training_plan.md`
9. [Overnight work, 8 Dec 2026 (user asleep): full run until it passes, then the print set](#a9) — `firmware/plans/overnight_8dec.md`
10. [KATI (Design 4): parts and the parameters we assume (and what to measure)](#a10) — `firmware/plans/parts_and_parameters.md`
11. [Control](#a11) — `firmware/stm32h7/app/control/README.md`
12. [Drivers](#a12) — `firmware/stm32h7/app/drivers/README.md`
13. [KATI · PeraBots Studio — Team Data_LABS (University of Colombo, Physics Department)](#a13) — `firmware/studio/README.md`
14. [KATI (PeraBots, Design 4 "Pocket"): 3D print job](#a14) — `print_kati/PRINT_SPEC.md`

### Part B — Scripts and build files

- [Script catalogue](#part-b)

### Part C — Build and run commands

- [Build, flash, run and test commands](#part-c)

---

# Part A — Documentation

<a id="a1"></a>

## A1. 🤖 KATI — PeraBots 2026 Autonomous Robot

*Source: `README.md`*

<div align="center">


**Team Data_LABS (`DL`) · University of Colombo, Physics Department (`UOC PD`) · 2026**

[![MCU](https://img.shields.io/badge/STM32H743VIT6-480%20MHz%20·%20C%2B%2B23-03234B?style=for-the-badge&logo=stmicroelectronics)](firmware/stm32h7/)
[![Vision](https://img.shields.io/badge/ESP32--CAM-OV3660%20Vision-E7352C?style=for-the-badge&logo=espressif)](firmware/esp32cam/)
[![Size](https://img.shields.io/badge/Design%204%20Pocket-168.5%20×%20108%20×%20177.5%20mm-2563EB?style=for-the-badge)](chassis_optimized/)
[![Interactive 3D](https://img.shields.io/badge/🧊%20Open%20Interactive%203D%20Model-Orbit%20%26%20Zoom%20on%20GitHub-16A34A?style=for-the-badge)](docs/kati_3d_interactive.stl)

<br>

[![KATI Hero](docs/kati_hero.png)](docs/kati_3d_interactive.stl)

*Click the image above (or the green button) to launch **GitHub's interactive 3D viewer** and spin KATI in full 3D.*

</div>

---

#### 🔄 360° Live Turntable & Interactive 3D

<div align="center">

![KATI 360° Turntable](docs/kati_turntable.gif)

| Interactive 3D Option | How to Open | What You Get |
|---|---|---|
| **🧊 Native GitHub 3D Viewer** | Click [**`docs/kati_3d_interactive.stl`**](docs/kati_3d_interactive.stl) | Instant 3D WebGL orbit, zoom & wireframe right inside GitHub |
| **🎛️ Full-Color Assembly Viewer** | Open [`chassis_optimized/robot_assembly.html`](chassis_optimized/robot_assembly.html) locally | Exploded view, arm/gripper/pan-tilt sliders, X-ray & 3D LiDAR sim |

</div>

---

#### 🔍 Inside KATI (Design 4 "Pocket")

<div align="center">

![KATI 4-View Showcase](docs/kati_views.png)

</div>

| Subsystem | Hardware & Design Highlights |
|---|---|
| **Footprint** | `168.5 × 108.0 × 177.5 mm` (`90 mm` slim body, `89 mm` wheel track, `189.7 mm` spin circle in `238 mm` maze cells) |
| **Compute** | **STM32H743VIT6** (`480 MHz`, C++23 modules) master + **ESP32-CAM (`OV3660`)** classical-CV coprocessor |
| **Sensors** | `8× VL53L0X` ToF laser ring · `MPU-9250/6500` 200 Hz FIFO gyro (enclosed internal shelf) · `MD0167` 8-ch IR line array |
| **Gripper & Mast** | Geared 4-bar **Optimus Hand** (`MG90S` lift + `SG90` jaws, `0.0 mm³` laser blockage) + Mars Rover pan-tilt camera mast |
| **Cockpit** | Flush roof `0.96"` OLED · `5050` SMD RGB status LED · 5-way joystick · 10 flush counterbored screws · `DL` & `K.A.T.I · UOC PD` engravings |
| **Tools** | **PeraBots Studio** macOS live bench debugger · **MuJoCo** 3D physics simulator · **AES-128 ESP-NOW** wireless dual-chip OTA |

---

#### 📁 Repository Map

| Folder | What's Inside |
|---|---|
| [`chassis_optimized/`](chassis_optimized/) | Printable **Design 4** STLs (`option4_*.stl`), Optimus Hand STLs, FEA & [`robot_assembly.html`](chassis_optimized/robot_assembly.html) |
| [`firmware/`](firmware/) | Complete STM32H7 + ESP32-CAM + ESP-NOW firmware, MuJoCo simulator, PeraBots Studio & full dev guide ([`firmware/README.md`](firmware/README.md)) |
| [`chassis/`](chassis/) | Parametric CAD library, bought-part models, fasteners & collision checks |
| [`tools/`](tools/) | Interactive circuit schematic, wiring map, dot-board layout & BOM |
| [`docs/`](docs/) | KATI renders, 360° turntable & interactive [`kati_3d_interactive.stl`](docs/kati_3d_interactive.stl) |

---

#### ⚡ Quick Start

```fish
# Open the full-color interactive 3D robot assembly in your browser
open chassis_optimized/robot_assembly.html

# Open the interactive wiring, schematic & dot-board pages
open firmware/tools/circuit/index.html

# Build firmware (see firmware/README.md for full setup & simulation commands)
cd firmware && xmake build stm32h7
```

---

<a id="a2"></a>

## A2. 🤖 KATI — Autonomous Competition Robot

*Source: `firmware/README.md`*

<div align="center">


**Team Data_LABS (`DL`) · University of Colombo, Physics Department (`UOC PD`)**  
**PeraBots 2026 — University Category Final Round (`12 Dec 2026`)**

[![Platform](https://img.shields.io/badge/MCU-STM32H743VIT6%20%40%20480MHz-03234B?style=for-the-badge&logo=stmicroelectronics)](stm32h7/)
[![Vision](https://img.shields.io/badge/Vision-ESP32--CAM%20OV3660-E7352C?style=for-the-badge&logo=espressif)](esp32cam/)
[![CAD](https://img.shields.io/badge/Design%204%20Pocket-168.5%20%C3%97%20108%20%C3%97%20177.5%20mm-2563EB?style=for-the-badge)](cad/chassis_optimized/)
[![C++23](https://img.shields.io/badge/Firmware-C%2B%2B23%20Modules-00599C?style=for-the-badge&logo=cplusplus)](xmake.lua)
[![Built](https://img.shields.io/badge/Built-2026%20%C2%B7%20UOC%20PD-16A34A?style=for-the-badge)](#)

*Welcome to **KATI** — an ultra-compact, dual-processor autonomous robot built for PeraBots 2026: obstacle-field navigation, autonomous maze mapping & colour counting, and Lo Shu magic-square block manipulation.*

[3D Assembly Viewer](cad/chassis_optimized/robot_assembly.html) · [Wiring & Dot-Board](tools/circuit/index.html) · [Quick Start](#-start-here-the-friendly-how-to) · [PeraBots Studio](studio/README.md) · [Chassis & Print STLs](cad/chassis_optimized/README.md)

</div>

---

##### ✨ Meet KATI at a Glance

| Subsystem | KATI Specification (Design 4 "Pocket") |
|---|---|
| **Footprint & Agility** | `168.5 × 108.0 × 177.5 mm` (`90 mm` slim body, `89 mm` wheel track, `189.7 mm` turning circle in `238 mm` maze cells) |
| **Compute** | **STM32H743VIT6** (`480 MHz`, C++23 modules) real-time master + **AI-Thinker ESP32-CAM (`OV3660`)** classical-CV coprocessor |
| **Perception** | `8× VL53L0X` ToF laser ring, `MPU-6050` 200 Hz FIFO gyro (`MPU-6500/9250` spare supported), `MD0167` 8-channel IR line array, pan-tilt camera mast |
| **Manipulation** | Geared 4-bar **Optimus Hand** gripper (`MG90S` lift + `SG90` jaws) with `0.0 mm³` laser-cone blockage |
| **Cockpit & Diagnostics** | Flush roof `0.96"` OLED, `5050` SMD RGB status LED, 5-way joystick, **PeraBots Studio** macOS bench debugger, **AES-128 ESP-NOW** wireless dual-chip OTA |

---

#### 👋 Start here: the friendly how-to

Everything you need day to day, in plain words. Copy a command, paste it in the terminal, done.
All paths are from the project folder `~/projects/perabots`.

##### 0a. What to install (new Mac or a new teammate)

Everything comes from Homebrew. One go:

```fish
brew install xmake uv node cmake ninja llvm raylib arduino-cli open-ocd
brew install --cask gcc-arm-embedded mujoco
arduino-cli core install esp32:esp32
```

What each is for: `xmake` builds and flashes everything, `cmake` + `ninja` + `gcc-arm-embedded` build the STM32
firmware, `llvm` + `raylib` build PeraBots Studio and the simulator, `arduino-cli` (with the ESP32 core) builds the
camera and dongle code, `open-ocd` talks to the ST-Link, `uv` runs the 3D scripts, `node` exports the dot board, `mujoco` is the physics
engine for the simulator (optional: without it the simulator uses its simple motion model).
Check it all works: `xmake build stm32h7` and `cd studio; xmake build -P .` should both say `build ok`.

##### 0. One-time setup (saves a lot of typing)

The 3D scripts need a few Python libraries. `uv` fetches them for you, but the command is long, so make a
short name for it once. In **fish**:

```fish
alias cadpy 'uv run --with manifold3d --with numpy --with matplotlib --with scipy python'
funcsave cadpy
```

In **zsh/bash** put this line in `~/.zshrc` instead:
`alias cadpy='uv run --with manifold3d --with numpy --with matplotlib --with scipy python'`

From now on `cadpy some_script.py` runs any 3D script. (All commands below use it.)

##### 1. Just looking at things (nothing to install)

Every page opens in your browser and has the same orange page bar at the top, so you can hop between them.

| What | Open this file |
|---|---|
| 3D robot (spin it, explode it, move the arm, tick "Top cover" off to see inside, "Option 2" tab for the Mars Rover) | `cad/chassis_optimized/robot_assembly.html` |
| Wiring map | `tools/circuit/index.html` |
| Schematic (click a wire to see where it goes) | `tools/circuit/schematic.html` |
| Dot-board layout (hole by hole) | `tools/circuit/perfboard.html` |
| Shopping list (tick what you bought) | `tools/circuit/shopping.html` |
| Bring-up checklist: steps that are easy to miss (flash before tools, ST-Link, serial ports, pre-push checks) | `firmware/docs/BRINGUP_CHECKLIST.md` |
| Hardware bring-up notes (12 Dec 2026): what works, the faults found, gyro / ESP32-CAM / servo wiring | `firmware/docs/bringup_2026-12-12.md` |
| KATI Diagnostics: camera, all sensors, riding, single motors, servos, Bluetooth / USB / ST-Link links and the wired firmware flasher (competition vs bench build) | `firmware/tools/kati_diagnostics/` (`./run.sh`) |
| KATI Check: live ToF / line sensor / encoder view and arrow-key motor drive over the ST-Link | `firmware/tools/kati_check/` (`cargo run --release`) |

```fish
open cad/chassis_optimized/robot_assembly.html     # or double-click the file in Finder
```

After you rebuild something, press **Cmd + Shift + R** in the browser so it loads the new version.

##### 2. Where things live

| Folder | What's in it |
|---|---|
| `cad/chassis/` | The scripts that draw the robot, plus the checks (collisions, mass) |
| `cad/chassis_optimized/` | **The parts you print** (`*.stl`), the lighter "optimized" versions, FEA, Option 2, the 3D viewer |
| `cad/chassis_optimized/optimus_gripper/` | The hand's printable parts (`*.stl`) |
| `tools/circuit/` | The circuit pages and the board data the 3D model reads (`board_dot.json`) |
| `stm32h7/`, `esp32cam/`, `espnow-dongle/` | Firmware for the three boards |
| `studio/` | PeraBots Studio, the Mac app for watching the robot |
| `sim/` | The simulator (fake robot on your Mac) |

**What to print:** every `*.stl` in `cad/chassis_optimized/` (for Option 1, skip the `option2_*` ones) and
every `*.stl` in `cad/chassis_optimized/optimus_gripper/`. The files are already turned the right way for
printing (the top cover is saved roof-down on purpose), so just drop them on the bed.

##### 3. I changed the 3D design: rebuild everything

Run these in this order (each one uses what the one before made). It takes about 5 minutes in total.

```fish
cd ~/projects/perabots/cad/chassis_optimized
cadpy make_optimized.py          # the printable parts (base, deck, masts, camera, top cover...)  ~1 min
cadpy make_optimus_gripper.py    # the hand's parts + the hand's own checks                       ~1 min
cadpy make_option2_cam.py        # Option 2 parts (only if you use Option 2)                       ~1 min
cd ../chassis
cadpy make_viewer.py             # rebuild the 3D viewer page                                      ~2 min
```

Then check nothing hits anything (next section).

##### 4. Checks: is it still OK?

| Want to know... | Run (from the folder shown) | Takes | Good result |
|---|---|---|---|
| Does any part hit another? (Option 1, every screw too) | `cd cad/chassis` then `cadpy check_collisions.py --fasteners` | ~2 min | `ALL CLEAR (0 collisions)` |
| Same for Option 2 (whole lift range, every camera angle) | `cd cad/chassis_optimized` then `cadpy run_option2_audit.py` | ~20 min | every line says `0 colliding pairs` |
| Does the camera fit and what does it see? | `cd cad/chassis` then `cadpy make_camera.py` | ~1 min | `camera fit check ... OK` |
| How heavy is the robot, will it tip? | `cd cad/chassis` then `cadpy analyze_mass.py` (add `--no-cover` or `--plot`) | ~2 min | "Max payload before forward tip" bigger than your block |
| Option 1 vs Option 2 side by side | `cd cad/chassis_optimized` then `cadpy compare_options.py` | ~15 min | a table |
| Are the printed parts strong enough? (full report) | `cd cad/chassis_optimized` then `cadpy run_fea_validation.py` | ~1 min | writes `FEA_VALIDATION_REPORT.md` |
| Is the top cover strong enough? | `cd cad/chassis_optimized` then `cadpy run_cover_fea.py opt` | ~8 min | `FoS` 2 or more |
| Does the hand droop when lifting (one-sided drive)? | `cd cad/chassis_optimized` then `cadpy run_lift_drive_fea.py` | ~1 min | small droop, `FoS` 2 or more |

Tip: "FoS" means *factor of safety*. 2 means the part could take twice the load before breaking. Below 2, make it stronger.

##### 5. I changed the circuit

1. Edit the board in `tools/circuit/perfboard.html` (open it to see if its own check is green).
2. Send the board to the 3D model:
   ```fish
   node tools/circuit/export_board.js
   ```
   (it refuses to export if the board has a short or an open)
3. Rebuild the 3D parts and the viewer (section 3).
4. Added a new page? Give it the page bar too:
   ```fish
   cd tools/circuit; python3 add_nav.py index.html schematic.html perfboard.html shopping.html
   ```

##### 6. Firmware (the boards)

| Do this | Command |
|---|---|
| Build the STM32 code | `xmake build stm32h7` |
| Build the camera code | `xmake build esp32cam` |
| Build the dongle code | `xmake build espnow_dongle` |
| Flash the STM32 with the ST-Link cable | `xmake flash stm32h7` |
| Flash the camera with its USB board | `xmake flash -p /dev/cu.usbserial-110 esp32cam` |
| Flash the dongle | `xmake flash dongle -p /dev/cu.usbserial-5` |
| Update the STM32 **without a cable** | `xmake ota stm32` |
| Update the camera **without a cable** | `xmake ota esp` |
| Open PeraBots Studio | `xmake studio` |

Not sure of the USB port name? Run `ls /dev/cu.*` with the board plugged in, and again unplugged: the one that disappears is it.

##### 7. Simulator (test without the robot)

| Do this | Command |
|---|---|
| Normal run with faults thrown at it | `xmake sim` |
| Test wireless updates | `xmake sim -- --scenario ota` |
| Long one-hour run | `xmake sim -- --duration 3600` |
| Watch it live in Studio | `xmake sim -- --studio --scenario clean` |
| Everything (about 21 min) | `python3 sim/suite.py` |

**Real physics (MuJoCo).** Add `--physics` and the STM32's wheels, encoders, gyro, distance sensors and line sensor
come from a physics engine instead of the simple motion model: real mass and inertia from the 3D model, tyre grip
and slip, tipping, bumping into things.

| Do this | Command |
|---|---|
| Same tests, physics on, endless flat floor | `xmake sim -- --scenario clean --physics` |
| Physics in the real arena (scenes: `start`, `line`, `maze`, `piece`, `open`) | `xmake sim -- --scenario clean --physics open` |
| Check physics against the simple model (same motor pin commands into both) | `SIM_PHYS=1 SIM_PHYS_MODEL=sim/physics/perabots_visual_flat.xml SIM_PHYS_POSE=0,0,90 sim/bin/phys_check` |
| Changed the 3D design? Rebuild the physics robot (Option 2) | `cd cad/chassis` then `cadpy ../../sim/physics/make_world.py` (arena) and `cadpy ../../sim/physics/export_visual_robot.py` (robot) |

How it matches the hardware: the firmware's motor pins (STBY, IN1/IN2, PWM duty) go through one decoder into both
models, encoders count 1400 per wheel turn, forward positive, right motor 4 % weaker, true wheel 43.8 mm. Straight
driving matches the simple model to within 1 % (speed, ticks, 80 ms response, distance); turns differ a few % because
physics includes real tyre and inertia effects.

**Teaching the robot to drive (motion tuning).** The robot's driving brain is one file,
`stm32h7/app/control/motion_ctrl.hpp`, used by both the firmware and the trainer. It has two versions you can switch
between: **PID** (simple: push harder the further off you are, plus a motor model that predicts the power needed) and
**LQR** (maths picks the best push from a model of the robot; for the line it also has a Kalman filter that guesses how
sharply the line curves). Nobody tunes the numbers by hand. The computer tries thousands of variations on randomised
worlds (heavier robot, slippery floor, weak motor, flat battery, noisy sensors, ...) and keeps what works everywhere.

| I want to... | Command |
|---|---|
| Build the trainer | `xmake build -P sim motion_bench` |
| Train the PID version (~45 min) | `uv run --with cma --with numpy python sim/train/tune.py pid` |
| Train the LQR version (~45 min) | `uv run --with cma --with numpy python sim/train/tune.py lqr` |
| Score everything on 1000 new scenarios, write the firmware numbers | `uv run --with cma --with numpy python sim/train/tune.py compare` |
| Watch a trained run in 3D | `uv run --python 3.12 --with mujoco mjpython sim/physics/preview_3d.py --demo lqr --task grid --seed 3` |
| Same, saved as a video | `uv run --python 3.12 --with mujoco python sim/physics/preview_3d.py --demo lqr --task curve --video demo.mp4` |

`--task` is `drive` (move, turn, reverse, turn), `curve` (curvy line), `grid` (line with 90° corners, like the
arena) or `turn` (turning in a maze cell; add `--naive` to see the old plain spin scrape a dead end's wall); every
`--seed` is a different random world. About a third of the worlds have a 40 g block in the jaws.

**On the real robot** the trained numbers are already in the firmware (`stm32h7/app/control/motion_tuned.hpp`, the
PID set: it beat LQR and the hand-tuned sets on 1000 unseen worlds). Send these letters from Studio's console like
`w`/`x`: **`T`** test drive (500 mm, turn left, back 300 mm, turn right), **`F`** follow the line, **`R`** safe
180° turn; any of `w s a d x` hands back to manual. While it runs, every 10 ms goes to the SD card as `#MOT` lines
(duties, encoder ticks, gyro, speeds, line offset, heading): that is what calibrating the simulator to the real
robot uses. Try it in the simulator first: the real firmware on MuJoCo physics answers the same letters.

Why the maze turn is special: the jaws reach 135 mm ahead of the wheels, so a spin sweeps a 257 mm circle, wider
than a maze cell (238 mm). 90° turns are still fine (the jaws only sweep towards the open exit), but a 180° turn in a
dead end would scrape the side wall. So the robot reverses out, keeping centred between the walls with its side ToF,
until the jaws are past the wall ends, then turns (`plan_spin` in `motion_ctrl.hpp`). Results land in `sim/train/out/` and the tuned numbers go into
`stm32h7/app/control/motion_tuned.hpp` for the firmware.

Sensor order the physics assumes (wire the robot the same way): ToF1 front, ToF2 front-left 45°, ToF3 front-right 45°,
ToF4 left 70°, ToF5 right 70°, ToF6 left, ToF7 right, ToF8 back. Line sensor D1 is on the robot's **left**, D8 on its right.

Each run saves its logs in `sim/out/<date_time>/`. They pile up (about 2 MB each); delete old ones when you
don't need them: `rm -rf sim/out/20261205_*` (that example removes every run from 5 Dec).

##### 7b. What we found (simulation results, 6–7 Dec)

**KATI, Design 4 "Pocket", is the robot** from 8 Dec (108 mm wide, track 89 mm, turning circle 190 mm). Design 3 is retired:
the firmware (`PB_DESIGN` 4 by default), `sim/bin/stm32_sim` and every sim script use Design 4. Trial 1 results below were
measured on Design 3 (6–7 Dec), running our real
firmware in the simulator (`sim/physics/stall_report.py`, page: `sim/out/stalls/index.html`):

| Trial 1, Red A → Red B | Time | Stalls | Contacts | Ends from the Red B centre |
|---|---|---|---|---|
| before the planning fixes (`f03ca97`) | failed at 83 s | 7 | – | – |
| stop at each corner, spin, go | ~41 s | 0 (3 runs) | 0 | ~12 mm |
| **smooth driving (now)** | **~29 s** | **0 (3 runs)** | **0** | **~15 mm** |

- **Smooth driving:** the route is one continuous drive. It curves through a corner when the robot's whole outline
  fits through the curve on the map with 18 mm to spare; otherwise it stops and spins there as before. Speed is up
  to 240 mm/s on straights, slower in curves and for anything AHEAD (a cube beside the lane is passed on purpose).
- **Travel pose = the team's "safe stand"** (arm down, jaws wide open): the stowed arm hid 28 % of the camera's
  forward view and 55 % of its floor view; arm down hides 4 % / 23 %. Same turning circle, all 8 ToF clear.
- **The 3D model moves now:** arm, jaws, camera pan and tilt follow the servo pulses the firmware writes (TIM2/TIM3),
  and the simulated camera is blocked by the robot's own arm like the real one.
- **Bugs fixed:** the wheel-speed estimate read 0 whenever the main loop fell behind (the brake guard thought the
  robot was standing still); the planner's search budget was shared between its 18 / 12 / 6 mm margins (in a tight
  spot the smaller margins were never tried); simulated camera hits were stamped as permanent obstacles (phantoms
  sealed the lane to Red B); the brake guard stopped for readings the map already explained (stop / re-plan loop).
- **Still to do:** the maze (Trial 2) and Trial 3 end to end with our firmware; calibration on the real robot.

**We build Option 2 "Mars Rover".** Both designs were trained the same way and tested on the same 1000 random
worlds (about a third of them carrying a 40 g block in the jaws):

| | Option 2 (Mars Rover) | Option 1 (side lift arm) |
|---|---|---|
| Score (lower = better) | **174** | 3960 (23x worse) |
| Tipped over | **0 of 1000** | 174 of 1000 |
| Drive tests finished / accuracy | 100 % / 16 mm | 80 % / 112 mm |
| Line following | 2.0 mm off, 99 % finished | 2.5 mm off, 89 % finished |

Why: with a block in the jaws Option 1's centre of gravity moves in front of the wheel axle, so every brake or
reverse tips its nose down. Option 2 weighs 461 g with its centre of gravity 20 mm behind the axle (x -12 mm,
z 66 mm), so it stays planted. Option 1's simulator models and its tab in the 3D viewer are removed; its CAD files
stay in `cad/chassis` because Option 2 is built from the same parts.

**Trained controller vs hand-tuned** (Option 2, 1000 unseen worlds):

| | Score | Drive error | Line error | Time per line track | Tipped |
|---|---|---|---|---|---|
| Hand-tuned PID | 237 | 12.5 mm | 3.3 mm | 15.6 s | 0 |
| **Trained PID (in the firmware)** | **174** | 13.9 mm | **2.0 mm** | **12.2 s** | 0 |
| Trained LQR | 184 | 15.5 mm | 2.1 mm | 12.3 s | 0 |

The simple PID won once trained, so the firmware uses it. Most of the remaining drive error is the gyro being off
by up to 2 % in the random worlds: calibrating on the real robot removes that.

**Maze turns.** Option 2 is 158 mm wide and 202 mm long; its jaws reach 135 mm in front of the wheels, so spinning
on the spot sweeps a 257 mm circle, wider than a maze corridor (238 mm). 90° turns are still safe (the jaws only
sweep towards the open exit). 180° turns in a dead end scraped the wall in every test, so the robot now reverses
out, centred between the walls with its side ToF, until the jaws are past the wall ends, then turns. Result over 400
random maze turns: **0 wall touches**, 0 tips, 1.1° heading error. The arm can't fix this itself: it lifts straight
up (53 mm) but can't pull back, and even raised the jaws stay below the 100 mm walls.

**Bugs the simulator caught before the real robot did:**
- the physics gyro read only 71 % of the real turn rate (MuJoCo was asked for the tilted inertia frame); fixed in
  the trainer and in `stm32_sim`
- at top speed both motors ran flat out and steering had nothing left (the heading drifted 11° when reversing):
  the controller now gives up speed, never steering
- a move counted as done before the robot reached its target; it now waits until it is within 4 mm / 1°

**Not done yet:** the mission logic (Trial 1 obstacle field, Trial 2 maze, Trial 3 line + piece), so the full run
cannot be watched yet; the servo driver; calibration on the real robot (send `T` and `F`, give us the SD card);
the camera is not used for driving yet (idea: pan-scan at junctions to spot dead ends and tiles from far away).

##### 8. Before the competition (12 Dec)

Wireless must be **off**. Set `#define ENABLE_ESPNOW 0` in `esp32cam/src/camera_app.cpp`, then flash the
camera once with the cable: `xmake flash -p /dev/cu.usbserial-110 esp32cam`. Details further down.

##### 9. GitHub

The GitHub repo is `https://github.com/IIG2003/pera_bot_codes`. Use the **`main`** branch: it has everything.
(`firmware` is the same work under its old name; `stm32-ir-bringup` is the early IR-sensor work, already inside `main`.)
Inside the repo: `chassis/` and `chassis_optimized/` are the 3D scripts, and `firmware/` is a copy of this whole folder.
To keep your own copy for pushing:

```fish
git clone -b main https://github.com/IIG2003/pera_bot_codes.git ~/projects/pera_bot_codes
```

##### 10. Keeping the folder tidy

```fish
find . -name __pycache__ -type d -prune -exec rm -rf {} +     # Python's leftovers, safe to delete any time
```

Build folders (`*/build/`) are safe to delete too, they come back on the next build (it just takes longer once).

---

#### System Architecture

```text
┌──────────────────────────────────────────────────────────────────────────────┐
│                          ROBOT (100% Autonomous)                             │
│                                                                              │
│  ┌────────────────────────────────────┐    USART2 (115200)    ┌───────────┐ │
│  │       STM32H743VIT6 (480 MHz)      │◄── PD6 RX ← IO13 TX ──┤ ESP32-CAM │ │
│  │  • 8× VL53L0X ToF (I2C1 + XSHUT)   │─── PD5 TX → IO14 RX ─►│  OV3660   │ │
│  │  • QTR-8RC Line Array (DWT µs)     │       GND ↔ GND       │  4MB PSRAM│ │
│  │  • TB6612FNG + 2× N20 Encoders     │                       │  Int HSV  │ │
│  │  • Gripper Servos + Mission Brain  │                       │  CV <2ms  │ │
│  │  • Dual-Bank Flash OTA + IWDG1 2s  │                       └─────┬─────┘ │
│  └────────────────────────────────────┘                             │       │
└─────────────────────────────────────────────────────────────────────┼───────┘
                                                                      │
                                      AES-128-CCMP ESP-NOW (12 Mbps)  │  (Bench Only —
                                      MAC-free 8-byte pairing token   │   OFF on Comp Day)
                                                                      ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│                       MAC BENCH STATION (macOS)                             │
│                                                                             │
│  ┌───────────────────────┐   USB 921600   ┌──────────────────────────────┐  │
│  │ ESP32-WROOM-32U Dongle│◄──────────────►│ PeraBots Studio (raylib 6.0) │  │
│  │ (CP2102 + U.FL Ant.)  │                │ • Live CV Video + Overlays   │  │
│  └───────────────────────┘                │ • 8× ToF + QTR-8RC Telemetry │  │
│                                           │ • Interactive Console        │  │
│  Optional: ST-Link V2 (OpenOCD TCL) ─────►│ • Wireless OTA (ota_flash.py)│  │
│  Optional: ESP32-CAM-MB (CH340 115200) ──►└──────────────────────────────┘  │
└─────────────────────────────────────────────────────────────────────────────┘
```

---

#### Repository Layout

| Directory / File | Description |
| :--- | :--- |
| `xmake.lua` | Unified workspace build, flash, wireless OTA, and Studio launcher |
| `common/espnow_protocol.hpp` | Shared AES-128 `PMK`/`LMK`, 8-byte pairing token, packet IDs, OTA codes, CRC-32 |
| `stm32h7/` | **STM32H743VIT6** master firmware (CMake + Ninja + C++23 modules) |
| `stm32h7/app/app_main.cpp` | Main real-time loop, `$IR`/`$TOF` streaming, `IWDG1` 2.0 s hardware watchdog |
| `stm32h7/app/drivers/vl53l0x.cppm` | `8× VL53L0X` full ST bring-up (ref-SPAD map, tuning, 33 ms timing budget, VHV/Phase cal), range-status validation, stale detection, self-healing per-sensor + I2C bus recovery |
| `stm32h7/app/drivers/qtr8rc.cppm` | `QTR-8RC` reflectance array driver (`DWT->CYCCNT` wrap-safe microsecond timing) |
| `stm32h7/app/drivers/vision_uart.cppm` | `USART2` (`PD5/PD6`) link for `$PB` vision, wireless commands, and binary OTA |
| `stm32h7/app/drivers/sdlog.cppm` + `sd/sd_disk.c` | microSD run logger on the DevEBox slot (SDMMC1 4-bit, FatFs): 10 Hz CSV telemetry + events + boot reset cause, `LOGnnnnn.CSV`, never blocks the control loop |
| `stm32h7/app/drivers/ota_flash.cppm` | Dual-bank OTA receiver (stages to Bank 2 `0x08100000`, copies from DTCMRAM) |
| `esp32cam/` | **AI-Thinker ESP32-CAM (`OV3660`)** modular C++ firmware |
| `esp32cam/src/vision_cv.{hpp,cpp}` | Pure-integer HSV (`< 2 ms/frame`), chroma floor, bounded BFS, 3-row maze tracker |
| `esp32cam/src/espnow_ota.{hpp,cpp}` | AES-128 ESP-NOW MAC-ACK paced video streamer + dual-chip OTA relay |
| `esp32cam/src/camera_app.cpp` | Dual-core FreeRTOS camera pipeline, `OV3660` DMA stall self-heal, `Serial2` bridge |
| `espnow-dongle/src/dongle_app.cpp` | **ESP32-WROOM-32U** wireless USB bridge (`921600` baud, idle-only pairing beacons) |
| `studio/` | **PeraBots Studio** native macOS GUI (C++23 modules + `raylib 6.0` + ImageIO + `kqueue`) |
| `ota_flash.py` | Zero-dependency Python 3 wireless dual-chip OTA flasher (`stm32` / `esp`) |
| `pcb/` | KiCad 10 carrier PCB design & 3D viewers |
| `cad/chassis/` | 3D robot scripts (manifold3d): chassis, deck, lift, camera, top cover, layouts, collision and mass checks |
| `cad/chassis_optimized/` | Printable STLs, topology-optimized parts, Optimus Hand, Option 2 (Mars Rover), FEA, 3D viewer (`robot_assembly.html`) |
| `tools/circuit/` | Wiring map, schematic, dot-board layout, shopping list, `board_dot.json` for the CAD |
| `sim/` | Software-in-the-loop simulator (`sim/out/` keeps each run's logs) |
| `docs/` | Official PeraBots 2026 Rulebook (`UNIVERSITY_CATEGORY_FINAL_ROUND_RULEBOOK.pdf`) |

---

#### Quick Start (`xmake` Commands — `fish` shell)

Run all commands from the workspace root `~/projects/perabots`:

##### Build
```fish
cd ~/projects/perabots

xmake build stm32h7         # Build STM32H743 firmware (CMake + Ninja, ~0.3 s)
xmake build esp32cam        # Build ESP32-CAM firmware (arduino-cli)
xmake build espnow_dongle   # Build ESP32U wireless dongle firmware
```

##### Wired Flash
```fish
cd ~/projects/perabots

xmake flash stm32h7                             # Flash STM32H743 via ST-Link V2 (OpenOCD)
xmake flash -p /dev/cu.usbserial-110 esp32cam    # Flash ESP32-CAM via USB-MB (CH340)
xmake flash dongle   -p /dev/cu.usbserial-5     # Flash ESP32U dongle (CP2102)
```

##### Wireless Dual-Chip OTA (over AES-128 ESP-NOW)
Close PeraBots Studio first so the ESP32U dongle port is free:
```fish
cd ~/projects/perabots

xmake ota stm32             # Build & wirelessly OTA-flash STM32H743 (via ESP32-CAM -> Bank 2)
xmake ota esp               # Build & wirelessly OTA-flash ESP32-CAM
```

##### Launch PeraBots Studio
```fish
cd ~/projects/perabots; and xmake studio
```
*(Or from inside `studio/`: `xmake run -P .` — always pass `-P .` inside `studio/` so `xmake` does not walk up to the root `xmake.lua`.)*

---

#### Locked Hardware Pinout (`DevEBox STM32H743VIT6`)

> **Schematic:** open `tools/circuit/schematic.html` in a browser. It's a full KiCad-style schematic sheet: every part as a symbol with pin numbers, net labels and power flags, plus a title block. You can pan and zoom, click or search any net to trace it, and get a netlist, a BOM and the J2/J3 pin table. Save SVG and Print are on the toolbar. Its data list (`MCU_L`, `MCU_R`, `SYMS`) is at the top of the file.
>
> **Dot board layout:** open `tools/circuit/perfboard.html`. It is the controller board built on a 7 × 9 cm green double-sided prototype board (24 × 30 holes), drawn to scale with every hole addressed (A1…X30). The top view shows the DevEBox sockets and headers. The bottom view (mirrored) shows the tinned rails, solder bridges and insulated jumpers, plus an X-ray view. It has a 75-step build checklist, and an electrical check (shorts / opens against the schematic nets) that runs on load.
>
> **Board data for CAD:** `node tools/circuit/export_board.js` writes `board_dot.json` / `board_strip.json` from the layout page. It refuses to export a board that fails its short/open check. The robot's 3D model (`chassis/layouts.py`, layout C) builds its controller board hole for hole from `board_dot.json`, so the 3D model and the build sheet are always the same board.
>
> **Wiring map UI:** open `tools/circuit/index.html` in a browser. It shows both headers (J2 / J3) pin by pin, coloured by module. Click a module to see its wiring and tick each wire as you connect it. You can also light up free pins by capability (ADC / PWM / UART / SPI), plan a new module (pin conflicts are flagged) and copy the pin table as Markdown or JSON. When you change a pin in firmware, update the `MODS` list at the top of that file too.

##### Sensors & Comms (Wired & Verified)

| Subsystem | Signal | STM32H743 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **QTR-8RC Line Array** | `D1 – D8` | `PC0, PC2, PA0, PA2, PA4, PA6, PC4, PB0` | Requires **`5 V`** on `VCC` |
| **QTR-8RC IR Emitters** | `IR` | `PE6` | Software toggleable (`ir on/off`) |
| **8× VL53L0X ToF** | `SCL / SDA` | `PB8 / PB9` (`I2C1`) | Unique addresses `0x30 – 0x37` |
| **8× VL53L0X XSHUT** | `T1 – T8` | `PB2, PE8, PE10, PE12, PE14, PB10, PB12, PB14` | Open-drain sequencing |
| **ESP32-CAM UART2** | `RX ← TX` | `PD6` ← ESP32 `IO13` | `115200` baud: `$PB`, commands, OTA |
| **ESP32-CAM UART2** | `TX → RX` | `PD5` → ESP32 `IO14` | `115200` baud: `$IR`, `$TOF`, OTA ACKs |
| **ESP32-CAM Ground** | `GND` | `GND` ↔ ESP32 `GND` | Mandatory common ground |
| **User UI** | `K1` / `K2` / `D2` | `PE3` (Cal) / `PC5` (Start) / `PA1` (LED) | `K1` triggers 2-min arena calibration |
| **RGB status LED (KY-016)** | `R` / `G` / `B` | `PE7` / `PB1` / `PA7` (J3-21 / 23 / 27) | Plugs upright into **JLED** (H26–K26) on the dot board. Red blink = fault (SD error, or a ToF that was found went offline). Green = run started (OLED menu START). Green flash = idle. Blue is added while the camera link is up. At 3.3 V the G/B dies are dim through the module's 150 Ω (swap them for ~22 Ω for full brightness). |

##### Drive Train (`stm32h7/app/drivers/motor.cppm`) — all on header **J2**, one block

Plug-friendly: one `2 × 5` block (J2 pins 7–16) + one pair (J2 pins 19–20); `3.3 V` / `GND` on J2 pins 3–6 of the same header.

| J2 pin | STM32 | Signal | | J2 pin | STM32 | Signal |
| :---: | :--- | :--- | --- | :---: | :--- | :--- |
| 3 / 4 | `3.3 V` | TB6612 `VCC`, encoder `VCC` (black) | | 5 / 6 | `GND` | TB6612 `GND`, encoder `GND` (blue) |
| 8 | `PD8` | `AIN1` | | 7 | `PD9` | `AIN2` |
| 10 | `PD10` | `BIN1` | | 9 | `PD11` | `BIN2` |
| 12 | `PD12` | `STBY` | | 11 | `PD13` | *(spare)* |
| 14 | `PD14` | **`PWMA`** (`TIM4_CH3`, 20 kHz) | | 13 | `PD15` | **`PWMB`** (`TIM4_CH4`) |
| 16 | `PC6` | **Left encoder `C1`** (`TIM8_CH1`) | | 15 | `PC7` | **Left encoder `C2`** (`TIM8_CH2`) |
| 18 / 17 | `PC8` / `PC9` | ⛔ on-board microSD — **leave free** | | | | |
| 20 | `PA8` | **Right encoder `C1`** (`TIM1_CH1`) | | 19 | `PA9` | **Right encoder `C2`** (`TIM1_CH2`) |

- Hardware quadrature encoders (x4: `1400` ticks/rev on a 50:1 N20), motor output in a **1 kHz TIM6 interrupt** (immune to SD / I2C stalls), slew-limited PWM (no current spikes), **fail-safe stop after 1 s without commands**, motors stopped before any OTA.
- Commands: `$MOT,<w|s|a|d|x|k|r>` / `$SPD,<0-255>` on USART2 (Studio → `!MOT,…` → camera relay), or ST-Link (`g_mot_cmd`, `g_mot_speed_req`). Telemetry `$ENC,ms,leftTicks,rightTicks,leftPWM,rightPWM,base` at 20 Hz.
- TB6612 `STBY`: add a `10 kΩ` pull-down so the driver stays off while the STM32 resets / is flashed.
- Gripper servos (later): `PB4 / PB5` (`TIM3_CH1/CH2`, J2 pins 38 / 37).

##### MPU-6050 Gyro (`GY-521`) — heading for odometry (`mpu6050.cppm`, `odometry.cppm`)

| GY-521 pin | STM32 | Header | Notes |
| :--- | :--- | :--- | :--- |
| `VCC` | `3.3 V` | J2 pin 3 / 4 | (module has its own regulator; 3.3 V is fine) |
| `GND` | `GND` | J2 pin 5 / 6 | |
| `SCL` | `PB6` (`I2C4`) | **J2 pin 40** | Own bus, next to the ToF bus (`PB8/PB9` on J2 42 / 41) |
| `SDA` | `PB7` (`I2C4`) | **J2 pin 39** | |
| `AD0` | `GND` / open | — | Address `0x68` |
| `XDA` / `XCL` / `INT` | — | — | Not used |

- Gyro Z at 200 Hz into the chip's FIFO (no samples lost when the main loop stalls); ±500 °/s; bias calibrated at boot (**keep the robot still for the first second**) and re-tracked whenever stopped.
- On-robot odometry: encoders for distance + gyro for heading (falls back to encoder heading if the gyro fails). Pose in `$ENC` telemetry, ST-Link (`g_pose_x_mm`, `g_pose_y_mm`, `g_heading_cdeg`, `g_gyro_ok`) and the SD log; Studio's motor panel draws the robot's own path (green) next to the encoder-only path (purple).
- Mount the module flat, near the axle centre; calibrate wheel diameter (drive 1 m) and wheelbase (spin 360°) in the motor panel.

**Spare IMU (GY-9250 / MPU-9250 / MPU-6500):** the same firmware accepts it (`WHO_AM_I` 0x70 / 0x71 / 0x73, 512-byte FIFO
handled). Same 4 wires (3V3, GND, SCL → PB6, SDA → PB7), plus: **NCS → 3V3** (low selects SPI), **AD0 → GND** (0x68),
**FSYNC → GND**; EDA / ECL / INT stay open. Why the MPU-6050 stays the main part: lower gyro noise (~0.005 vs ~0.01 °/s/√Hz),
a 1 KB FIFO (survives a 2.5 s loop pause instead of 1.3 s) and simpler wiring; the newer chip's better bias / temperature
stability doesn't matter here (bias calibrated at every power-up and re-tracked whenever the robot stops), and its
magnetometer is useless next to the motors. Check either one: the SD log shows `gyro ok who=0x68` (or 0x70/71/73).

##### Diagnostic OLED (0.96" SSD1306 128x64, I2C, yellow/blue) — `oled.cppm`, `i2c4_bus.cppm`

Shares the aux bus with the MPU-6050 (wire both in parallel; the OLED is `0x3C`, the gyro `0x68`). The aux bus runs at 400 kHz.

| OLED pin | STM32 | Header | Notes |
| :--- | :--- | :--- | :--- |
| `VCC` | `3.3 V` | J2 pin 3 / 4 | 3.3–5 V module; use 3.3 V so the I2C pull-ups go to 3.3 V |
| `GND` | `GND` | J2 pin 5 / 6 | |
| `SCL` | `PB6` (`I2C4`) | **J2 pin 40** | Same pins as the GY-521 |
| `SDA` | `PB7` (`I2C4`) | **J2 pin 39** | |

- Works standalone: you don't need the ESP32-CAM, Studio or the gyro. Plug it in at any time; the STM32 probes for it every 2 s. Unplugging or a brownout recovers on its own, because the config and the full frame are re-sent every 5 s.
- Never stalls the control loop: it redraws into RAM at 5 Hz and sends at most one changed 64-byte chunk (~1.7 ms) per loop pass.
- Yellow band: page name, uptime, page n/5, then `C:` camera link (`ok` means vision packets arrived in the last 1.5 s), `S:` SD (`LOG`/`ERR`/`PAU`/`---`), `G:` gyro (`ok`/`cal`/`--`), `T` ToF sensors online.
- Pages: **SYSTEM** (reset cause, with `ALERT` after an IWDG/brownout reset; loop Hz and worst pass; UART rx/drops; SD file/size/errors; OLED/ToF bus errors), **LINE** (8 QTR bars plus the line-position marker), **TOF** (8 distances in mm), **DRIVE** (encoders, PWM, fail-safe count, x/y, heading gyro vs encoder), **VISION** (object colour/dx/distance, path type, line error, packet age).
- Pages rotate every 4 s until you press a key.

##### Menu joystick (5-way module `MD1073`: UP / DWN / LFT / RHT / MID + SET + RST) — `joystick.cppm`

All 7 keys plug into **one row of header J3** (odd pins 7–19), in the same order as the module's header. COM goes to GND, and the STM32's internal pull-ups do the rest (no resistors, no 5 V).

| Module pin | COM | UP | DWN | LFT | RHT | MID | SET | RST |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| STM32 | GND | `PB15` | `PB13` | `PB11` | `PE15` | `PE13` | `PE11` | `PE9` |
| J3 pin | **3** (or 4) | **7** | **9** | **11** | **13** | **15** | **17** | **19** |

| Key | Pages showing | Action menu open |
| :--- | :--- | :--- |
| `LFT` / `RHT` | previous / next page | `LFT` = close menu |
| `MID` | open this page's actions | run the selected action (risky ones: press `MID` twice) |
| `UP` / `DWN` | — | move the selection (hold to repeat) |
| `SET` | screen off (sleep) | screen off |
| `RST` | hold 1 s = **STOP motors** (works any time, even with the screen off) | close menu |
| `K2` (on the board) | next page | — |

- Page actions:
  - **SYSTEM:** auto-sleep on/off, auto-rotate on/off, reboot STM32 (confirm).
  - **LINE:** IR emitters on/off, calibrate (sweep the robot for 5 s).
  - **TOF:** rescan the sensors.
  - **DRIVE:** STOP, speed +20 / -20, reset odometry (confirm).
- Every action is written to the SD log (`#EVT ... ui ...`) and shows a short confirmation on the bottom row.
- **Screen sleep:** the display turns off after 2 minutes without a key press (SSD1306 display-off: dark, microamps, picture kept). Any key or `K2` wakes it, and the waking press does nothing else. While it's asleep, no drawing and no I2C traffic.
- `RST` on this module is an ordinary key, not a reset. Don't wire it to `NRST`.
- Module unplugged: every key reads as released and the robot runs normally.
- ST-Link globals: `g_joy_keys` (keys held), `g_oled_page`, `g_oled_on`, `g_oled_menu`; `g_oled_page_req = 0..4` picks a page (and wakes the screen).
- The new ST-Link globals `g_loop_hz` and `g_loop_max_us` show main-loop health.

> **CRITICAL — `GA12-N20` (`RB0267`) Encoder Wiring:**  
> On `RB0267` modules, **Black = `VCC (3.3 V)`** and **Blue = `GND`** (reversed from standard color conventions!). Green = `C1`, Yellow = `C2`, White = `M1+`, Red = `M2-`.

##### Power Distribution Notes
- **ESP32-CAM requires a solid `≥ 4.8 V` supply** capable of `≥ 500 mA` peaks (`AMS1117-3.3` drops `1.1–1.2 V`; anything around `4.1–4.4 V` causes brownout resets during Wi-Fi/ESP-NOW TX bursts).
- On the robot battery, feed ESP32-CAM from a dedicated **`5 V 3 A` buck converter** with a **`470 µF` electrolytic capacitor** directly across the ESP32-CAM `5V`–`GND` pins and short, thick power wires.
- Always share **common `GND`** between the STM32H743 and ESP32-CAM so `USART2` (`PD5/PD6 ↔ IO14/IO13`) has a clean signal reference.

---

#### PeraBots Studio Guide

##### Top Status Pills (3 Independent Links)
- **Wi-Fi `ESP-NOW`** (Left card):
  - **Green `ESP-NOW`**: ESP32U dongle paired & streaming live video.
  - **Amber `DONGLE`**: Dongle connected on USB (`921600` baud), waiting for ESP32-CAM to pair.
  - **Red `REPLUG!`**: macOS USB driver error — unplug & replug the dongle.
  - **Gray**: No dongle plugged in.
- **USB `CAM USB`** (Left card):
  - **Green `CAM USB`**: ESP32-CAM connected directly via USB-MB (`115200` baud) & streaming.
- **STM32 Link** (Right card):
  - **Green `ST-LINK`**: Live SWD telemetry via OpenOCD TCL.
  - **Cyan `ESP-NOW`**: Live wireless `8× VL53L0X` + `QTR-8RC` telemetry relayed through ESP32-CAM.
  - **Gray `ST-LINK`**: Waiting for ST-Link or wireless telemetry.

##### Shortcuts & Console Commands
Press `/` to focus the searchable command bar (`Tab` to autocomplete, `Enter` to run, `Esc` to exit):
- **Dropdowns:** Link (`ESP-NOW` default / `CAM USB`, top bar — the only way the link changes; no auto-detection), Resolution and Flash level (bottom row).
- **Single-key shortcuts:** `F` Flash OFF/LOW toggle (FULL only via the Flash dropdown / `flash high`) · `W` WB Cal · `I` IR toggle · `R` / `1` / `2` / `3` Resolution (`160×120`, `240×240`, `320×240`)
- **Drive train panel (`M` / `motor`):** W/A/S/D drive, speed slider, odometry path map, velocity / distance plots (port of the old `motor_ui.py`).
- **Console commands:** `motor`, `sd` (microSD logger status via ST-Link), `help`, `tof`, `tof scan`, `qtr`, `ir on`, `ir off`, `ir toggle`, `wb`, `cal`, `flash`, `flash off`, `flash low`, `flash high`, `res 160`, `res 240`, `res 320`, `mode espnow`, `mode usb`, `diag`, `clear`

---

#### Pre-Competition Lockdown (Mandatory before 12 Dec 2026)

Competition rules require **100% autonomous operation with zero wireless communication**. Before official runs:

1. In `esp32cam/src/camera_app.cpp`, set:
   ```cpp
   #define ENABLE_ESPNOW 0
   ```
2. Reflash ESP32-CAM once:
   ```fish
   cd ~/projects/perabots; and xmake flash -p /dev/cu.usbserial-110 esp32cam
   ```
   This completely disables Wi-Fi and ESP-NOW at compile time while keeping all `OV3660` classical CV and `USART2` (`$PB`) communication to the STM32H743 running at full speed.

---

#### Troubleshooting

- **ESP32U dongle shows `paired=0 acks=0 rx=0`:**
  1. Verify the **external black Wi-Fi antenna** is snapped onto the gold U.FL connector on the `ESP32-WROOM-32U` (it has no PCB antenna).
  2. Verify the ESP32-CAM `5V` pin does not dip below `4.6 V` during Wi-Fi TX bursts (test on a clean `5.0 V` USB charger/power bank first; add a `470 µF` cap on battery).
  3. Confirm `IO0` on ESP32-CAM is **not** pulled to `GND`.
- **macOS stale `/dev/cu.usbserial-0001` ghost node:**  
  If a USB dongle is unplugged while open, macOS may leave a stale `-0001` node and create a new `-5` / `-10` node on replug. PeraBots Studio automatically scans all `/dev/cu.*` ports and skips dead ghost nodes.
- **STM32 `IWDG1` watchdog:**  
  `app_main.cpp` starts `IWDG1` (`0xCCCC` first per RM0433) with a `2.0 s` timeout and feeds it in both the main loop and DTCMRAM OTA copy routine.

---

#### Software-in-the-Loop Simulator (`sim/`)

Runs the **real, unmodified firmware of all three boards** — ESP32-CAM, ESP32U dongle and the STM32H743 app
(C++23 modules) — as macOS processes wired through virtual links, under the boards' real constraints, with fault
injection and automatic checks. PeraBots Studio can attach to it like to the real robot.

```fish
xmake sim                                   # build + fault soak (all 3 boards, antenna fitted, -60 dBm)
xmake sim -- --scenario ota                 # stage 3: OTA (camera + STM32), lossy OTA, aborted OTA, weak-supply brownout
xmake sim -- --duration 3600                # 1-hour soak
xmake sim -- --rssi -83                     # today's real link (no dongle antenna)
xmake sim -- --studio --scenario clean      # watch the simulated robot live in PeraBots Studio
python3 sim/suite.py                        # full test suite (~21 min)
```

| Board model | Constraints |
| :--- | :--- |
| ESP32-CAM / dongle (`sim/shim`) | ESP32 CPU ≈ 20× slower than M1; 160 KB heap / 4 MB PSRAM budgets; real stack sizes; UARTs byte-paced at baud with real TX/RX buffers; ESP-NOW airtime, MAC retries, 8-deep TX queue, bursty fading calibrated to the robot; core-0 task WDT; brownout / restart / panic resets with RTC RAM; weak-supply brownout model |
| STM32H743 (`sim/stm32shim`) | Register-level model at real addresses: USART2 1-byte RDR with overrun + RXNE IRQ, QTR-8RC RC discharge, XSHUT power, 8 VL53L0X register maps (paging, SPAD NVM, ref-cal, 33 ms ranging, range status), I2C @ 100 kHz, IWDG1, DWT, file-backed dual-bank flash with real erase times, SYSRESETREQ, FAT32 SD card image with card-busy / GC timing; **virtual MCU clock** (host stalls are excluded from timing) |

Faults: RF blackouts (8 s / 30 s), marginal link, camera brownouts, sensor DMA stall, camera crash, dongle replug,
ToF sensor dead / stalled, stuck I2C bus, SD card removed, SD write errors, OTA under loss, OTA aborted mid-way,
flash FULL on a weak supply. Checks: every video freeze explained and recovered in budget; no crashes / watchdog
resets; STM32 loop time with per-pass attribution; watchdog margin; zero UART overruns; vision packets and
telemetry flowing; ToF / I2C / SD recovery times; SD log content (read back with FatFs); OTA images byte-identical;
0 memory leaks; flat RSS. Reports, timelines and the SD image go to `sim/out/<run>/`.

---

#### Development Roadmap

- [x] Unified `xmake` workspace & modular C++23 / C++ firmware architecture
- [x] `8× VL53L0X` ToF driver (full ST tuning + VHV/Phase calibration — verified `8/8` live)
- [x] `QTR-8RC` line array driver (`DWT` wrap-safe timing + `PE6` IR control — verified live)
- [x] `OV3660` integer HSV classical CV (`< 2 ms/frame`, zero dark-shadow false positives)
- [x] Hardware AES-128-CCMP ESP-NOW (`14–17.5 FPS` wireless video + STM32 telemetry + dual-chip OTA)
- [x] PeraBots Studio macOS GUI (3-link status icons, hot-unplug safe, searchable console)
- [ ] Drive train & gripper drivers (`motor_tb6612.cppm`, `encoders.cppm`, `servo.cppm`)
- [ ] Mission Brain (`mission_brain.cppm`): Trial 1 (Fallen Stones), Trial 2 (`9×4` Labyrinth flood-fill + `B/G/R/L` counting), Trial 3 (Lo Shu Magic Square solver + piece pickup/placement + END)
- [ ] Competition-day lockdown (`ENABLE_ESPNOW 0`) & full arena calibration run

---

<a id="a3"></a>

## A3. KATI — Printed Chassis CAD Library (cad/chassis/)

*Source: `chassis/README.md` (identical copy: `firmware/cad/chassis/README.md`)*


> **KATI (Team Data_LABS · UOC PD · 2026).** Shared parametric geometry, bought-part models, fasteners, and electronics definitions powering KATI's printable **Design 4 "Pocket"** build in `cad/chassis_optimized/`. Viewer: `uv run --python 3.12 cad/chassis_optimized/make_viewer_tabs.py` (writes both `robot_assembly.html` files). Collision check: `uv run cad/chassis/check_collisions.py --fasteners`.


Version 1 had a tall stack of three boards on 10–55 mm standoffs. Version 2 uses the space the rules and the arena allow. The body is wider, the battery and power modules sit low in the base, and the controller boards lie on one flat top deck.

Run the scripts in this order: `python make_chassis.py`, `python make_claw.py`, `python make_camera.py`, `python make_viewer.py`. They need `numpy`, `matplotlib` and `manifold3d`. Each script checks its parts for collisions:

- **Chassis:** printed parts against every bought part, in both electronics layouts.
- **Claw:** the lift through its full travel.
- **Camera:** every tilt angle (wires included) combined with every lift position.

**`robot_assembly.html`** shows the assembled robot in 3D in a browser. It has sliders for the camera tilt, the claw lift, the fingers and an exploded view. It also has the electronics layout picker, all the screws, nuts and standoffs, an *Electronics & screws* view, a parts list, the competition arena around the robot, a height ruler and the 20 cm limit box.

![assembly](chassis_preview.png)

#### Size, and why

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

#### Electronics layouts (pick one in the viewer)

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

#### Tilting ESP32-CAM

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

#### Parts to print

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

#### Top cover

`top_cover.stl` (chassis_optimized/, 69 g) is a hood over everything behind the camera / mast line, so nobody
can poke the boards on the bus or in the pits. It never touches a moving part (camera tilt, lift links and
the hand all stay in front of x = 12.8 mm). Stepped roofs: dot board 115 mm, MPU 90, OLED 74 (with a
window), OLED plug strip 96, joystick 84 (stick hole; SET / RST are pin holes, so a pen is needed and they
can't be pressed by accident). Light pipe over the RGB LED, 2 mm vent slots over the DevEBox. The front is
open under z = 76 for the camera / servo / hand cables; a fence printed on the deck closes the bottom, leaving
a 3.5 mm cable slot. 4 x M3x10 screws go in sideways (2 rear, 1 each side) into fins printed on the deck.
Print it upside down (the high roof on the bed). The viewer has a "Top cover" checkbox.

#### Screws and hardware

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

#### Controller values

`controllers/final_robot/config.py` (`REAL_ROBOT = True`) has the new values:
- `AXLE_TRACK` 0.125
- `ROBOT_RADIUS` 0.088
- the new VL53L0X positions (the side sensors are now at x = −30 mm, behind the wheels)
- `OFF_B` 0.062 and `OFF_SIDE` 0.058

The claw values (`PIECE_OFFSET`, `LIFT_SERVO_DEG`, finger angles) are unchanged.

---

<a id="a4"></a>

## A4. Mechanical FEA Validation & Topology Optimization Report

*Source: `chassis_optimized/FEA_VALIDATION_REPORT.md` (identical copy: `firmware/cad/chassis_optimized/FEA_VALIDATION_REPORT.md`)*


> Generated via 3D 8-node hexahedral (H8) anisotropic linear-elastic FEA (`fea_engine.py`).
> All optimized STLs live in `chassis_optimized/`; original `chassis/*.stl` files are untouched.

#### Phase 2 — Anisotropic FDM Material Properties
- **Material:** FDM PLA (Ender-6, 0.2 mm layers, 3 walls, 25-30% infill)
- **Moduli:** `E_xy = 2600 MPa` (in-plane), `E_z = 2100 MPa` (build direction), `G_xz = 820 MPa`, `nu_xy = 0.35`
- **Failure limits:** `sigma_y,xy = 38 MPa` (yield), `sigma_UTS,xy = 45 MPa` (Rankine brittle), `sigma_z,layer = 20 MPa` (interlayer tension)
- **Dynamic shock factor:** `3g` (`29.43 m/s²`), target `FoS >= 2.5`

#### Phase 4–7 — Structural FEA: Original vs. Topology Optimized

| Part | Mass Orig → Opt (0.55 fill) | Δ Mass | Orig vM / σ₁ / σ_z (MPa) | Opt vM / σ₁ / σ_z (MPa) | Disp Orig → Opt (mm) | FoS Orig → Opt | Verdict |
|---|---:|---:|---|---|---:|---:|---|
| `lift_mast_right` | 3.9 → 3.4 g | -14.8% | 1.28 / 1.31 / 0.81 | 1.34 / 1.41 / 0.90 | 0.023 → 0.033 | 24.7 → 22.2 | Acceptable under stated assumptions |
| `lift_mast_left` | 3.2 → 2.9 g | -9.9% | 0.85 / 1.03 / 0.27 | 1.17 / 1.06 / 0.37 | 0.024 → 0.031 | 43.8 → 32.6 | Acceptable under stated assumptions |
| `lift_link` | 1.0 → 0.9 g | -12.1% | 3.84 / 3.57 / 1.11 | 4.21 / 3.74 / 1.16 | 0.613 → 0.682 | 9.9 → 9.0 | Acceptable under stated assumptions |
| `electronics_deck_C` | 34.1 → 23.5 g | -31.1% | 0.93 / 1.23 / 0.66 | 1.14 / 1.44 / 0.81 | 0.054 → 0.087 | 30.2 → 24.7 | Acceptable under stated assumptions |
| `base_C` | 37.6 → 34.3 g | -8.9% | 0.52 / 0.62 / 0.19 | 0.52 / 0.63 / 0.19 | 0.029 → 0.030 | 72.3 → 72.0 | Acceptable under stated assumptions |
| `camera_pivot` | 1.4 → 1.3 g | -6.3% | 0.23 / 0.12 / 0.06 | 0.35 / 0.22 / 0.08 | 0.002 → 0.003 | 167.8 → 108.1 | Acceptable under stated assumptions |
| `motor_cradle` | 3.1 → 3.1 g | +0.0% | 0.19 / 0.09 / 0.03 | 0.19 / 0.09 / 0.03 | 0.001 → 0.001 | 203.8 → 203.8 | Acceptable under stated assumptions |

#### Phase 5 — Mesh Convergence (`lift_mast_right`)

| Mesh | Elements | Nodes | Max von Mises (MPa) | Max Disp (mm) | FoS |
|---|---:|---:|---:|---:|---:|
| Coarse (2.6 mm) | 262 | 654 | 0.79 | 0.021 | 48.2 |
| Medium (2.0 mm) | 457 | 1058 | 1.34 | 0.033 | 22.2 |
| Fine   (1.5 mm) | 1561 | 2709 | 0.76 | 0.016 | 49.2 |

#### Euler Buckling Check (`lift_link`, `L = 68.6 mm`, `P = 10.0 N`)
- **Original:** `I_min = 15.75 mm⁴`, `P_cr = 85.9 N` (**FoS = 8.6**)
- **Optimized:** `I_min = 11.41 mm⁴`, `P_cr = 62.2 N` (**FoS = 6.2**)

#### Full-Robot Mass, Center of Gravity & Collision Verification
- **Collision check (one build, every fastener, threshold 0.05 mm³):** `0` collisions
- **with cover:** total `640.4 g`, printed `168.0 g`, CoG `x = +3.33 mm`, caster load `48.2 g`, max payload before forward tip `41.9 g`
- **without cover:** total `584.7 g`, printed `116.4 g`, CoG `x = +6.01 mm`, caster load `18.8 g`, max payload before forward tip `17.8 g`

![FEA Stress Heatmaps](fea_report.png)

---

<a id="a5"></a>

## A5. KATI — Stress-Tested & Topology-Optimized Chassis (chassis_optimized/)

*Source: `chassis_optimized/README.md` (identical copy: `firmware/cad/chassis_optimized/README.md`)*


> **KATI (Team Data_LABS · UOC PD · 2026).** Single production build only: **KATI — Design 4 "Pocket"** (`option4_*.stl`, `168.5 × 108.0 × 177.5 mm`, `90 mm` body) + Optimus geared 4-bar gripper (`optimus_gripper/*.stl`), regenerated via `uv run --python 3.12 cad/chassis_optimized/make_option4_compact.py`. Interactive 3D viewer: `uv run --python 3.12 cad/chassis_optimized/make_viewer_tabs.py`. Collision check: `uv run cad/chassis/check_collisions.py --fasteners`.

#### Optimus Hand: fasteners and travel

Reworked after two reference arms: the RC Servo Robot Arm (printables 217054, CC BY-NC 4.0) for captive nuts,
and the Vector Concept robot arm claw (public domain) for clamped pivot stacks.

| Joint | Bolt (cut from the kit's M3×20) | Nut |
|---|---|---|
| Lift link → side ear ×4 | M3×12 from outside | nyloc, captive in a hex pocket in the ear's 4 mm inner pad |
| Master gear pivot ×2 | M3×14 up from under the base (head in a 1.2 mm counterbore) | plain nut, captive in the top bridge |
| Idler pivot ×2 | M3×16 down from the top bridge | plain nut, captive in the base underside |
| Jaw outer pivot ×2 | M3×12 down through the drive arm | nyloc, slides into a side slot in the jaw |
| Jaw inner pivot ×2 | M3×14 down through the idler link | nyloc, captive in a pocket under the idler boss |

Hex pockets are 5.8 mm across flats (nut 5.5 + 0.3). The gear pivots clamp a fixed boss stack and the gears turn
between the bosses, so they take plain nuts; joints that turn on the bolt keep nylocs.

Travel is 10..60 deg (jaw gap 21.6..57.6 mm). The base plate is notched along the jaw sweep (0.4 mm clear).
The pinion meshes at 106 deg round master L with its tooth phase solved (zero overlap at every angle); at the old
97 deg the master's crank arm ran through the pinion past ~52 deg. A wider opening needs the pinion further back,
which puts the grip servo into the camera with the arm down. The pinion screw has an access hole under the base.
`check_collisions.py --fasteners` reports 0 collisions and exempts no gear pair.

#### Lift drive (one MG90S on the left lower link)

Only the left lower lift link is driven; the other three links are free hinges, which can only push along
their own length. So the right half of the hand's weight has to cross the Optimus base plate to the left
ear. `run_lift_drive_fea.py` (worst case: right ear carries nothing, hand + 50 g block, 3 g bump):

| Base plate | Right-ear droop at 3 g | Hand tilt | FoS |
|---|---:|---:|---:|
| 7.5 x 3 mm rear beam only | 7.8 mm | 3.6 deg | 3.0 |
| + 14 mm deep T-beam web, ear to ear, 14 mm ds_f window (current) | 2.2 mm (about 0.7 mm at rest) | 1.05 deg | 6.4 |

The web sits at x = -1.5..1.6, behind the block (pickup check still clear). With the hand lowered it is 0.8 mm in
front of the ds_f chip, so it has a 14 mm window in the middle for the laser (mid-span the deck plate carries
the load). The top edge of the ds_f cone still grazes the underside of the hand plate 35 mm out when lowered
(it always did): bench-test that ds_f reads the block, not the plate.

Servo torque (links horizontal, worst point): hand + 50 g block needs about 71 N.mm, about 3x below the
MG90S stall torque (216 N.mm); a 150 g block needs 138 N.mm (1.6x), which lifts but runs the servo hot.

The MG90S output spline, its single-arm horn (white) and the screws are modelled: the centre screw goes
through the link's 5.5 mm access hole into the spline, and 2 small bag screws go through the horn arm into
the link's 1.5 mm pilot holes (fit them before pushing the horn onto the spline). Viewer colours: MG90S
black, SG90 blue.


This directory contains the **FEA-validated, topology-optimized** printed parts and interactive **two-tab 3D viewer** (`robot_assembly.html`), built without modifying any STL files in `chassis/`.

#### Interactive Two-Tab 3D Viewer
Open **`robot_assembly.html`** in any browser:
- **`Normal` tab:** displays the baseline validated parts from `chassis/`.
- **`Topology Optimized` tab:** displays the stress-tested, topology-optimized parts from `chassis_optimized/` with live FEA stress, displacement, Factor of Safety, and mass/CoG comparison metrics.

#### Scripts & Workflow
Run from the repo root (requires `uv` with Python 3.12, or Python with `manifold3d`, `numpy`, `scipy`, `matplotlib`):

```bash
# 1. Export all optimized STLs, run 3D anisotropic FEA (Original vs Optimized),
#    mesh convergence, Euler buckling, collision check, and mass/CoG comparison:
uv run --python 3.12 chassis_optimized/run_fea_validation.py

# 2. Rebuild the two-tab interactive viewer:
uv run --python 3.12 chassis_optimized/make_viewer_tabs.py
```

#### Engineering Methodology (7 Phases)
1. **Geometry inspection:** Manifold integrity (`NoError`), mounting bosses, thin walls, and load interfaces verified before any material removal.
2. **Anisotropic FDM PLA properties:** Conservative Ender-6 PLA (`0.2 mm` layers, 3 walls, 25–30% infill): `E_xy = 2600 MPa`, `E_z = 2100 MPa`, `G_xz = 820 MPa`, `sigma_y,xy = 38 MPa`, `sigma_UTS,xy = 45 MPa`, `sigma_z,layer = 20 MPa` (weak build-direction interlayer adhesion evaluated along each part's actual print-bed orientation).
3. **Physics-based load cases:** Real component masses converted via `F = m · g` (`g = 9.81 m/s²`) with a **`3g` dynamic shock factor**, `5.0 N` lateral finger clamping load, and claw cantilever bending couples.
4. **3D H8 Finite Element Analysis (`fea_engine.py`):** Exact 8-node hexahedral brick elements with `2×2×2` Gauss-Legendre integration, transversely isotropic elasticity, and equilibrium verification (`||ΣF + ΣR|| < 1e-9 N`).
5. **Structural evaluation & mesh convergence:** Reports max von Mises stress, max principal stress (`σ₁`, Rankine brittle criterion), max interlayer tension (`σ_z,print`), max displacement, equivalent strain, and Factor of Safety (`FoS`), plus coarse/medium/fine mesh convergence.
6. **Engineering classification:** Small, thin, or safety-critical parts (`motor_cradle`, `caster`, `lift_spacer`, `camera_pocket`, `camera_cover`, `camera_tower`) are FEA-validated and **intentionally preserved solid**. High-mass webs (`electronics_deck_A/B`, `base_A/B`, `claw_carriage`, `claw_finger_left/right`, `lift_mast_left/right`, `lift_link`, `lift_link_servo`, `camera_pivot`) are topology-optimized using rounded Warren-truss and 45° self-supporting diamond cutouts (zero print supports).
7. **Re-validation:** Every optimized STL is re-analyzed under the exact same FEA load cases, checked for Euler buckling (`lift_link`), verified for **0 collisions** (Layouts A & B + all 107 fasteners), and compared for mass & Center of Gravity in `FEA_VALIDATION_REPORT.md` and `fea_report.png`.

---

<a id="a6"></a>

## A6. KATI — Custom PCB Carrier & DIY UV/CNC PCB Machine

*Source: `firmware/pcb/README.md`*


This folder holds the **KiCad 10** carrier PCB project for **KATI** (**Team Data_LABS · UOC PD · PeraBots 2026**) plus three interactive Three.js 3D CAD viewers for the PCB stackup, the `15 × 18 cm` UV exposure box, and the 2-in-1 OpenBuilds `2020` V-Slot UV + PCB Auto-Driller.

---

#### 1. Project Files & 3D Viewers

| File | Purpose | Command |
|---|---|---|
| `perabots-carrier.kicad_pro` | KiCad 10 PCB project (`DevEBox STM32H743VIT6` + custom `ESP32_CAM_AI_Thinker` symbol/footprint) | Open in KiCad 10 |
| `view_pcb_3d.py` | 3D viewer of the compact `76 × 78 mm` double-sided pressed PCB | `python3 view_pcb_3d.py --port 8890` |
| `view_uv_box_3d.py` | 3D viewer of the standalone `15 × 18 cm` UV PCB exposure box | `python3 view_uv_box_3d.py --port 8891` |
| `view_cnc_uv_drill_3d.py` | 3D viewer of the Single-`2020` OpenBuilds V-Slot UV + PCB Auto-Driller (uses real STLs from `racklift5`) | `python3 view_cnc_uv_drill_3d.py --port 8892` |

---

#### 2. Joint & Plate Recommendations (Why Each Part Was Chosen)

* **Base Corners & Gantry Upright Bases → Triangular `20`-Series Corner Angle Brackets (`Rs. 130`, Duino.lk):**
  The wide `20 × 20 mm` gusset triangle resists twisting/racking when the X-gantry moves or the Z-drill plunges.
* **Tight Clearance / Inside 90° Joints → `20`-Series Inside Hidden L-Type Internal Connectors (`Rs. 412 / 10 pcs`, AliExpress):**
  Slides completely inside the T-slot (`26 × 25 × 9.5 mm`, `M5 × 6` grub screws) with zero protrusion so V-wheels get maximum travel right up to the corners. *(Insert into T-slots before closing the final bar!)*
* **Rear 3D UV Cage Corners → `2020` 3-Way End Corner Connectors (`Rs. 290`, Duino.lk):**
  Cleanly locks 3 perpendicular `2020` rails at the 4 rear UV-station corners.
* **Carriage Plates → Universal V-Slot Gantry Plate `20–80 mm` (`127 × 88 × 3.0 mm`, `6063-T5`, `Rs. 412`, AliExpress):**
  Pre-drilled for `2020` (`G = 39.70 mm`), `2040` (`F = 59.70 mm`), `2060` (`E = 79.70 mm`), `2080` (`D = 99.70 mm`), `7.10 mm` eccentric spacer holes (`M`), and `5.10 mm` M5 holes (`P`). Great for Y-bed, X-carriage, and Z-carriage!

---

#### 3. Lean Modular Single-`2020` V-Slot Cut List (~2.2 m Total → Buy just 3 × 1 m `2020` Bars!)

Zero wasted rear cage — one compact **`340 × 280 × 235 mm`** frame with a **4-thumbscrew Quick-Swap Z-Carriage** (`1. PCB Drill` / `2. UV Cure`) and **2 × OpenBuilds Gantry Plates** under the Y-bed:

| Piece | Length | Qty | Location |
|---|---:|---:|---|
| Base Left / Right Side Rails | `280 mm` | 2 | Base frame |
| Base Front / Rear Crossbars | `300 mm` | 2 | Base frame |
| Y-Axis Bed Guide Rails | `240 mm` | 2 | Dual Y rails under moving PCB bed |
| Gantry Upright Columns | `215 mm` | 2 | Left & right vertical X-gantry pillars |
| X-Axis Gantry Bridge | `300 mm` | 1 | Horizontal X bridge |
| Z-Axis Vertical Slide | `150 mm` | 1 | Vertical Z-axis (4-thumbscrew quick-swap head) |

---

#### 4. Saved Shopping List & Product Links

##### A. Frame, Brackets & Plates (Duino.lk & AliExpress)
| Item | Spec / Variant | Qty | Unit Price (LKR) | Shop / Link |
|---|---|---:|---:|---|
| **2020 V-Slot Aluminum Extrusion (1 m)** *(or 2040 Rs. 4,390)* | `20 × 20 mm`, 1000 mm | 4 | ~2,400 | [Duino.lk (2040 ref)](https://www.duino.lk/product/v-slot-2040-aluminum-extrusion/) |
| **Corner Angle Bracket Connector (20 series)** | `20 × 20 mm` cast aluminum 90° | 8–12 | 130.00 | [Duino.lk](https://www.duino.lk/product/corner-angle-bracket-connector/) |
| **3-Way End Corner Bracket Connector (2020)** | `2020` Silver/Black, M4 grub screws | 4 | 290.00 | [Duino.lk](https://www.duino.lk/product/3-way-end-corner-bracket-connector/) *(AliExpress 4-pack: Rs. 1,947.64)* |
| **Inside Hidden L-Type Internal Connector (20-M5)** | `26 × 25 × 9.5 mm`, `M5 × 6` set screws | 10-pack | 412.22 / lot | AliExpress (`20-M5 Silver`, 10 pcs) |
| **Universal V-Slot Gantry Plate (`20–80 mm` / `20 mm`)** | `6063-T5` Black (2× Y-bed + 1× X + 1× Z) | 4 | 412.22 | AliExpress (`20-80mm` / `20mm`) |
| **M5 20-Series Hammer Drop-In T-Nut** | `M5`, 20 series | 40–50 | 32.00 | [Duino.lk](https://www.duino.lk/product/m5-20-series-slot-t-nut-connector/) |
| **M5 × 8 mm / 10 mm Hex Socket Bolts** | `M5` (matches T-nuts — skip M4!) | 40–50 | ~15.00 | Duino.lk / local hardware |
| **Delrin V-Wheels + Eccentric Spacers (6 mm)** | `24 mm` OD, 625ZZ bearing (8 Y + 4 X + 4 Z) | 16 wheels + 8 ecc. | — | Duino.lk / AliExpress |

##### B. Motion & Drill Head
| Item | Spec | Qty | Notes |
|---|---|---:|---|
| **NEMA 17 Stepper Motor** | `17HS4401` (40 mm, 1.7A, 0.45 N·m) | 3 | X, Y, Z axes (open-loop is plenty for PCB drilling) |
| **Stepper Drivers** | `TMC2209` or `DRV8825` | 3 | 1/16 microstepping |
| **300mm T8 Lead Screw Set (`CNC4759`)** | `8 mm` T8 (Pitch `2 mm`, Lead `8 mm`) + Flanged Copper Nut + `5→8 mm` Helical Coupler + `2 × KP08` Pillow Bearing Blocks (`Rs. 2,950` each @ Duino.lk) | 3 sets | Cut 1 set to `150 mm` for Z-axis! |
| **Spindle + Chuck + Bits** | `775` DC motor + `42 mm` clamp + `ER11` collet + `0.8 / 1.0 mm` carbide bits | 1 set | Always use `ER11` collet (brass grub chucks snap carbide bits) |

##### C. UV Exposure Lamp (`15 × 18 cm` Dotboard) & ESP32-CAM Tools (Tronic.lk)
| Item | Code / Spec | Qty | Unit Price (LKR) | Shop / Link |
|---|---|---:|---:|---|
| **UV LED 390–395 nm 3 mm Purple** | `LE0051` (3.0V, THT) | 48 | 20.00 | Tronic.lk (`Rs. 960` for 48) |
| **Dotboard (Perfboard)** | `15 × 18 cm` (`2.54 mm` pitch) | 1 | ~580.00 | Local shop (`6 × 8` grid @ 8-hole / `20.32 mm` spacing) |
| **150 Ω Resistors (1/4 W)** | 16 strings × (3 LEDs + `150 Ω`) on 12V (~320 mA) | 16 | ~5.00 | Any shop |
| **Blue UV Dry Film Photoresist + OHP Film + Washing Soda (`Na2CO3`)** | Negative UV film | 1 roll | — | Local shop / Daraz |
| **ESP32-CAM Adapter Board** | `MD0699` (USB-to-Serial + 5V reg + IO0 button) | 1 | 450.00 | [Tronic.lk](https://tronic.lk/product/esp32-cam-adapter-board) |

---

<a id="a7"></a>

## A7. KATI — ADAS Anti-Collision & Maze Safety Upgrade Plan

*Source: `firmware/plans/adas_maze_safety_plan.md`*


**Target:** Raise KATI (`PB_DESIGN=4`, `108 mm` width, `190 mm` spin diameter, `238 mm` maze cells) from `6/12 (50%)` full-mission completion (`1/12` zero-touch) to **`≥ 90%` full-mission completion and `≥ 75%` zero-touch** in MuJoCo, and transfer cleanly to the real robot before `12 Dec 2026`.

**Testing rule (from `overnight_8dec.md`):** Never judge a change on 4–8 runs. Every stage below is gated on **16–24 seeded full runs (`regress.py`)** + standalone maze batch, keeping a change **only** if it improves both completion rate and median wall-touch count.

---

#### 0. Exact KATI Blind-Spot & Collision Map (`robot_geometry.hpp` / `sensing.hpp`)

- **Half-width:** `54.0 mm` (outer tyres) · **Body:** `±45.0 mm` (`x = -75.5 .. +27.0 mm`) · **Spin radius:** `94.9 mm` (`24.1 mm` clearance per side in a `238 mm` cell when centred).
- **8-ToF cone coverage (`±12.5°` per VL53L0X):**
  1. **Front-diagonal blind wedges (`±12.5° .. ±32.5°`):** Between `F (0°)` and `FL45 / FR45 (±45°)`. A `12 mm` doorway wall post `35–55 mm` off-centre slips through this gap and catches the outer front jaw (`y = -37..+47 mm`) or front tyre (`±54 mm`).
  2. **Rear-diagonal blind wedges (`±102.5° .. ±167.5°`):** Between `L/R (±90°)` and `B (180°)`. When KATI spins `90°` off-centre, its rear canopy corners (`-75.5, ±45 mm`) sweep blindly through this wedge into wall posts it just passed.
  3. **Open-cell drift:** Across 1–2 cells without side walls, slow gyro heading drift (`11° → 67°` observed over 2 min in sim) produces `30–55 mm` lateral error before the next doorway.

---

#### Stage 1 — Clean ZUPT & Opportunistic Cardinal-Heading Snap (Fixes #1 Root Cause)
*Files:* `stm32h7/app/control/sensing.hpp`, `stm32h7/app/control/maze.hpp`, `stm32h7/app/drivers/mpu6050.cppm`

##### Why
Eliminates the cumulative heading creep that causes `30–55 mm` sideways drift across open maze cells — without poisoning gyro bias during brief chassis-rocking pauses.

##### Implementation
1. **Strict dead-still bias re-track (ZUPT):**
   - Only update `bias_lsb` when **all three** hold for `≥ 350 ms`: motors commanded `0`, encoder delta `== 0`, and `|rate_dps| < 2.0 dps`.
   - Never re-track during short `100–200 ms` braking settles.
2. **Stationary Cardinal-Heading Snap (`maze.hpp`):**
   - Whenever KATI stops at a cell centre (`still ≥ 150 ms`):
     - **Case A (parallel corridor):** `w.both && w.angles_agree` (`|left.angle - right.angle| < 2.5°`) and `|w.heading_err| < 12°` → blend/snap `odom.heading` to `nearest_90_deg(heading) + w.heading_err`.
     - **Case B (single clean wall):** Only when `left.angle_ok` (or `right.angle_ok`) AND `|angle| < 6°` AND the cell map confirms a continuous wall (not a wall end-post!) → apply a damped `0.5×` correction toward the nearest `90°`.
     - **Case C (front wall square-up):** When `w.front && w.front_mm < 150 mm` and `FL45 / FR45` both see the same flat front wall (`|y_L - y_R|` consistent with flat wall within `±4 mm`) → compute wall normal and snap heading.

##### Test Gate
- Log max `|true_heading - belief_heading|` over a 16-run maze batch.
- **Pass criteria:** Peak heading error `< 6°` (down from `11°–67°`) and open-cell arrival lateral error drops below `25 mm`.

---

#### Stage 2 — Forward Swept-Corridor Pre-Trigger Guard ("ADAS AEB + Lane Keep")
*Files:* `stm32h7/app/control/sensing.hpp`, `stm32h7/app/control/motion_ctrl.hpp`, `stm32h7/app/control/maze.hpp`

##### Why
Catches wall posts and corners *before* KATI enters the "bound to collide" circle — even when `ds_f (0°)` reads open space.

##### Implementation
1. **Add `corridor_guard(const TofFilter &t, float v_mm_s)` in `sensing.hpp`:**
   - Project every valid forward-hemisphere ToF hit (`F`, `FL45`, `FR45`, `FL70`, `FR70`) into robot frame `(x, y)` relative to the axle (`kAxleX = 8 mm`).
   - Define **two nested safety envelopes** ahead of the front jaws (`x_front = 84 mm`):
     - **Warning / Steer-Away Zone (`|y| < 62 mm`, `x ∈ [20, 145 mm]`):** Compute a lateral repulsion bias (`steer_bias_rad`, clamped to `±10°`) away from the encroaching side AND cap forward speed linearly down to `120 mm/s`.
     - **Hard Pre-Collision Bubble (`|y| < 56 mm`, `x ∈ [15, 102 mm]`):** Trigger **pre-collision stop** *before* physical contact (`~18 mm` ahead of tyres/jaws), back off `25 mm`, re-centre away from the hit side, and retry.
2. **Enable in `maze.hpp` forward legs** (and optional soft-cap in `trial1.hpp` open corridors, disabled during final Trial 3 piece pickup so jaws can close onto the target cube!).

##### Test Gate
- Replay the 4 previously-failing maze seeds with `--trace` in `sim/physics/preview_3d.py` and confirm pre-collision triggers fire *before* contact (`0` post hooks).
- 16-run full batch: wall-touch count drops by `≥ 50%` with zero false stops in clear `238 mm` corridors.

---

#### Stage 3 — Doorway "Funnel" Centring (Pre-Entry Gate Alignment)
*Files:* `stm32h7/app/control/maze.hpp`

##### Why
Fixes the exact failure mode where KATI crosses an open cell `35 mm` off-centre and enters the next walled doorway already misaligned.

##### Implementation
1. **Doorway-edge detection from `FL45 / FR45`:**
   - During a forward leg into the next cell, compare `y_fl45` and `y_fr45` against the expected `±119 mm` wall lines whenever a beam hits within `x ∈ [85, 220 mm]` (the upcoming cell's doorway posts).
   - If one post is `< 85 mm` from the centreline (`> 34 mm` off-centre) while the opposite side is open (`> 135 mm`), inject a smooth **pre-entry lateral funnel offset** (`target_y` shifted `20–30 mm` toward the open side) **60–90 mm before crossing the cell boundary**.
2. **Longitudinal `mod 238 mm` snap:**
   - Whenever `ds_f` sees a confirmed dead-end wall `≤ 260 mm` ahead (or `ds_b` sees a rear wall `≤ 200 mm` behind), snap longitudinal cell position so KATI always stops dead-centre in X (`±5 mm`) before spinning.

##### Test Gate
- 16-run maze batch: zero doorway-post snags; cell-centre arrival error `< 18 mm` in both X and Y.

---

#### Stage 4 — Local Rolling Blind-Spot Memory (Protects Rear Corners `±115°..±165°`)
*Files:* `stm32h7/app/control/sensing.hpp`, `stm32h7/app/control/maze.hpp`

##### Why
Solves the rear-diagonal blind zone (`±102.5°..±167.5°`) where no ToF sensor exists: KATI remembers wall posts it just passed `0.5–1.5 s` ago so its `-75.5, ±45 mm` rear corners never swing into them during a `90°` spin.

##### Implementation
1. **Tiny fixed ring buffer (`struct PostMem`, 8 points, ~96 bytes RAM — zero heap):**
   - Whenever `FL45 / FR45 / L / R` sees a close wall edge (`< 160 mm`), record its world `(wx, wy)` + timestamp (deduplicated within `20 mm`, expires after `3.0 s`).
2. **Pre-spin swept-circle check against `PostMem`:**
   - Before executing any `±90°` or `180°` spin, test all active points in `PostMem` against KATI's `kSpinRadiusMm + 6 mm` (`101 mm`) circle around the axle `(odom.x, odom.y)`.
   - If any remembered post lies inside the spin circle, compute the exact `15–35 mm` pull-forward / dog-leg vector that moves the axle out of the danger circle *before* spinning!

##### Test Gate
- 24-run full mission batch (`Trial 1 → Maze → Trial 3 → END`):
  - **Target:** `≥ 20/24 (83%+)` full mission completion, `≥ 15/24` zero-touch strict.

---

#### Stage 5 — Optional Speed Upgrade: Smooth-Arc `90°` Turns (Only If Stages 1–4 Pass)
*Files:* `stm32h7/app/control/maze.hpp`, `stm32h7/app/control/motion_ctrl.hpp`

- In already-mapped maze cells (`visited == true` during shortest-path exit) where both incoming and outgoing cells are open, replace `stop → spin 90° → drive` with a constant-radius **`R = 95 mm` smooth circular arc** (`v_inner / v_outer = (95 - 44.5) / (95 + 44.5) = 0.36`).
- Keeps rear corners sweeping *inside* the lane and cuts maze exit time by `~25–35%`.
- **Skip if tight on time before `12 Dec`** — Stages 1–4 already solve reliability.

---

#### Stage 6 — Real-Robot Calibration & Camera-in-the-Loop Verification
*Files:* `stm32h7/app/control/robot_geometry.hpp`, `sim/cam_bridge.py`, `esp32cam/src/camera_app.cpp`

1. **Sync `kLineAheadMm` in `robot_geometry.hpp`:** Update `29.3f → 32.3f` (since `LINE4_DX` moved from `-4.0 → -1.0` for the front nose mounting ears).
2. **Camera-in-the-loop end-to-end test:** Run `cam_bridge.py` + `cam_sim` on 4 full missions to verify Trial 2 colour-tile counting and Trial 3 piece detection with live CV frames.
3. **Real KATI bench calibration (once printed & wired):**
   - Warm up MPU-9250/6500 for `30 s`, log `#SEN` stationary for `60 s` → measure real bias drift vs sim.
   - Run calibration drive (`logparse.py` / `fit_drive.py`) → fit real wheel diameter, track (`89 mm`), and turn scale.
   - Capture real arena photos → tune ESP32-CAM HSV thresholds & white balance.
   - Flip `#define ENABLE_ESPNOW 0` before competition day (`12 Dec 2026`).

---

<a id="a8"></a>

## A8. PeraBots Design 3: full mission port + sim-to-real calibration and training plan

*Source: `firmware/plans/full_port_and_training_plan.md`*

> 8 Dec: Design 3 is retired; KATI (Design 4) is the robot. "Design 3" below means the robot as it was planned then.


#### Context

Trial 1 in our real firmware now works end to end in the simulator. Over 3 runs it took about 29 s, with smooth driving, 0 stalls and 0 contacts. The rest of the mission is not there yet:

- **Maze (Trial 2) is behind the original PeraBots_UC controller:**
  - it stops in every cell;
  - it spins on the spot at every turn;
  - it has no early finish;
  - it has no dead-end peek and no loop guard.
- **Trial 3 is not wired up:**
  - the Lo Shu solver and `CaptureFSM` exist, but nothing calls them;
  - the line route, the board navigation and the placing of the piece are all missing.
- **Nothing chains the trials** (Trial 1 → corridor → maze → Trial 3), and the start position is not detected.
- **Safety gaps:** the stall detector (`sensing::Stall`) is never used, and there is no tilt check.
- **The simulator has never been fitted to the real robot.** The firmware logs `#MOT` rows, but:
  - no tool reads them;
  - nothing fits motor, gyro, wheel or ToF parameters;
  - both simulators hard-code their constants;
  - the firmware caps the trained gains because they were trained on a perfect gyro.

**Goal:** port every missing part step by step, then close the loop from real robot logs to a calibrated simulator to retraining to flashing. The competition lockdown is **12 Dec 2026**, five days away. The order below therefore puts hardware-safety and calibration tooling early, so hardware days are never blocked waiting for software.

**First action when executing:** copy this file to `/Users/kenura/projects/perabots/plans/full_port_and_training_plan.md`. The `plans/` folder doesn't exist yet. Keep that copy up to date and commit it.

**Standing rules:**
- I own `stm32h7/app/control/*` and the mission wiring in `app_main`. The other tool edits concurrently, so review before overwriting.
- Push to `main` and to `main:firmware`.
- Never run two simulator instances at once until step 0.2 is done.
- Every step ends with a stall_report or regression run plus a commit.

---

#### Phase 0: Foundations (do first, small)

**0.1 Save the plan** to `plans/` (above).

**0.2 Make the simulator immune to host load.**
- Runs 2, 3 and 4 failed only while other jobs were running: there were I2C stalls and an IWDG reset.
- Put the IWDG, I2C and ToF timing in `sim/stm32shim/stm32_core.cpp` on the virtual MCU clock. `now_us()` already exists for the DWT. Then several instances can run in parallel.
- This is required for any batch training.

**0.3 Regression runner `sim/physics/regress.py`.** This reuses `stall_report.py`'s run and parse code, without the video.
- It runs N seeds per mission (O, M, later T3 and the full run).
- Each run uses a jittered layout plus a start pose, so we need `SIM_PHYS_SEED` in `phys_mujoco.cpp` for:
  - cube jitter of ±10 mm and ±3°;
  - ToF noise;
  - start pose ±10 mm / ±3°.
- Output is `sim/out/regress/<label>.json` with, per run: success, time, contacts, stalls, plans, resets and final error.
- It fails when a metric gets worse than the stored baseline.

**0.4 Use the stall detector.** Wire `sensing::Stall` (`control/sensing.hpp:109`) into `app_main` `mc_task_step()` for every mission. It reports through `#EVT` and the trace.

---

#### Phase A: Safety ports from UC (all trials)

| Item | Source (UC `main_controller.py`) | Target |
|---|---|---|
| Stall back-off: stop, reverse if the rear is clear (else forward), sweep ±, return to heading, re-plan | `back_off_and_scan` L448 | `trial1.hpp` (new `Recover` state), `maze.hpp` |
| Tilt check: ignore camera and ToF map updates while \|pitch\| or \|roll\| > 8° | `is_level` L441 | MPU6050 accel already read? Otherwise add pitch from accel in `mpu6050` driver; gate `integrate_tof` / camera |
| Leg abort and recovery instead of `Failed` | `recover_from_aborted_leg` L1524, `LegAborted` | `maze.hpp` `Leg` timeout path |
| Loop guard: a target that keeps failing is banned for N s | `LoopGuard` L1199 | `maze.hpp` `plan()` and Trial 1 fail counter |

**Verify:** regress O×10 shows no regression. Then add a scripted "push a cube into the path" scene to check that stall recovery fires and the run still finishes.

---

#### Phase B: Maze (Trial 2), reaching UC parity and beyond

Work in `stm32h7/app/control/maze.hpp`. Reuse `plan()` (Dijkstra over cell and heading), `shortest_path_turns()`, `file_tile()`, the side peeks and `steer_leg()`.

1. **Continuous straight runs:**
   - Drive through cells without the 0.15 s `Settle`.
   - Read the walls on the fly once the side ToF pair is level with the cell centre.
   - Stop only where the route turns, the cell is unvisited, or there's a dead end.
   - Use `Controller::velocity()` (new, `motion_ctrl.hpp`) and the brake profile from `trial1.hpp` `cruise_step`.
2. **Early finish:**
   - Rulebook: tiles are only in dead ends and Blue ≠ Green.
   - Stop exploring when `|blue − green| > unvisited dead-end candidates`, which is tighter than UC's `|b−g| > unvisited cells`.
   - Then route to the exit.
   - Only file tiles in dead-end cells. This also fixes the "3 stray greens" voting weakness in `tile()`.
3. **Dead-end peek from outside:**
   - The front, 45° and 70° ToF readings match the "closed on three sides" pattern (UC `look_ahead_resolves_dead_end` L1347).
   - Then the camera tilts to read the tile colour.
   - Mark the cell visited without entering it.
4. **Quarter-circle turns** through visited cells (UC `drive_arc_through_cell` L1489: radius half a cell, heading and radial feedback):
   - First check fit with the CAD outline: radius 125 mm, Design 3's front 84–91 mm and rear 94 mm, in a 238 mm corridor, using `Section1Planner::outline_hits`-style sampling on a maze map.
   - Enable it only if the clearance is at least 10 mm. Otherwise keep the spin or the reverse.
5. **Back up to the cell centre** before a spin when overshoot is between 12 and 80 mm (UC L1416).
6. **Exit and result:** keep the existing exit (north of (3,8)), `majority()` and the LED. Store B/G/R/L for Trial 3 (step D).

**Verify:**
- regress M×20 over random maze layouts. This needs a maze generator in `make_world.py` or the scene: random dead ends with tiles.
- Metrics: correct majority 100%, correct turn counts against a ground-truth BFS, 0 wall contacts, and time.
- Compare against the current runner (baseline).

---

#### Phase C: Chaining the trials, transition and start mode

1. **Corridor entry** (UC `enter_maze_through_transition` L1134):
   - From Red B, square up to the corridor and drive until the floor reads black.
   - If it reads white twice, it's not Red B, so go back to Trial 1.
   - Then advance to the first cell centre.
2. **Start-mode detection** (UC `detect_start_mode` L1636):
   - Black floor means maze.
   - Red with walls on both sides means corridor.
   - Anything else means Trial 1.
   - Add a Trial 3 start: line under the QTR.
3. **Full-run mission `A`** in `app_main.cpp` `mc_start` / `mc_task_step`:
   - A state machine T1 → corridor → maze → T3 that passes along the maze result (majority, B/G/R/L).
   - Fall back to Trial 1 on a false red.
   - Let the run restart at the next unfinished trial (rulebook), by a start-button long-press, or with `$MOT,A2` / `A3` from the OLED menu.
4. **Scenes:** an "A" full-run scene in `stall_report` / `regress`. `redb` already exists in `scenes.json`.

**Verify:** regress A×10 end to end, from Red A to the maze exit.

---

#### Phase D: Trial 3 (line → piece → Lo Shu → END)

1. **Line route:** `Controller::follow_line()` (LQG, already trained) plus junction handling, using `path_state` from the ESP32-CAM packet and `Controller::junction()` from the QTR.
2. **Collection point:**
   - Pick the piece type from the majority: Blue means cylinder, Green means cube.
   - Use `CaptureFSM` (`mission_brain.hpp:886`) with `pose_ready_grab()` → `pose_carry_block()`.
   - Wire `g_capture` in `app_main`.
3. **Board:**
   - Move along the board's grid lines (follow the line, count junctions).
   - Build the board with `solve_from_maze_clues()` (`mission_brain.hpp:876`).
   - Choose the move with `solve_loshu()`.
   - If the clues aren't enough, inspect the board along the grid lines (the rulebook allows it) with the camera's `obj_color` / `floor_color`.
4. **Place the piece:** at the target cell, lower the arm, open the jaws, back off.
5. **Drive to END.**
6. **Simulator support:**
   - Add `phys::cam_object(pan, tilt)` → colour, dx and distance by ray sampling, so `obj_dx` / `obj_dist` exist in the simulator.
   - Use the jaw bodies (now jointed) for contact with the pieces (pieces `board_*`, `piece_*` already exist in `perabots_d3.xml`).

**Verify:** regress T3×10 over random board states. Metrics: winning placement, piece kept, time.

---

#### Phase E: Sim-to-real calibration and the "intelligent training" loop

There are two levels of training. Both stay explainable, because every parameter has a physical meaning:

- **Inner level:** controller gains, trained with `sim/train/motion_bench.cpp` + `tune.py` (CMA-ES, fast, 1000s of scenarios).
- **Outer level:** mission parameters (cruise speed, curve turn-rate, margins, guard thresholds, look-ahead, maze arc speed), trained with CMA-ES over SIL runs of the real firmware on randomised arenas (`regress.py` in parallel after step 0.2).

**E1. Logging and calibration routines in the firmware**
- New task `C`: a scripted calibration sequence that logs `#MOT` at 100 Hz:
  - duty steps 0.2…1.0, forward and back, per wheel;
  - coast-downs;
  - 4 full spins each way;
  - a 1 m straight towards a wall (the front ToF is the reference);
  - square-to-wall spins (the ToF 70+90 wall angle is the heading reference).
- New `#SEN` row at 30 Hz during missions: the raw ToF ×8 plus the QTR ×8.
- New `#CAM` row: floor colour, `gap`, `obj`.
- These let us fit the sensor models too.

**E2. Calibration tools in `tools/calib/`**
- `logparse.py`: `LOG*.CSV` → frames per task, using `#EVT` "motion start X" boundaries.
- `fit_drive.py` (scipy least squares) fits, per wheel:
  - motor: omega0, tau (driven and coast), dead zone, gain L/R;
  - wheel_mm and track_mm, from ToF references;
  - gyro: scale, bias, delay (cross-correlation with the encoder yaw rate).
- `fit_tof.py`: per-sensor offset and scale from a placed-at-known-distance table (white wall and black cube; the official arena colours).
- Servo pulse ↔ angle from a bench check.
- Camera HSV thresholds from photos of the tiles.
- Output is `calib/robot_calib.json`, with values ± uncertainty.

**E3. Load the calibration everywhere (one source)**
- `sim/stm32shim/phys.h` / `phys_mujoco.cpp`:
  - read `SIM_CALIB=calib/robot_calib.json`;
  - add the dead-zone and gain terms that motion_bench has.
- `motion_bench.cpp` `make_scenario` (L74-90): centre the U() ranges on the measured values ± the measured uncertainty (narrower ranges = less conservative gains).
- Firmware:
  - generated `control/robot_calib.hpp` holds wheel_mm, track_mm, the TofFilter per-sensor offset and scale (new in `sensing.hpp`), and the servo `kDefaultCal`;
  - `robot_geometry.hpp` reads it.
- New `motion_bench replay <log>`: drive the simulator with the logged duty sequence and compare ticks and gyro with the real ones. The reported fit error is the sim-to-real gap metric.

**E4. Retrain and validate**
- `tune.py pid|lqr` on the calibrated scenarios, with the gyro delay modelled.
- `compare` writes `motion_tuned.hpp`.
- In SIL, check whether the firmware caps in `app_main.cpp:195-203` can be lifted; keep them if not.
- Then run the outer-level CMA-ES over mission parameters (O, M, T3, A on randomised arenas).
- The score is a weighted mix: fail +1000, contact +200, stall +50, time, final error.
- Mission parameters are written to `control/mission_tuned.hpp`.

**E5. Real-robot iteration (each hardware session)**
1. Flash, then run `C`, `T`, `F` and `R`. Collect the SD card.
2. `fit_*` → updated `robot_calib.json` → replay gap report.
3. Run the missions on the real arena pieces (O, M); collect `#SEN` / `#MOT`.
4. Compare real and simulated runs. Retrain if the gap is too large. Re-flash.

---

#### Phase F: Hardware readiness (parallel with B–D, before the lockdown)
- Wheel RB0003 is out of stock: pick a substitute, then measure its diameter and set `robot::kWheelMm` (the E2 fit confirms it).
- Servo bench calibration of MG90S ×2 and SG90 ×2 (`servo.cppm` `kDefaultCal`). Check that the safe stand pose (arm −48°, jaws 60°) clears the floor by at least 10 mm on the real robot.
- Before the competition: set `ENABLE_ESPNOW 0` and flash the camera by cable (README §8).
- Battery and BMS check; 5 V servo buck under 4-servo load.

#### Phase G (optional, decide after E5): geometry
- Option: move the axle to the body centre, adding a second caster. The turning circle goes from 211 to about 172 mm.
- A 9 × 9 cm redesign is out of scope before 12 Dec: width 106 mm is needed with 19 mm wheels plus N20 motors.

---

#### Progress (7 Dec evening)
- **Done:**
  - 0.1;
  - 0.2: `SIM_NO_CATCHUP`, `SIM_FAST`, `SIM_AUTO_MOT`, `SIM_STOP_MS`. The preview and stall_report now start the mission at 3 s of STM32 time;
  - 0.3: `regress.py` with `SIM_PHYS_SEED`, 2 jobs, host-slowed runs re-run alone;
  - 0.4 and A1: stall detection plus Trial 1 `Recover`;
  - E1: task `C` and `#SEN`;
  - E2: `logparse.py`, `fit_drive.py`, untested;
  - B1, B2, leg recovery: written, untested;
  - extra margin around the official-layout cubes;
  - Trial 1 camera as a guide only.
- **Finding:** on randomised layouts the baseline Trial 1 success was 15/20. The `fix-A` 20-run regression is running.
- **This Mac has 4 fast and 4 slow cores.** Runs on slow cores make the simulated STM32 look slower. Keep 2 jobs, and re-run any run with slow loops alone.
- **Deferred:** A2 (tilt check; needs accelerometer reads); B3 adapted (the 45° ToF can't see the next cell's side walls, so "a tile seen ahead means a dead end" is used instead).

#### Progress (7 Dec, late)

| Area | Status (simulator) |
|---|---|
| Trial 1 | 18/20 randomised arenas on both designs; ~29 s (Design 3), ~27 s (Design 4); 0-3 contacts |
| Maze (Trial 2) | correct answers (map, BLUE, R=5 L=4) on some randomised starts; still fails on others (wall posts, sideways drift, a turn instability) |
| Trial 3 | **works on both designs**: piece 12-14 mm from the winning cell, END within 4 mm, no collisions (multi-seed test running) |
| Full run `A` (T1 -> corridor -> maze -> T3) | written and compiled; not yet run end to end |
| Camera in the loop | renderer + `cam_sim` frame input written; not yet run with a mission |
| Calibration | `C` drive + `logparse.py` / `fit_drive.py` written; not yet tested on a simulated log |
| Design 4 | in the simulator; ahead of Design 3 on Trial 1; Trial 3 equal; maze has twice the turning slack (24 vs 13 mm a side) |

Bugs found today (all fixed):
- **ToF cone bias:** the 70° side sensor's nearest return comes from its cone edge, so a parallel wall read as 4.2° off. This affects the real robot too.
- **Wheel speed:** the estimate read 0 whenever the main loop fell behind.
- **Planner budget:** shared between the margins, so the smaller margins were never tried.
- **Camera hits:** stamped into the map as permanent obstacles.
- **Simulator floor markings:** lines and tiles were 1 mm solid steps that trapped the wheels.
- **Simulator jaw shapes:** the jaw collision hulls included their linkage, which trapped the piece.
- **Maze:** 14 separate bugs (see the commit log).

Open, in priority order:
1. **Turn instability.** The `T` test drive's turns end 25-70° off, on older builds too. It also causes the maze's spin-outs. The reverse move after a turn looks suspicious.
2. **Maze reliability** on randomised starts.
3. **Full run `A`** end to end.
4. **Camera-in-the-loop** run, then vision calibration on real photos.
5. **Real-robot measurement session (H5)**, then calibrate and retrain.

---

#### Phase H: Full system in the loop (every sensor, motor and the camera), then system-wide training

##### H0. Inventory of parts and the parameters we assume (fill the measured column during H5)
- First execution step: cross-check this table against the full parts and parameter inventory (BOM in `tools/circuit/shopping.html`, driver constants, simulator constants, rulebook PDF).
- Save it as `plans/parts_and_parameters.md`, with columns: assumed value, file, source, measured value, ±.

| Subsystem | Part (qty) | Parameters the firmware and simulators assume now | Where defined | Source |
|---|---|---|---|---|
| Drive | N20 50:1 + encoder (2), TB6612 | 1400 ticks/rev, top speed 2840 ticks/s, τ 0.08 s driven / 0.15 s coast, no dead zone (stm32_sim), wheel 43.8 mm, track 105 mm | `phys.h:17-20`, `robot_geometry.hpp`, `motion_ctrl.hpp` Params | guess / CAD |
| Wheels | RB0003 (out of stock), 43.8 mm × 19 mm | diameter, width, tyre μ 0.5–1.2 (trainer) | `robot_geometry.hpp kWheelMm`, `motion_bench.cpp:74-90` | CAD / guess |
| Gyro | MPU-6050 (1) | ±500 °/s, 65.5 LSB per °/s, 200 Hz FIFO Z only, 44 Hz DLPF; sim bias 0.53 °/s, noise 3 LSB, delay 3–12 ms (trainer) | `mpu6050.cppm`, `stm32_core.cpp:470-490` | datasheet / guess |
| ToF | VL53L0X (8) | 33 ms budget (30 Hz), valid 15–1800 mm, cone ±12.5°, sim noise ±4 mm, black-cube cap 0.42 m, poses in `kTof` | `vl53l0x.cppm`, `sensing.hpp`, `phys_mujoco.cpp:165-190`, `robot_geometry.hpp` | datasheet / CAD / guess |
| Line sensor | QTR-8RC (1), 8 mm pitch, x = 41.3 + LINE3_DX, z 5.9 mm | RC discharge timing, per-channel normalisation 0–1000, threshold > 100, line width 20 mm (rulebook), sim reflectance per geom colour | `qtr8rc.cppm`, `motion_ctrl.hpp line_offset_mm`, `phys_mujoco` `qtr_reflect` | rulebook / guess |
| Camera | ESP32-CAM + OV3660 (1) | 160×120 RGB565 at ~25 fps; HFOV inconsistent (57°/65°/66°; vertical FOV unknown); height 158.5 mm (CAD) vs 147 mm (gap table); lens 10.5 mm ahead of the tilt axis | `vision_cv.cpp/.hpp`, `camera_app.cpp`, `make_camera.py`, `make_option2_cam.py` | **conflicting** |
| Vision thresholds | — | Hues: red < 18 or ≥ 338, yellow 22–69, green 85–150, blue 195–250. Saturation ≥ 40 %, chroma ≥ 35. Floor black max < 52, white min > 130. Floor ROI cols 6–13 / rows 10–14, ≥ 28 % colour or ≥ 45 % black/white. Line rows 50/68/85 %, threshold 62 % of mean. Blob distance 3900 / span. Gap table `kRowDistCm` | `vision_cv.cpp:16-374` | hand-set, never checked on real images |
| Pan/tilt | SG90 (2) | pan ±90° over 550–2450 µs at 360 °/s; tilt 0–75° over 700–2100 µs at 260 °/s | `servo.cppm kDefaultCal`, `phys_mujoco kServoCal` | guess |
| Arm / grip | MG90S (2) | lift −48…62° over 919–2081 µs at 180 °/s; grip 10…60° over 1060–1940 µs at 240 °/s; jaws 57.6 mm open | same files | guess / CAD |
| Body | Design 3 | 445 g, centre of gravity 26 mm behind the axle; outline rectangles; spin radius 105.6 mm | `export_design3.py`, `robot_geometry.hpp` | CAD + datasheet masses |
| Power | 2×18650, 2S BMS, XL4015 5 V | battery sag (trainer: battery 0.90–1.04) | `motion_bench` | guess |
| Arena | rulebook | cubes 100 mm black, tiles, 20 mm black line, 238 mm corridors, colours (rgba) | `arena_template.xml`, rulebook PDF | rulebook |

##### H1. Camera in the loop (the real vision code sees rendered images)
- **Model:** add a MuJoCo `<camera name="cam_lens">` on the `cam_tilt` body:
  - 10.5 mm ahead of the tilt axis;
  - `fovy` from the OV3660 lens: decide 57° vs 66° horizontal in H5 by photographing a ruler; until then use 62° horizontal, which is 48° vertical at 4:3.
  - It pans and tilts with the jointed mast that already exists.
- **Renderer:** a new `sim/physics/cam_bridge.py` (Python `mujoco.Renderer` at 160×120). It runs alongside `stm32_sim`:
  1. reads the robot's pose from the `SIM_PHYS_TRACE` stream;
  2. renders the frame;
  3. converts it to RGB565 big-endian;
  4. sends it over UDP to `cam_sim`, with the 1–3-frame latency and the 25 fps rate of the real camera.
- **`cam_sim` (`sim/shim/sim_core.cpp esp_camera_fb_get`, line 709):** when `SIM_CAM_FRAMES=udp:<port>`, return the latest received frame instead of the procedural picture.
- **Wiring:** run `cam_sim` with `SIM_STM32=udp` to `stm32_sim`. Then the `$PB` packets reach the STM32 over its real UART path (`vision_uart.cppm`).
- **Remove the ray stand-ins once the bridge works:** in `app_main.cpp:152-165`, `floor_at_cam()` uses `g_pkt.floor_color` and stops using `phys::floor_color_cam`; `cam_scan_ray` goes too. A flag `SIM_CAM=ray|render` keeps the ray mode for fast batch training.
- **Image realism:**
  - floor, tile and cube colours from real photos (H5);
  - Gaussian noise and blur;
  - auto white balance gain jitter;
  - motion blur while the pan servo is moving.
- **Verify:**
  - the rendered floor colour matches the ground-truth cell colour on 500 random poses (confusion matrix);
  - line error against the true line offset;
  - blob distance against the true distance.

##### H2. Vision calibration and tuning (`tools/calib/vision/`)
- **Dataset:** photos and short clips from the real ESP32-CAM, taken with the Studio snapshot / JPEG path, under the arena lighting:
  - each tile colour (red, blue, green, black, white floor);
  - cube and cylinder pieces at 10–60 cm;
  - the 20 mm line at tilt 50°, plus junctions;
  - corridors and walls;
  - a ruler at a known distance, for the FOV and lens distortion k1.
- **Labels:** the tile colour per patch and the piece box; tag them in a simple HTML labeller.
- **Fit:**
  - per-class hue / saturation / brightness thresholds, by maximum-margin search over the labelled pixels;
  - the floor ROI percentages;
  - the line threshold ratio;
  - blob distance constants (distance = K / span from the measured pairs);
  - the gap table `kRowDistCm` from the real height (158.5 mm) and the measured FOV.
- **Output:** `esp32cam/src/vision_params.h`, generated, which replaces the hard-coded constants in `vision_cv.cpp` (one source). Report the accuracy per class on a held-out set.
- **Feed back to the simulator:** use the measured colours as `rgba` in `arena_template.xml`, so the rendered images match the real ones.

##### H3. Line sensor (QTR-8RC) in the loop
- **Real:** per-channel white/black values on the arena floor and the line, using the existing QTR calibration/normalisation in `qtr8rc.cppm`. Log them in `#SEN` (q1..q8).
- **Fit (`tools/calib/fit_qtr.py`):**
  - per-channel gain and offset;
  - noise;
  - the response curve against the distance from the line edge (sensor footprint about 8 mm, height 5.9 mm).
- **Simulator:** `phys_mujoco qtr_reflect` uses the fitted footprint and response, plus per-channel gain/noise (the trainer already randomises qtr_gain 0.75–1.1 and noise 10–60; re-centre those on the measured values).
- **Firmware:**
  - line width 20 mm;
  - junction detection (`Controller::junction()` = 5+ channels dark) checked against real crossings and T-junctions;
  - lost-line handling.
- **Verify:** the `F` task on the real line against the simulator replay: line error RMS within 1 mm of the prediction.

##### H4. Servos, pan/tilt and the gripper
- **Bench (H5):**
  - the pulse ↔ angle map per servo, with a printed protractor (`kDefaultCal`);
  - speed under no load and with the arm's load;
  - settle time and overshoot;
  - the safe stand's floor clearance (≥ 10 mm).
- **Simulator:**
  - servo joints get the measured slew (deg/s), first-order settle and a dead band. Today they're stiff springs, so they move almost instantly.
  - camera frames are flagged blurred while the pan rate exceeds 60 °/s, and the firmware's `cam_settled` gate is checked against that.
- **Grip physics:**
  - jaw collision boxes become per-jaw meshes or convex hulls; friction from the PLA jaws;
  - pieces: cube 50 mm and cylinder Ø50 mm, 40 g;
  - test `CaptureFSM` (`mission_brain.hpp:886`): approach, lower, close, lift, carry over 1 m including turns.
  - Pass: the piece is held in ≥ 95 % of 50 randomised grabs.

##### H5. Real-robot measurement session (one sitting, about 1.5 h; the checklist goes in `plans/`)
1. `C` drive facing a wall about 70 cm away → `fit_drive.py` (motors, wheel, track, gyro).
2. ToF table: the robot square to a white wall and to a black cube at 50/100/200/400/800 mm, all 8 sensors (rotate the robot) → `fit_tof.py`.
3. QTR: the white floor, the black line and the coloured tiles under the sensor → `fit_qtr.py`.
4. Camera: the H2 photo set, the ruler shot for the FOV, the white-balance ('W') check.
5. Servos: the protractor sweep, the safe stand clearance, and grabbing the cube and the cylinder.
6. `T`, `F`, `R` runs → replay gap report.

Everything lands in `calib/robot_calib.json`, which feeds the firmware (generated `robot_calib.hpp`, `vision_params.h`), stm32_sim (`SIM_CALIB`) and motion_bench (re-centred random ranges).

##### H6. System-wide training (after Trials 1–3 work in the simulator)
- **Inner level (motion_bench + `tune.py`):** controller gains, on the calibrated motor, gyro and line ranges.
- **Outer level (`sim/train/tune_mission.py`, new):**
  - CMA-ES over mission parameters;
  - the simulator firmware reads them from `SIM_MISSION_PARAMS` (JSON) under `PB_SIM`;
  - results are frozen into the generated `control/mission_tuned.hpp` for the real build.
- **Parameters:**
  - Trial 1: cruise speed, curve turn-rate fraction, look-ahead, margins and the extra margin, guard distances;
  - maze: leg speed, wall thresholds 180/260 mm, peek times, arc speed;
  - Trial 3: line speed, junction timing, grab distances (`kSeatedMm`), arm timings;
  - camera: tilt angles, settle times.
- **Scenarios** come from `regress.py`:
  - randomised arenas (`SIM_PHYS_SEED`: cube jitter, maze layouts, board states);
  - sensor and actuator variation around the calibrated values;
  - `SIM_CAM=ray` for speed, with every 5th generation checked with `SIM_CAM=render`.
- **Score:** +1000 fail, +200 contact, +50 stall, + time, + goal error.

---

#### Order and timing (7 → 12 Dec)
1. **Day 1 (7 Dec), done:** Phase 0, A1, E1, E2 tools, B1/B2 written, Trial 1 regression.
2. **Day 2 (8 Dec):**
   - Trial 1 regress green;
   - maze end to end (B), with `regress --mission M`;
   - H1 camera bridge;
   - test `fit_drive` on a simulator `C` log;
   - **H5 hardware session** as soon as the robot can drive.
3. **Day 3 (9 Dec):**
   - Phase C (chaining the trials);
   - H2 vision fit from the H5 photos;
   - H3 line sensor;
   - E3 (calibration loaded everywhere), E4 inner retrain.
4. **Day 4 (10 Dec):** Phase D (Trial 3) with H4 grip physics.
5. **Day 5 (11 Dec):**
   - H6 outer training overnight 10→11 Dec;
   - full-run `A` regress;
   - E5 on the real arena;
   - Phase F;
   - freeze before 12 Dec.

#### Critical files
- `stm32h7/app/control/`: `maze.hpp`, `trial1.hpp`, `mission_brain.hpp` (Lo Shu, `CaptureFSM`), `motion_ctrl.hpp` (velocity mode, Stall usage), `sensing.hpp` (ToF calibration), `robot_geometry.hpp`, new `robot_calib.hpp` and `mission_tuned.hpp`
- `stm32h7/app/app_main.cpp`: missions `A`, `C`, `#SEN` / `#CAM` logging, `g_capture`, start mode
- `sim/stm32shim/`: `phys_mujoco.cpp`, `phys.h`, `stm32_core.cpp` (virtual-clock IWDG and I2C, `SIM_CALIB`, `SIM_PHYS_SEED`, `cam_object`)
- `sim/train/`: `motion_bench.cpp` (calibrated scenarios, `replay`), `tune.py` (outer-level mission tuning)
- `sim/physics/`: `regress.py` (new), `stall_report.py`, `make_world.py` (random maze and board), `scenes.json`
- `tools/calib/` (new): `logparse.py`, `fit_drive.py` (written), `fit_tof.py`, `fit_qtr.py`, `vision/` (labeller + threshold fit)
- Camera in the loop:
  - `sim/physics/cam_bridge.py` (new: MuJoCo renderer → RGB565 → UDP);
  - `sim/shim/sim_core.cpp` (`esp_camera_fb_get` frame injection);
  - `sim/physics/export_design3.py` (the `cam_lens` camera on `cam_tilt`);
  - `esp32cam/src/vision_cv.cpp` + the new generated `vision_params.h`.
- Training: `sim/train/tune_mission.py` (new); `app_main.cpp` / `trial1.hpp` / `maze.hpp` read `SIM_MISSION_PARAMS` under `PB_SIM`, falling back to `mission_tuned.hpp`.
- `plans/full_port_and_training_plan.md` (a copy of this plan)

#### Verification (end to end)
- **Per phase:** `regress.py` per mission with a stored baseline. No metric may get worse. Commit only when it's green.
- **Simulator robustness:** 4 parallel instances give the same metrics as serial runs (step 0.2).
- **Calibration:** `motion_bench replay` of a real log: tick RMS error < 3 % and heading error < 2° over the T task. Then real-robot T/F/R results match the simulator's predictions within those bounds.
- **Camera in the loop:** ≥ 98 % floor-colour agreement with the ground truth over 500 random poses; real `$PB` packets drive the maze tile count, with no ray stand-ins.
- **Vision:** per-class accuracy ≥ 97 % on the held-out real photos; blob distance error < 15 % at 10–60 cm.
- **Line sensor:** real `F` runs against the simulator replay, line RMS within 1 mm.
- **Grip:** ≥ 95 % held over 50 randomised grabs in the simulator; 10/10 on the bench.
- **Final:** full-run `A` ×20 in the simulator at ≥ 95 % success, then on the real arena.

---

<a id="a9"></a>

## A9. Overnight work, 8 Dec 2026 (user asleep): full run until it passes, then the print set

*Source: `firmware/plans/overnight_8dec.md`*


#### Order
1. Full run A in the simulator (Trial 1 -> corridor -> maze -> Trial 3 -> END) until it passes reliably. Each
   change is tested in sequence (no parallel batches; 2 sims per batch).
2. Then: all printed parts in one folder, oriented for the fewest tree supports, sliced in OrcaSlicer (Ender-6,
   PETG, the user's "Ender6 PETG 0.2 - RackLift" settings) and saved as 3MF plates.

#### Log
- Baseline on KATI (stm32_sim, 8 Dec ~00:30): Trial 1 5/6; full run 0/4 (best: piece 8 mm, END 1.6 mm, failed on
  2 maze brushes).
- Fix 1 (planner): 3x3 no-go around a rejected corner; start-turn failures hand over to "drive out first" with its
  own budget; reversing checks keep the robot's heading; a robot touching a cube may slide off it.
- Fix 2 (Red B): the 70 deg ToF measure x against the 238 mm chamber walls; > 20 mm off -> correct and re-approach.
- Fix 3 (maze): spin-centring tolerance from the real spin radius (16 mm on Design 4, was 20-30).
- Fix 4 (maze exit): steer on the exit gap's walls (was a blind 200 mm move).
- Batch fix1 (fixes 1-3): Trial 1 7/8 (seed 6 still the hard one); full run 0/4 but 2 runs completed the whole
  mission and failed only on wall touches (2 and 19).
- Fix 5 (maze): the sideways dog-leg had to share a counter with the along-pull, so after a pull it was skipped and
  the robot spun 39 mm off-centre into a wall. Own counter now.
- Batch fix2 (fixes 1-5): **full run 2/4 strict passes** (0 touches, piece 9-10 mm from target, END 5-6 mm). One run
  finished with 1 touch; one spun 39 mm off-centre (25 deg dog-leg swung the rear into the wall).
- Fix 6 (planner, Trial 1): first straight piece from the start uses the "leaving" test; a last-resort zero-margin
  tier and "drive straight on first" there (a jittered layout left a 180 mm lane as the only way on). All four
  saved stuck maps now get a route (host replay `scratchpad/plantest/pt`).
- Tried: dog-leg angle from body geometry (8-25 deg). Worse (batch fix3 0/4, long shallow reversing legs touched).
  Reverted to 25 deg.
- Fix 7 (maze): trust the wall angle only under 3.5 deg (an 8 deg reading at a wall end steered 12 deg off).
- Print set: `cad/print_kati/` (23 parts oriented for least support, two 220 mm 3MF plates, PRINT_SPEC.md).
- M2 removed: OLED held by 4 M3 x 6 edge clamps (washer + nut under the board edge); servo-bag screws elsewhere.
- Circuits: schematic has the 4 servos and the power chain; wiring map lists the 4 servos as real.
- Batch fix4 (+ wall-angle < 3.5 deg): 0/4 -> reverted. Batch fix5 (maze back to fix2 + planner): 1/4.
- Fix 8 (Trial 1): Red B approached like parking (staging point 175 mm south, facing north, then straight in).
  Trial 1 alone 7/8, ends 14-19 mm from Red B centre (was 25-35). Batch fix6: **2/4**.
- Found: the simulated gyro's bias drifts (warming chip) and the firmware only re-tracks it after 200 ms still; the
  maze heading crept 11 -> 67 deg over 2 min in one run. Tried faster re-track (100 ms window, 0.5 s constant) and
  trusting large wall angles when both walls agree: worse (fix7 1/4, fix8 0/8; Trial 1 looped). Reverted both.
  Open: the bias drift needs a better answer (e.g. re-track only in longer stops, or a wall-based heading fix).
- Fix 9 (maze): the same 'proven open' way stopped twice with no progress -> relocalize to the next cell if that
  matches the walls, else file the wall (one run looped 230 s at one cell).
- Batch fix9 (+ anti-loop relocalize/override): 0/8 -> reverted (it fired on normal stops and filed false walls).
- Reference, 8 runs of the fix6 code (ref6_A): **mission completed correctly 3/8, strict 2/8**. Maze alone (refM):
  correct answer 4/8, strict 0/8. So 4-run batches were too noisy; the maze is the bottleneck.
- Fix 10 (maze): the give-up count (7 leg aborts) was per RUN, never reset; now reset whenever a leg makes progress.
  Fix 11 (maze): centre on the 238 mm exit gap before leaving (a robot 30-70 mm east caught the exit post).
  Maze alone (m1): **correct answer 7/8** (was 4/8), strict 2/8; most finished runs touch 0-3 times.
- Next: lateral drift (robot arrives 34-56 mm off-centre after open cells) drives most remaining touches.
- Batch a1 (full run, fixes 10-11): completed 2/8, strict 1/8 (ref 3/8, 2/8): no change. Trial 3 start still
  scraped the exit in 2 runs: the exit cell's own 90 deg spin skipped the pre-spin centring.
- Fix 12 (maze): centre (along pull / dog-leg) before the exit cell's spin too.
- Fix 13 (maze): a reversing leg that stalled from a cell is retried as turn-round + forwards (one run reversed
  into the same snag 7 times and gave up the maze).
- IMPORTANT for reading these numbers: the same seed plays out differently from batch to batch (host timing ->
  chaotic divergence over a 4-6 minute run). m1 7/8 vs m2/m3 10/20 with near-identical code. Small changes can't be
  judged on 8 runs; only big ones (like the abort-count fix, 4/8 -> 7/8 and 17/28 pooled) are clear.
- **Final (06:30, 12 full runs, final_A): mission completed correctly 6/12 (50%)**, strict zero-touch 1/12.
  Start of night: 1/4; reference after the first fixes: 3/8. Completed runs still brush walls (2-70 samples).
  Remaining failures: 3 maze give-ups (state 8), 2 runs out of time in the maze, Trial 1 touches in 2 layouts.

#### Where to go next (morning)
1. Maze touches: the robot arrives 30-55 mm off-centre after open cells (no side wall to steer by). Options: centre
   on the far wall seen by the 45 deg sensors; a slower, shorter leg in open cells; spin only after centring.
2. Measure on the real robot: gyro bias drift, spin accuracy and wheel slip decide how much of this is real.
3. Use 16-24 runs per comparison (the simulator's batch-to-batch spread is large).

---

<a id="a10"></a>

## A10. KATI (Design 4): parts and the parameters we assume (and what to measure)

*Source: `firmware/plans/parts_and_parameters.md`*


> Design 3 is retired (8 Dec): rows that still say Design 3 apply to Design 4 unless a Design 4 value is given.

Status: **D** datasheet / register setting · **C** CAD · **G** guess · **S** tuned in the simulator (not on the robot) · **R** rulebook.
Fill **Measured** during the hardware session (plan H5); everything measured goes to `calib/robot_calib.json`.
As of 7 Dec nothing below has been measured on the real robot.

#### Problems found while making this list (fix or measure first)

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

#### Drive: GA12-N20 50:1 with Hall encoder (×2, RB0267), TB6612FNG, wheels 43 × 19 mm (RB0003, out of stock)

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

#### Gyro: GY-521 MPU-6050 (main) - GY-9250 MPU-9250/6500 (spare)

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

#### Distance: 8 × VL53L0X (GY-530)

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

#### Line: Pololu QTR-8RC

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

#### Camera: AI-Thinker ESP32-CAM + OV3660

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

#### Servos (50 Hz)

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

#### Body and power

| Parameter | Assumed | Where | Status | Measured |
|---|---|---|---|---|
| Mass | 445 g | `export_design3.py` | C + D masses | scale |
| Centre of gravity | 26 mm behind the axle | same | C | balance point |
| Outline / spin radius | rectangles; 105.6 mm | `robot_geometry.hpp` | C | |
| Bought masses | 2×18650 105 g, carrier + STM32 45, XL4015 15, BMS 6, TB6612 4, OLED 5, joystick 5, MPU 3, wiring 30, wheels 12 each | `export_design3.py:46,54-57,165` | G | |
| Battery | 2S 18650, 2S BMS 20 A, XL4015 5 V for all 5 V loads | BOM | D | voltage under 4-servo load |

#### Arena (rulebook vs simulator)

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

---

<a id="a11"></a>

## A11. Control

*Source: `firmware/stm32h7/app/control/README.md`*

Place PID, odometry, maze/line control, and competition state machine code here.

---

<a id="a12"></a>

## A12. Drivers

*Source: `firmware/stm32h7/app/drivers/README.md`*

Place hardware drivers here (vl53l0x, mpu6050, tb6612, encoder, line_sensor, servo, cam_link).

---

<a id="a13"></a>

## A13. KATI · PeraBots Studio — Team Data_LABS (University of Colombo, Physics Department)

*Source: `firmware/studio/README.md`*


Complete hardware, firmware, and ground-station documentation for **KATI** (our **STM32H743 + ESP32-CAM** autonomous competition robot) and the **C++23 + `raylib`** USB live bench debugger.

---

#### 1. System Architecture

```text
┌─────────────────────────────────────────────────────────────────────────┐
│                       STM32H743VIT6 @ 480 MHz                           │
│                  (Master Decision-Maker & Real-Time)                    │
│  • 1,000 Hz PID Motor Control & Wheel Encoders (Hardware Timers)        │
│  • IR Line Array (ADC+DMA) + VL53L0X ToF Sensors (I2C1)                 │
│  • Maze Solver, Competition State Machine & Gripper Servos              │
└───────────────────────────────▲─────────────────────────────────────────┘
                                │ 3-Wire UART (3.3V Direct, 115200 baud)
                                │ $PB,<stage>,<obj_dx>,<line_err>,<line_w>,<found>\n
┌───────────────────────────────┴─────────────────────────────────────────┐
│                ESP32-CAM (OV3660 3MP + 4 MB PSRAM + SD)                 │
│                     (Dedicated Vision Coprocessor)                      │
│  • Core 0: On-Board HSV Color Object + Path Line Detection (~30 Hz)     │
│            OV3660 Green-Cast White Balance + Live Resolution Switching  │
│  • Core 1: USB Debug JPEG Stream (460800 baud) + microSD Photo/Video    │
└───────────────────────────────▲─────────────────────────────────────────┘
                                │ Single USB Cable (Bench Debug Only — Mac stays on Wi-Fi)
┌───────────────────────────────┴─────────────────────────────────────────┐
│              PeraBots Studio (macOS C++23 Modules + raylib)             │
│  • Zero-CPU kernel kqueue USB auto-detection                            │
│  • Hardware Apple ImageIO JPEG decoding + Phosphor Icons + SF Pro       │
│  • Live ROI/Path overlay, Flash PWM control, WB Calibration, SD Capture │
└─────────────────────────────────────────────────────────────────────────┘
```

---

#### 2. Project Folders

| Folder | Purpose | Toolchain |
| :--- | :--- | :--- |
| `/Users/kenura/projects/perabots/stm32h7/` | STM32H743VIT6 480 MHz firmware (C++23 modules) | CMake + Ninja + `gcc-arm-embedded` + OpenOCD |
| `/Users/kenura/projects/perabots/esp32cam/` | ESP32-CAM Dual-Core on-board vision + ESP-NOW | `arduino-cli` (`esp32:esp32:esp32cam`) |
| `/Users/kenura/projects/perabots/espnow-dongle/` | ESP32U wireless USB dongle (`24 Mbps` ESP-NOW → `921600` USB) | `arduino-cli` (`esp32:esp32:esp32`) |
| `/Users/kenura/projects/perabots/studio/` | Native macOS live USB/wireless debugger (C++23 modules + `raylib 6.0`) | `xmake` + Homebrew LLVM |
| `/Users/kenura/projects/perabots/pcb/` | KiCad 10 carrier PCB + 3D CNC/UV/Etch viewers | KiCad 10 + Python Three.js |
| `~/esp/esp-idf` | Official ESP-IDF `v5.4.5` (`xtensa-esp-elf-g++ 14.2`) | `get_idf` / `idf.py` |

---

#### 3. Wiring & Pinouts

##### ESP32-CAM ↔ STM32H743 (3-Wire Direct 3.3 V UART)
*(Because the microSD card runs in 1-bit `SD_MMC` mode, `GPIO 13` and `GPIO 12` are free!)*

| ESP32-CAM Pin | STM32H743 Pin | Notes |
| :--- | :--- | :--- |
| `GPIO 13` (`Serial2 TX`) | `USART RX` | Streams `$PB,<stage>,<obj_dx>,<line_err>,<line_w>,<found>\n` @ `115200` baud |
| `GPIO 12` (`Serial2 RX`) | `USART TX` | Optional commands from STM32 *(must not be pulled HIGH at ESP32 boot)* |
| `GND` | `GND` | Common ground |
| `5V` | Regulated `5V` | **Never** power DevEBox STM32 via external 5V and Mac USB simultaneously |

##### DevEBox STM32H743VIT6 Verified Onboard Pins
- **User LED `D2`:** `PA1` (active-LOW)
- **Buttons:** `K1 = PE3`, `K2 = PC5`
- **Clock:** `480 MHz` (`VOS0`, 25 MHz HSE, `HCLK = 240 MHz`, `APB = 120 MHz`, ICache + DCache ON)

##### ESP32-CAM Hardware Notes
- **Camera Sensor:** `OV3660` (`PID 0x3660`, 3 MP)
- **MAC Address:** `58:2a:bd:79:06:90`
- **White Flash LED:** `GPIO 4` (PWM `5 kHz`, initialized *after* `SD_MMC.begin()` — default ON at `LOW` ~18% fill)
- **Status LED:** `GPIO 33` (active-LOW, rear red LED)
- **SD Card:** 1-bit `SD_MMC` mode (`FAT32`), saves to `/run_XXXX/photo_XXXX.jpg` and `/run_XXXX/video_XXXX.mjpeg`

---

#### 4. Quick Commands (`fish` & `zsh` compatible)

##### A. Build, Flash & Launch ESP32-CAM + PeraBots Studio
```fish
# 1. Compile ESP32-CAM firmware
arduino-cli compile --fqbn esp32:esp32:esp32cam ~/projects/perabots-esp32cam

# 2. Flash ESP32-CAM (close PeraBots Studio first so port isn't busy!)
arduino-cli upload -p /dev/cu.usbserial-110 --fqbn esp32:esp32:esp32cam ~/projects/perabots-esp32cam

# 3. Build & launch native C++23 + raylib Studio
cd ~/projects/perabots-studio && xmake && xmake run

# One-liner: flash ESP32-CAM then immediately open Studio
arduino-cli upload -p /dev/cu.usbserial-110 --fqbn esp32:esp32:esp32cam ~/projects/perabots-esp32cam && cd ~/projects/perabots-studio && xmake run
```

##### B. PeraBots Studio Controls & Shortcuts

| Key / Button | Serial Byte | Action |
| :--- | :---: | :--- |
| **`P`** / `Photo [P]` | `'P'` | Save current JPEG frame to microSD (`/run_XXXX/photo_XXXX.jpg`) |
| **`V`** / `Video [V]` | `'V'` | Record 30-frame MJPEG clip to microSD (`/run_XXXX/video_XXXX.mjpeg`) |
| **`F`** / `Flash` | `'F'` | Cycle white Flash LED PWM: **`LOW` (18% Fill) → `HIGH` (100%) → `OFF`** |
| **`W`** / `WB Cal [W]` | `'W'` | Gray-World White Balance calibration (aim at white paper/arena floor to cancel OV3660 green cast) |
| **`R`** / Resolution pill | `'R'` | Cycle live resolution: **`160×120` (Fast)** → **`240×240` (Balanced)** → **`320×240` (Sharp)** |
| **`1` / `2` / `3`** | `'1'`/`'2'`/`'3'` | Jump directly to `160×120`, `240×240`, or `320×240` |

Convert saved `.mjpeg` clips from the SD card to `.mp4` on Mac:
```fish
ffmpeg -framerate 10 -i video_0001.mjpeg -c:v libx264 -pix_fmt yuv420p video_0001.mp4
```

##### C. STM32H743 Firmware (ST-Link V2 + OpenOCD)
```fish
cd ~/projects/perabots-stm32h7
make build    # CMake + Ninja C++23 modules build
make flash    # Build + flash & verify via ST-Link V2
make test     # Live hardware self-test (480 MHz clock, SysTick, PA1 LED, voltage)
make probe    # Probe STM32H743 over SWD
make reset    # Reset MCU
```

##### D. ESP-IDF `v5.4.5` (Optional Native SDK)
```bash
# In zsh:
get_idf
idf.py --version

# In fish:
bass source ~/esp/esp-idf/export.sh   # or launch zsh: zsh -c 'source ~/esp/esp-idf/export.sh && idf.py ...'
```

##### E. Generate VS Code / `clangd` Autocomplete for `perabots-studio`
```fish
cd ~/projects/perabots-studio && xmake project -k compile_commands
```

---

#### 5. USB Binary Frame Protocol (`460800` baud)

Used between ESP32-CAM Core 1 and `perabots-studio` (`src/protocol.cppm`):

| Offset | Size | Field |
| :--- | :---: | :--- |
| `0` | 4 B | Magic sync header: `0xAA 0x55 0xFE 0xED` |
| `4` | 2 B | `meta_len` (`uint16_t`, little-endian) |
| `6` | 4 B | `jpg_len` (`uint32_t`, little-endian) |
| `10` | `meta_len` | UTF-8 JSON metadata (computed on-board by ESP32 Core 0) |
| `10 + meta_len` | `jpg_len` | Raw JPEG image bytes |

---

<a id="a14"></a>

## A14. KATI (PeraBots, Design 4 "Pocket"): 3D print job

*Source: `print_kati/PRINT_SPEC.md` (identical copy: `firmware/cad/print_kati/PRINT_SPEC.md`)*


One complete robot is 23 printed parts, one of each file. Every part is already **oriented for printing**: the flat
face is on the bed and the part is turned for the least support. **Do not re-orient or "auto-orient" the parts.**

| Folder | What |
|---|---|
| `plates/plate_1.3mf`, `plates/plate_2.3mf` | The 23 parts packed on two 220 x 220 mm plates (fits most printers). Open in OrcaSlicer, Bambu Studio, PrusaSlicer or Cura. `plate_N.png` = top view. |
| `plates/all_parts_oriented.3mf` | All 23 parts, oriented, not arranged (arrange them on your own bed size) |
| `stl/KATI_NN_*.stl` | The same parts one by one, oriented |
| `parts.json` | Per part: size, bed contact area, remaining support area |
| `KATI_assembled_reference.3mf` | Reference only, do not print from it: the 23 printed parts where they sit in the assembled robot |

#### Material and settings (any printer with a 0.4 mm nozzle)

| Setting | Value | Why |
|---|---|---|
| Material | **PETG** (PLA+ acceptable) | Arm, gears and motor mounts take load and heat from motors |
| Nozzle / layer height | 0.4 mm / **0.20 mm** (0.16 mm for plate 2 if time allows: gears, jaws) | |
| Walls | **4** | Screws self-tap into 2.5-2.6 mm pilot holes: walls must reach the thread |
| Top / bottom layers | 5 / 4 | |
| Infill | **40 % gyroid** (50 % for 08 pedestal, 11 wrist, 14-15 gears if set per part) | |
| Supports | **Tree, auto, threshold 38 deg** | Most parts need none (table below) |
| Brim | **5 mm** on 18/19 jaws, 08 pedestal, 22 camera case (tall, small footprint); 13 pinion | |
| XY hole / contour compensation | **0** (off) | Clearances are already designed in: motor cradles +0.25 mm, pilots for self-tapping M3 |
| Elephant-foot compensation | 0.1-0.15 mm | Keeps the bottom edges of the cradles and base slots to size |
| Scale | **100 %** | All units are millimetres |

#### Parts and supports

| # | Part | Size (mm) | Support needed |
|---|---|---|---|
| 01 | base | 111 x 96 x 32 | yes (inside the vertical bay, ~17 cm2) |
| 02 | electronics deck | 103 x 90 x 12 | no (tiny) |
| 03 | electronics spine | 85 x 12 x 42 | no (tiny) |
| 04 | top cover (roof down) | 69 x 90 x 73 | yes (~8 cm2, side tab holes and inside shelf) |
| 05, 06 | motor cradle L, R | 32 x 18 x 13 | no (tiny) |
| 07 | caster mount | 21 x 37 x 10 | no (tiny) |
| 08 | arm pedestal | 26 x 41 x 53 | yes, small (~1 cm2) |
| 09, 10 | boom lower (servo), boom upper | 38 x 9 x 15 | no |
| 11 | wrist | 47 x 70 x 24 | yes (~5 cm2) |
| 12 | hand top bridge | 27 x 30 x 6 | no (tiny) |
| 13 | hand pinion 12T | 14 x 14 x 7 | no |
| 14, 15 | hand gear L, R 20T | 41 x 22 x 5 | no |
| 16, 17 | hand idler link L, R | 34 x 8 x 3 | no |
| 18, 19 | jaw L, R | 34 x 14 x 52 | no (tiny); brim |
| 20 | camera pan base | 22 x 35 x 19 | no |
| 21 | camera pan-tilt yoke | 66 x 36 x 39 | yes (~2.5 cm2) |
| 22 | camera case | 23 x 32 x 52 | yes, small (~2 cm2); brim |
| 23 | camera cover | 34 x 48 x 6 | no |

"tiny" = a few small overhangs (hole tops, chamfers) under 0.7 cm2 that print fine as bridges; auto supports may still
add a few small trees there, which is fine.

#### Estimate

About **220 cm3 of solid part**; at 4 walls and 40 % infill roughly **190-220 g of PETG** including supports (one 1 kg
spool is plenty, with spare for reprints). Expect about 8-11 h for plate 1 and 6-8 h for plate 2 on a typical
bed-slinger at standard speeds (faster on a Bambu/Klipper printer).

#### After printing

- Remove supports from 01 base, 04 top cover, 11 wrist, 21 yoke, 22 camera case; clean the holes with a 2.5 mm drill
  by hand if a pilot hole is closed.
- 05/06 motor cradles: the N20 motor should slide in by hand. If tight, sand lightly; do not force.
- Hardware: M3 only (see `tools/circuit/shopping.html`); servo tabs, horns and the hand pinion use the screws that come
  in each servo's bag.

Generated 8 Dec 2026 from `cad/chassis_optimized` (make_option4_compact.py and the shared camera / hand parts); the
orientation search tried 24 axis-aligned and the natural resting poses of each part and kept the one with the least
support area (weighted by height), with at least 25 mm2 on the bed.

---

<a id="part-b"></a>

# Part B — Scripts and build files

Files with identical content (the `chassis*` folders are mirrored under `firmware/cad/`) are listed once.

## `./`

| File | What it does |
|---|---|
| `Makefile` | PeraBot STM32H743VIT6 firmware   make          build build/perabot_h7.elf / .hex / .bin   make flash    upload through the ST-Link with OpenOCD   make clean |

## `chassis/`

| File | What it does |
|---|---|
| `analyze_mass.py` *(copy: `firmware/cad/chassis/analyze_mass.py`)* | Real mass distribution, Center of Gravity (CoG), wheel loads, and inertia analyzer. |
| `check_collisions.py` *(copy: `firmware/cad/chassis/check_collisions.py`)* | Full pairwise 3D collision checker for the robot chassis, claw, and camera. |
| `fasteners.py` *(copy: `firmware/cad/chassis/fasteners.py`)* | Screws, nuts and standoffs as simple solids, for the hardware view and the fastener list. Each helper returns a Manifold in robot coordinates. |
| `layouts.py` *(copy: `firmware/cad/chassis/layouts.py`)* | Electronics layout of the robot: where each bought module sits, and the holes it needs. |
| `make_camera.py` *(copy: `firmware/cad/chassis/make_camera.py`)* | Tilting camera: the whole ESP32-CAM (OV3660) turns on an SG90 tilt servo. |
| `make_chassis.py` *(copy: `firmware/cad/chassis/make_chassis.py`)* | 3D-printable chassis for the final_robot_8s build, for import into Tinkercad. |
| `make_circuit_page.py` *(copy: `firmware/cad/chassis/make_circuit_page.py`)* | Builds the carrier PCB circuit page from the same CAD model the robot viewer uses. |
| `make_claw.py` *(copy: `firmware/cad/chassis/make_claw.py`)* | Claw and lift for the printed chassis (low-cost build: MG90S lift, 2 x SG90 fingers). |
| `make_top_cover.py` *(copy: `firmware/cad/chassis/make_top_cover.py`)* | Top cover: a printed hood over the electronics deck, so nobody can poke the boards (bus trips, pit area). |
| `make_viewer.py` *(copy: `firmware/cad/chassis/make_viewer.py`)* | Interactive 3D view of the assembled robot: robot_assembly.html. |

## `chassis_optimized/`

| File | What it does |
|---|---|
| `fea_engine.py` *(copy: `firmware/cad/chassis_optimized/fea_engine.py`)* | Genuine 3D 8-node hexahedral (H8) Linear Elastic FEA + SIMP Sensitivity Engine. |
| `make_optimized.py` *(copy: `firmware/cad/chassis_optimized/make_optimized.py`)* | FEA-guided, FDM-printable topology-optimized chassis, claw, and camera parts. |
| `make_optimus_gripper.py` *(copy: `firmware/cad/chassis_optimized/make_optimus_gripper.py`)* | Optimus-style Geared 4-Bar Parallel Gripper (drop-in replacement for PeraBots 2026). |
| `make_option2_cam.py` *(copy: `firmware/cad/chassis_optimized/make_option2_cam.py`)* | Option 2: Centered Backhoe 4-Bar Boom + Compact Optimus Wrist + Top Motorized-Tilt Camera. |
| `make_option3_slim.py` *(copy: `firmware/cad/chassis_optimized/make_option3_slim.py`)* | Design 3: Production-Grade Ultra-Slim 124 mm Mars Rover with INWARD-TUCKED Front Claw! |
| `make_option4_compact.py` *(copy: `firmware/cad/chassis_optimized/make_option4_compact.py`)* | Design 4: Ultra-Compact "Pocket Rover" (108 mm tire-to-tire, base print 111 x 96 mm, ~154 mm stowed). |
| `make_top_cover_opt.py` *(copy: `firmware/cad/chassis_optimized/make_top_cover_opt.py`)* | Topology-optimized top cover (FEA-guided, like the rest of chassis_optimized/). |
| `make_viewer_tabs.py` *(copy: `firmware/cad/chassis_optimized/make_viewer_tabs.py`)* | Generates chassis_optimized/robot_assembly.html with TWO interactive tabs: 1. Normal — original validated chassis from chassis/ 2. Topology Optimized — FEA stress-tested & topology-optimized parts from chassis_optimized/ |
| `run_cover_fea.py` *(copy: `firmware/cad/chassis_optimized/run_cover_fea.py`)* | FEA check of the top cover, plain vs topology-optimized (H8 voxel FEA, fea_engine.py). |
| `run_fea_validation.py` *(copy: `firmware/cad/chassis_optimized/run_fea_validation.py`)* | Complete 7-Phase Mechanical Engineering Validation & Topology Optimization Report. |
| `run_lift_drive_fea.py` *(copy: `firmware/cad/chassis_optimized/run_lift_drive_fea.py`)* | One-sided lift drive check: only the LEFT lower lift link is driven (MG90S); the right links are free hinges, which can only push along their own length. So the hand's weight on the right half crosses the Optimus base plate to the left ear. Worst case modelled here: the left ear pivots hold everything, the right ear carries nothing. 3 g bump, hand + 50 g block. |

## `firmware/`

| File | What it does |
|---|---|
| `ota_flash.py` | PeraBots 2026 — Wireless Dual-Chip OTA Flasher (ESP32-CAM & STM32H743) Streams firmware over USB (921600) -> ESP32U Dongle -> ESP-NOW (24 Mbps) -> Robot! |
| `xmake.lua` | Unified xmake workspace for PeraBots 2026 (zero nested xmake calls) |

## `firmware/cad/chassis_optimized/`

| File | What it does |
|---|---|
| `compare_options.py` | Option 1 (current build: two side lift arms, low tilt camera) vs Option 2 (Mars Rover: centred backhoe boom, pan-tilt mast camera), measured from the models: mass, centre of gravity, tipping limits, servo lift capacity, lift height / reach, camera floor visibility, height. |
| `run_option2_audit.py` | Full collision audit of Option 2 (Mars Rover: centred backhoe boom + pan-tilt mast), built from make_option2_cam.py, against everything else on the robot. |

## `firmware/esp32cam/`

| File | What it does |
|---|---|
| `Makefile` | (no description in file) |
| `view_esp32cam_usb.py` | PeraBots ESP32-CAM USB Live Viewer & Maturity Color Debugger - Connects directly over USB Serial at 460800 baud (zero Wi-Fi disconnect!) - Pure Python stdlib (no pyserial or Flask needed) - Serves a live browser dashboard at http://127.0.0.1:8895/ |
| `xmake.lua` | (no description in file) |

## `firmware/espnow-dongle/`

| File | What it does |
|---|---|
| `Makefile` | (no description in file) |
| `xmake.lua` | (no description in file) |

## `firmware/pcb/`

| File | What it does |
|---|---|
| `view_cnc_uv_drill_3d.py` | PeraBots Lab Tool - Lean Modular Single-2020 OpenBuilds V-Slot Desktop PCB Machine. |
| `view_etch_bath_3d.py` | PeraBots Lab Tool - 3D Viewer of 3 Ferric Chloride (FeCl3) PCB Etching Bath Options. |
| `view_pcb_3d.py` | PeraBots 2026 - Interactive Three.js 3D CAD Viewer (RackLift5 Style). |
| `view_uv_box_3d.py` | PeraBots 2026 - DIY UV PCB Exposure Box 3D CAD Viewer (RackLift5 Style). |

## `firmware/sim/`

| File | What it does |
|---|---|
| `simrun.py` | PeraBots SIL orchestrator: runs the REAL ESP32-CAM + ESP32U dongle firmware as macOS processes (built by `xmake build -P sim`) under real-world constraints, injects faults, and checks that the system always recovers. |
| `suite.py` | PeraBots SIL full test suite: runs every simrun scenario back-to-back against a frozen snapshot of the simulator binaries (rebuilding while the suite runs can't change what is being tested). |
| `xmake.lua` | PeraBots SIL: real firmware compiled for macOS against the hardware shim (sim/shim) |

## `firmware/sim/cloud/`

| File | What it does |
|---|---|
| `ab_cloud.py` | A/B tests on Modal: every run of every arm in parallel (one container each), same seeds per arm. |
| `ab_events.py` | Per-situation counts for a cloud A/B (sim/out/cloud/NAME/*.json with 'events' logs): the guard rails' targets. |
| `heading_eval.py` | Heading / position truth per arm (simulator truth lines at every maze sense): median \|heading error\|, share > 10 deg, runs that got lost (position error > 150 mm), snap refusals (guard rail H), correct answers, touches. |
| `lost_eval.py` | Where does the robot get lost? From the simulator truth at every maze sense (believed vs true axle position), find each moment the position error first goes from < 60 mm to > 150 mm, and rank the maze actions logged just before it. |
| `modal_regress.py` | KATI simulator runs on Modal (modal.com): the same firmware + MuJoCo simulator as sim/physics/regress.py, built for Linux in a container, one simulated run per container, hundreds in parallel. |
| `modal_train.py` | Train the touch-risk models on Modal (a big CPU box): EBM (explainable, additive) with and without pairwise interactions, boosted trees, logistic regression. Scored leave-runs-out (5 folds by run). The additive EBM is also fitted on everything and exported as lookup tables (bin edges + scores per feature) for the STM32. |
| `reloc_eval.py` | Guard rail 2d scorecard: every grid re-localization vs the simulator's truth (sim/out/cloud/NAME/*.json). |
| `t3_summary.py` | Trial 3 / full-mission scorecard for a cloud A/B (sim/out/cloud/NAME/*.json, mission A): maze right, reached Trial 3, right target, piece placed (< 40 mm), board untouched, END reached, whole run clean. |

## `firmware/sim/physics/`

| File | What it does |
|---|---|
| `cam_bridge.py` | Camera in the loop: render what the robot's ESP32-CAM sees in the MuJoCo arena and send it to the simulated ESP32 (sim/bin/cam_sim), which runs the REAL camera code (esp32cam/src/vision_cv.cpp) on it and sends its $PB packets to the simulated STM32 over the UART - like the real wiring. |
| `export_design3.py` | Design 3 "Slim" (124 mm) for the physics simulator: the real CAD parts with their masses -> MuJoCo. |
| `export_design4.py` | Design 4 "Pocket" (108 mm) for the physics simulator: the same exporter as Design 3 (export_design3.py), fed with cad/chassis_optimized/make_option4_compact.py through a small adapter (Design 4 names its parts compact_* / *4 where Design 3 has slim_* / *3; the arm, wrist, jaws and camera head are the same parts). |
| `export_visual_robot.py` | Exports full-detail multi-colored Option 2: Mars Rover visual + SOLID physical collision model for MuJoCo (`perabots_visual.xml`). |
| `flat_model.py` | The robot on a plain floor: perabots_visual.xml with the arena taken out, plus four maze test cells far away. |
| `make_world.py` | Step 1 of 2 for the physics world: the official arena + the robot's frame (wheels, caster, sensor sites). |
| `preview_3d.py` | Live 3D MuJoCo Physics Preview running your REAL PeraBots_UC submission algorithms! |
| `regress.py` | Regression / batch runner: OUR firmware (sim/bin/stm32_sim) on many seeded worlds, in parallel, no video. |
| `scan_map.py` | 3D 'lidar' map of simulated runs: what KATI's 8 ToF distance sensors and its camera saw, replayed from the trace. |
| `stall_report.py` | Watch every place the robot gets stuck: run OUR firmware (sim/bin/stm32_sim) on a mission in the MuJoCo arena, find the stalls, render a clip of each, and write one page. |
| `touch_analysis.py` | Every wall touch in a set of maze runs: WHICH part of the robot, DURING which motion, WHERE (maze cell). |

## `firmware/sim/train/`

| File | What it does |
|---|---|
| `touch_features.py` | Touch-risk features, done properly (v2), from the firmware's own log - only what the robot itself knows. |
| `touch_rules.py` | What is different about the moments just before a wall touch? Mine the simulator logs for rules. |
| `tune.py` | Tune the robot's motion controller with CMA-ES on randomised MuJoCo scenarios. |
| `tune_maze.py` | Maze parameter search for KATI: random search over a grid + successive halving (Hyperband-style). |

## `firmware/stm32h7/`

| File | What it does |
|---|---|
| `Makefile` | (no description in file) |
| `debug_qtr.py` | Standalone CLI check of live STM32H743 DWT, PE6 (IR), and QTR-8RC raw values (works from any folder!). |
| `monitor_ir.py` | Live STM32H743 QTR-8RC 8-Channel IR Sensor Monitor over ST-Link V2 (OpenOCD TCL). |
| `test_board.sh` | (no description in file) |
| `xmake.lua` | (no description in file) |

## `firmware/studio/`

| File | What it does |
|---|---|
| `xmake.lua` | Use Homebrew LLVM for full C++23 module support (clang-scan-deps) |

## `firmware/tools/calib/`

| File | What it does |
|---|---|
| `fit_drive.py` | Fit the drive model to a calibration drive ('C' task) from the robot's SD card. |
| `logparse.py` | Read the robot's SD-card log (LOG*.CSV) into per-task tables. |

## `firmware/tools/circuit/`

| File | What it does |
|---|---|
| `add_nav.py` | Insert / refresh the shared page switcher in the circuit pages (idempotent). Run: python3 add_nav.py *.html |

## `firmware/tools/tinyml/`

| File | What it does |
|---|---|
| `train_adas_mlp.py` | Train KATI's TinyML Collision-Risk, Residual-Steer & Same-Area Anti-Stall MLP (12 -> 24 -> 16 -> 3, 755 weights, ~3 KB Flash, ~12 us @ 480 MHz) and export stm32h7/app/control/adas_mlp.hpp (zero external dependencies). |
| `train_vision_mlp.py` | Train KATI's TinyML Vision Colour Classifier (9 -> 16 -> 5 MLP, 229 weights, < 1 KB Flash) and export a zero-dependency C++ header: esp32cam/src/vision_mlp.hpp. |

## `robot_3d_model/`

| File | What it does |
|---|---|
| `make_robot.py` | Generate a printable toy-robot STL for import into Tinkercad. |

## `tools/`

| File | What it does |
|---|---|
| `ir_log.py` | Live log of the IR bar ADC values, read from the running STM32 over the ST-Link. |


---

<a id="part-c"></a>

# Part C — Build, flash, run and test commands

Collected from the root `Makefile`, `firmware/xmake.lua` (and the per-board `xmake.lua` / `Makefile` files) and `firmware/README.md`. Run `xmake` commands from `firmware/` unless noted. Serial port names are examples from the Mac setup; use your own (`ls /dev/cu.*` on macOS).

## C1. Tool setup (macOS)

```sh
brew install xmake uv node cmake ninja llvm raylib arduino-cli open-ocd
arduino-cli core install esp32:esp32
xmake build stm32h7              # should say "build ok"
cd studio && xmake build -P .    # should say "build ok"
```

Optional short name for the 3D/CAD scripts (fish shell):

```fish
alias cadpy 'uv run --with manifold3d --with numpy --with matplotlib --with scipy python'
funcsave cadpy
```

## C2. Firmware build (all three boards)

| Do this | Command |
|---|---|
| Build the STM32 code | `xmake build stm32h7` |
| Build the camera code | `xmake build esp32cam` |
| Build the dongle code | `xmake build espnow_dongle` |
| STM32 with the plain top-level Makefile (arm-none-eabi-gcc) | `make` → `build/perabot_h7.elf / .hex / .bin` |
| STM32 with CMake + Ninja | `cd firmware/stm32h7 && make build` |
| Clean | `make clean` (root) · `cd firmware/stm32h7 && make clean` |

## C3. Flash

| Do this | Command |
|---|---|
| STM32 via ST-Link (xmake) | `xmake flash stm32h7` |
| STM32 via ST-Link (root Makefile, OpenOCD) | `make flash` |
| STM32 via ST-Link (`firmware/stm32h7/Makefile`) | `make flash` |
| STM32 over USB DFU | `cd firmware/stm32h7 && make dfu` |
| Camera over USB board | `xmake flash -p /dev/cu.usbserial-110 esp32cam` |
| Dongle | `xmake flash dongle -p /dev/cu.usbserial-5` |
| Probe the flash / reset the chip | `cd firmware/stm32h7 && make probe` · `make reset` |

## C4. Wireless update (no cable)

| Do this | Command |
|---|---|
| STM32 over the air (via ESP32-CAM, Bank 2) | `xmake ota stm32` |
| Camera over the air | `xmake ota esp` |
| Same through the stm32h7 Makefile | `make ota` · `make ota-esp` (note: its path to `ota_flash.py` is hard-coded to `/Users/kenura/projects/perabots/`; edit it on another machine) |

## C5. Tools, tests and monitors

| Do this | Command |
|---|---|
| Open PeraBots Studio | `xmake studio` (or `cd studio && xmake run -P .`; always pass `-P .` inside `studio/`) |
| Board self-test (needs a built ELF) | `cd firmware/stm32h7 && make test` (runs `test_board.sh`) |
| Live IR sensor monitor | `cd firmware/stm32h7 && make ir` · `python3 tools/ir_log.py` |
| Camera USB viewer | `python3 firmware/esp32cam/view_esp32cam_usb.py` |

## C6. Simulator (no robot needed)

| Do this | Command |
|---|---|
| Normal run with faults thrown at it | `xmake sim` |
| Wireless-update scenarios | `xmake sim -- --scenario ota` |
| One-hour soak | `xmake sim -- --duration 3600` |
| Today's real link (no dongle antenna) | `xmake sim -- --rssi -83` |
| Watch it live in Studio | `xmake sim -- --studio --scenario clean` |
| Physics on, flat floor (MuJoCo) | `xmake sim -- --scenario clean --physics` |
| Physics in the real arena (`start`, `line`, `maze`, `piece`, `open`) | `xmake sim -- --scenario clean --physics open` |
| Full test suite (~21 min) | `python3 sim/suite.py` |
| Build the motion trainer | `xmake build -P sim motion_bench` |
| Train PID / LQR (~45 min each) | `uv run --with cma --with numpy python sim/train/tune.py pid` · `... tune.py lqr` |
| Score on 1000 new scenarios and write firmware numbers | `uv run --with cma --with numpy python sim/train/tune.py compare` |
| 3D replay of a trained run | `uv run --python 3.12 --with mujoco mjpython sim/physics/preview_3d.py --demo lqr --task grid --seed 3` |
| Same, saved as a video | `uv run --python 3.12 --with mujoco python sim/physics/preview_3d.py --demo lqr --task curve --video demo.mp4` |

Each run saves its logs in `sim/out/<date_time>/` (about 2 MB each); remove old ones with e.g. `rm -rf sim/out/20261205_*`.

## C7. CAD and 3D model rebuild (about 5 minutes in this order)

```fish
cd cad/chassis_optimized
cadpy make_optimized.py          # printable parts
cadpy make_optimus_gripper.py    # the hand + its checks
cadpy make_option2_cam.py        # Option 2 parts (only if you use Option 2)
cadpy make_viewer.py             # rebuild the 3D viewer page
```

Physics world (arena and robot), from `cad/chassis`:

```fish
cadpy ../../sim/physics/make_world.py            # arena
cadpy ../../sim/physics/export_visual_robot.py   # robot
```

## C8. On this Windows machine

None of the above has been run here. `xmake` is not installed and the simulator needs LLVM/clang, so `xmake sim` fails; WSL2 is enabled but has no Linux distribution yet. Viewing the 3D model works today: open `chassis_optimized/robot_assembly.html` in a browser.
