<div align="center">

# 🤖 KATI — Autonomous Competition Robot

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

### ✨ Meet KATI at a Glance

| Subsystem | KATI Specification (Design 4 "Pocket") |
|---|---|
| **Footprint & Agility** | `168.5 × 108.0 × 177.5 mm` (`90 mm` slim body, `89 mm` wheel track, `189.7 mm` turning circle in `238 mm` maze cells) |
| **Compute** | **STM32H743VIT6** (`480 MHz`, C++23 modules) real-time master + **AI-Thinker ESP32-CAM (`OV3660`)** classical-CV coprocessor |
| **Perception** | `8× VL53L0X` ToF laser ring, `MPU-6050` 200 Hz FIFO gyro (`MPU-6500/9250` spare supported), `MD0167` 8-channel IR line array, pan-tilt camera mast |
| **Manipulation** | Geared 4-bar **Optimus Hand** gripper (`MG90S` lift + `SG90` jaws) with `0.0 mm³` laser-cone blockage |
| **Cockpit & Diagnostics** | Flush roof `0.96"` OLED, `5050` SMD RGB status LED, 5-way joystick, **PeraBots Studio** macOS bench debugger, **AES-128 ESP-NOW** wireless dual-chip OTA |

---

## 👋 Start here: the friendly how-to

Everything you need day to day, in plain words. Copy a command, paste it in the terminal, done.
All paths are from the project folder `~/projects/perabots`.

### 0a. What to install (new Mac or a new teammate)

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

### 0. One-time setup (saves a lot of typing)

The 3D scripts need a few Python libraries. `uv` fetches them for you, but the command is long, so make a
short name for it once. In **fish**:

```fish
alias cadpy 'uv run --with manifold3d --with numpy --with matplotlib --with scipy python'
funcsave cadpy
```

In **zsh/bash** put this line in `~/.zshrc` instead:
`alias cadpy='uv run --with manifold3d --with numpy --with matplotlib --with scipy python'`

From now on `cadpy some_script.py` runs any 3D script. (All commands below use it.)

### 1. Just looking at things (nothing to install)

Every page opens in your browser and has the same orange page bar at the top, so you can hop between them.

| What | Open this file |
|---|---|
| 3D robot (spin it, explode it, move the arm, tick "Top cover" off to see inside, "Option 2" tab for the Mars Rover) | `cad/chassis_optimized/robot_assembly.html` |
| Wiring map | `tools/circuit/index.html` |
| Schematic (click a wire to see where it goes) | `tools/circuit/schematic.html` |
| Dot-board layout (hole by hole) | `tools/circuit/perfboard.html` |
| Shopping list (tick what you bought) | `tools/circuit/shopping.html` |

```fish
open cad/chassis_optimized/robot_assembly.html     # or double-click the file in Finder
```

After you rebuild something, press **Cmd + Shift + R** in the browser so it loads the new version.

### 2. Where things live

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

### 3. I changed the 3D design: rebuild everything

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

### 4. Checks: is it still OK?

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

### 5. I changed the circuit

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

### 6. Firmware (the boards)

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

### 7. Simulator (test without the robot)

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

### 7b. What we found (simulation results, 6–7 Dec)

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

### 8. Before the competition (12 Dec)

Wireless must be **off**. Set `#define ENABLE_ESPNOW 0` in `esp32cam/src/camera_app.cpp`, then flash the
camera once with the cable: `xmake flash -p /dev/cu.usbserial-110 esp32cam`. Details further down.

### 9. GitHub

The GitHub repo is `https://github.com/IIG2003/pera_bot_codes`. Use the **`main`** branch: it has everything.
(`firmware` is the same work under its old name; `stm32-ir-bringup` is the early IR-sensor work, already inside `main`.)
Inside the repo: `chassis/` and `chassis_optimized/` are the 3D scripts, and `firmware/` is a copy of this whole folder.
To keep your own copy for pushing:

```fish
git clone -b main https://github.com/IIG2003/pera_bot_codes.git ~/projects/pera_bot_codes
```

### 10. Keeping the folder tidy

```fish
find . -name __pycache__ -type d -prune -exec rm -rf {} +     # Python's leftovers, safe to delete any time
```

Build folders (`*/build/`) are safe to delete too, they come back on the next build (it just takes longer once).

---

## System Architecture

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

## Repository Layout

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

## Quick Start (`xmake` Commands — `fish` shell)

Run all commands from the workspace root `~/projects/perabots`:

### Build
```fish
cd ~/projects/perabots

xmake build stm32h7         # Build STM32H743 firmware (CMake + Ninja, ~0.3 s)
xmake build esp32cam        # Build ESP32-CAM firmware (arduino-cli)
xmake build espnow_dongle   # Build ESP32U wireless dongle firmware
```

### Wired Flash
```fish
cd ~/projects/perabots

xmake flash stm32h7                             # Flash STM32H743 via ST-Link V2 (OpenOCD)
xmake flash -p /dev/cu.usbserial-110 esp32cam    # Flash ESP32-CAM via USB-MB (CH340)
xmake flash dongle   -p /dev/cu.usbserial-5     # Flash ESP32U dongle (CP2102)
```

### Wireless Dual-Chip OTA (over AES-128 ESP-NOW)
Close PeraBots Studio first so the ESP32U dongle port is free:
```fish
cd ~/projects/perabots

xmake ota stm32             # Build & wirelessly OTA-flash STM32H743 (via ESP32-CAM -> Bank 2)
xmake ota esp               # Build & wirelessly OTA-flash ESP32-CAM
```

### Launch PeraBots Studio
```fish
cd ~/projects/perabots; and xmake studio
```
*(Or from inside `studio/`: `xmake run -P .` — always pass `-P .` inside `studio/` so `xmake` does not walk up to the root `xmake.lua`.)*

---

## Locked Hardware Pinout (`DevEBox STM32H743VIT6`)

> **Schematic:** open `tools/circuit/schematic.html` in a browser. It's a full KiCad-style schematic sheet: every part as a symbol with pin numbers, net labels and power flags, plus a title block. You can pan and zoom, click or search any net to trace it, and get a netlist, a BOM and the J2/J3 pin table. Save SVG and Print are on the toolbar. Its data list (`MCU_L`, `MCU_R`, `SYMS`) is at the top of the file.
>
> **Dot board layout:** open `tools/circuit/perfboard.html`. It is the controller board built on a 7 × 9 cm green double-sided prototype board (24 × 30 holes), drawn to scale with every hole addressed (A1…X30). The top view shows the DevEBox sockets and headers. The bottom view (mirrored) shows the tinned rails, solder bridges and insulated jumpers, plus an X-ray view. It has a 75-step build checklist, and an electrical check (shorts / opens against the schematic nets) that runs on load.
>
> **Board data for CAD:** `node tools/circuit/export_board.js` writes `board_dot.json` / `board_strip.json` from the layout page. It refuses to export a board that fails its short/open check. The robot's 3D model (`chassis/layouts.py`, layout C) builds its controller board hole for hole from `board_dot.json`, so the 3D model and the build sheet are always the same board.
>
> **Wiring map UI:** open `tools/circuit/index.html` in a browser. It shows both headers (J2 / J3) pin by pin, coloured by module. Click a module to see its wiring and tick each wire as you connect it. You can also light up free pins by capability (ADC / PWM / UART / SPI), plan a new module (pin conflicts are flagged) and copy the pin table as Markdown or JSON. When you change a pin in firmware, update the `MODS` list at the top of that file too.

### Sensors & Comms (Wired & Verified)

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

### Drive Train (`stm32h7/app/drivers/motor.cppm`) — all on header **J2**, one block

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

### MPU-6050 Gyro (`GY-521`) — heading for odometry (`mpu6050.cppm`, `odometry.cppm`)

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

### Diagnostic OLED (0.96" SSD1306 128x64, I2C, yellow/blue) — `oled.cppm`, `i2c4_bus.cppm`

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

### Menu joystick (5-way module `MD1073`: UP / DWN / LFT / RHT / MID + SET + RST) — `joystick.cppm`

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

### Power Distribution Notes
- **ESP32-CAM requires a solid `≥ 4.8 V` supply** capable of `≥ 500 mA` peaks (`AMS1117-3.3` drops `1.1–1.2 V`; anything around `4.1–4.4 V` causes brownout resets during Wi-Fi/ESP-NOW TX bursts).
- On the robot battery, feed ESP32-CAM from a dedicated **`5 V 3 A` buck converter** with a **`470 µF` electrolytic capacitor** directly across the ESP32-CAM `5V`–`GND` pins and short, thick power wires.
- Always share **common `GND`** between the STM32H743 and ESP32-CAM so `USART2` (`PD5/PD6 ↔ IO14/IO13`) has a clean signal reference.

---

## PeraBots Studio Guide

### Top Status Pills (3 Independent Links)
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

### Shortcuts & Console Commands
Press `/` to focus the searchable command bar (`Tab` to autocomplete, `Enter` to run, `Esc` to exit):
- **Dropdowns:** Link (`ESP-NOW` default / `CAM USB`, top bar — the only way the link changes; no auto-detection), Resolution and Flash level (bottom row).
- **Single-key shortcuts:** `F` Flash OFF/LOW toggle (FULL only via the Flash dropdown / `flash high`) · `W` WB Cal · `I` IR toggle · `R` / `1` / `2` / `3` Resolution (`160×120`, `240×240`, `320×240`)
- **Drive train panel (`M` / `motor`):** W/A/S/D drive, speed slider, odometry path map, velocity / distance plots (port of the old `motor_ui.py`).
- **Console commands:** `motor`, `sd` (microSD logger status via ST-Link), `help`, `tof`, `tof scan`, `qtr`, `ir on`, `ir off`, `ir toggle`, `wb`, `cal`, `flash`, `flash off`, `flash low`, `flash high`, `res 160`, `res 240`, `res 320`, `mode espnow`, `mode usb`, `diag`, `clear`

---

## Pre-Competition Lockdown (Mandatory before 12 Dec 2026)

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

## Troubleshooting

- **ESP32U dongle shows `paired=0 acks=0 rx=0`:**
  1. Verify the **external black Wi-Fi antenna** is snapped onto the gold U.FL connector on the `ESP32-WROOM-32U` (it has no PCB antenna).
  2. Verify the ESP32-CAM `5V` pin does not dip below `4.6 V` during Wi-Fi TX bursts (test on a clean `5.0 V` USB charger/power bank first; add a `470 µF` cap on battery).
  3. Confirm `IO0` on ESP32-CAM is **not** pulled to `GND`.
- **macOS stale `/dev/cu.usbserial-0001` ghost node:**  
  If a USB dongle is unplugged while open, macOS may leave a stale `-0001` node and create a new `-5` / `-10` node on replug. PeraBots Studio automatically scans all `/dev/cu.*` ports and skips dead ghost nodes.
- **STM32 `IWDG1` watchdog:**  
  `app_main.cpp` starts `IWDG1` (`0xCCCC` first per RM0433) with a `2.0 s` timeout and feeds it in both the main loop and DTCMRAM OTA copy routine.

---

## Software-in-the-Loop Simulator (`sim/`)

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

## Development Roadmap

- [x] Unified `xmake` workspace & modular C++23 / C++ firmware architecture
- [x] `8× VL53L0X` ToF driver (full ST tuning + VHV/Phase calibration — verified `8/8` live)
- [x] `QTR-8RC` line array driver (`DWT` wrap-safe timing + `PE6` IR control — verified live)
- [x] `OV3660` integer HSV classical CV (`< 2 ms/frame`, zero dark-shadow false positives)
- [x] Hardware AES-128-CCMP ESP-NOW (`14–17.5 FPS` wireless video + STM32 telemetry + dual-chip OTA)
- [x] PeraBots Studio macOS GUI (3-link status icons, hot-unplug safe, searchable console)
- [ ] Drive train & gripper drivers (`motor_tb6612.cppm`, `encoders.cppm`, `servo.cppm`)
- [ ] Mission Brain (`mission_brain.cppm`): Trial 1 (Fallen Stones), Trial 2 (`9×4` Labyrinth flood-fill + `B/G/R/L` counting), Trial 3 (Lo Shu Magic Square solver + piece pickup/placement + END)
- [ ] Competition-day lockdown (`ENABLE_ESPNOW 0`) & full arena calibration run
