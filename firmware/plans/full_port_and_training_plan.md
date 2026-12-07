> 8 Dec: Design 3 is retired; KATI (Design 4) is the robot. "Design 3" below means the robot as it was planned then.

# PeraBots Design 3: full mission port + sim-to-real calibration and training plan

## Context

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

## Phase 0: Foundations (do first, small)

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

## Phase A: Safety ports from UC (all trials)

| Item | Source (UC `main_controller.py`) | Target |
|---|---|---|
| Stall back-off: stop, reverse if the rear is clear (else forward), sweep ±, return to heading, re-plan | `back_off_and_scan` L448 | `trial1.hpp` (new `Recover` state), `maze.hpp` |
| Tilt check: ignore camera and ToF map updates while \|pitch\| or \|roll\| > 8° | `is_level` L441 | MPU6050 accel already read? Otherwise add pitch from accel in `mpu6050` driver; gate `integrate_tof` / camera |
| Leg abort and recovery instead of `Failed` | `recover_from_aborted_leg` L1524, `LegAborted` | `maze.hpp` `Leg` timeout path |
| Loop guard: a target that keeps failing is banned for N s | `LoopGuard` L1199 | `maze.hpp` `plan()` and Trial 1 fail counter |

**Verify:** regress O×10 shows no regression. Then add a scripted "push a cube into the path" scene to check that stall recovery fires and the run still finishes.

---

## Phase B: Maze (Trial 2), reaching UC parity and beyond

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

## Phase C: Chaining the trials, transition and start mode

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

## Phase D: Trial 3 (line → piece → Lo Shu → END)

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

## Phase E: Sim-to-real calibration and the "intelligent training" loop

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

## Phase F: Hardware readiness (parallel with B–D, before the lockdown)
- Wheel RB0003 is out of stock: pick a substitute, then measure its diameter and set `robot::kWheelMm` (the E2 fit confirms it).
- Servo bench calibration of MG90S ×2 and SG90 ×2 (`servo.cppm` `kDefaultCal`). Check that the safe stand pose (arm −48°, jaws 60°) clears the floor by at least 10 mm on the real robot.
- Before the competition: set `ENABLE_ESPNOW 0` and flash the camera by cable (README §8).
- Battery and BMS check; 5 V servo buck under 4-servo load.

## Phase G (optional, decide after E5): geometry
- Option: move the axle to the body centre, adding a second caster. The turning circle goes from 211 to about 172 mm.
- A 9 × 9 cm redesign is out of scope before 12 Dec: width 106 mm is needed with 19 mm wheels plus N20 motors.

---

## Progress (7 Dec evening)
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

## Progress (7 Dec, late)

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

## Phase H: Full system in the loop (every sensor, motor and the camera), then system-wide training

### H0. Inventory of parts and the parameters we assume (fill the measured column during H5)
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

### H1. Camera in the loop (the real vision code sees rendered images)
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

### H2. Vision calibration and tuning (`tools/calib/vision/`)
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

### H3. Line sensor (QTR-8RC) in the loop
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

### H4. Servos, pan/tilt and the gripper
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

### H5. Real-robot measurement session (one sitting, about 1.5 h; the checklist goes in `plans/`)
1. `C` drive facing a wall about 70 cm away → `fit_drive.py` (motors, wheel, track, gyro).
2. ToF table: the robot square to a white wall and to a black cube at 50/100/200/400/800 mm, all 8 sensors (rotate the robot) → `fit_tof.py`.
3. QTR: the white floor, the black line and the coloured tiles under the sensor → `fit_qtr.py`.
4. Camera: the H2 photo set, the ruler shot for the FOV, the white-balance ('W') check.
5. Servos: the protractor sweep, the safe stand clearance, and grabbing the cube and the cylinder.
6. `T`, `F`, `R` runs → replay gap report.

Everything lands in `calib/robot_calib.json`, which feeds the firmware (generated `robot_calib.hpp`, `vision_params.h`), stm32_sim (`SIM_CALIB`) and motion_bench (re-centred random ranges).

### H6. System-wide training (after Trials 1–3 work in the simulator)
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

## Order and timing (7 → 12 Dec)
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

## Critical files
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

## Verification (end to end)
- **Per phase:** `regress.py` per mission with a stored baseline. No metric may get worse. Commit only when it's green.
- **Simulator robustness:** 4 parallel instances give the same metrics as serial runs (step 0.2).
- **Calibration:** `motion_bench replay` of a real log: tick RMS error < 3 % and heading error < 2° over the T task. Then real-robot T/F/R results match the simulator's predictions within those bounds.
- **Camera in the loop:** ≥ 98 % floor-colour agreement with the ground truth over 500 random poses; real `$PB` packets drive the maze tile count, with no ray stand-ins.
- **Vision:** per-class accuracy ≥ 97 % on the held-out real photos; blob distance error < 15 % at 10–60 cm.
- **Line sensor:** real `F` runs against the simulator replay, line RMS within 1 mm.
- **Grip:** ≥ 95 % held over 50 randomised grabs in the simulator; 10/10 on the bench.
- **Final:** full-run `A` ×20 in the simulator at ≥ 95 % success, then on the real arena.
