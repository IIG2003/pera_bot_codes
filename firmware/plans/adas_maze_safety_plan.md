# KATI — ADAS Anti-Collision & Maze Safety Upgrade Plan

**Target:** Raise KATI (`PB_DESIGN=4`, `108 mm` width, `190 mm` spin diameter, `238 mm` maze cells) from `6/12 (50%)` full-mission completion (`1/12` zero-touch) to **`≥ 90%` full-mission completion and `≥ 75%` zero-touch** in MuJoCo, and transfer cleanly to the real robot before `12 Dec 2026`.

**Testing rule (from `overnight_8dec.md`):** Never judge a change on 4–8 runs. Every stage below is gated on **16–24 seeded full runs (`regress.py`)** + standalone maze batch, keeping a change **only** if it improves both completion rate and median wall-touch count.

---

## 0. Exact KATI Blind-Spot & Collision Map (`robot_geometry.hpp` / `sensing.hpp`)

- **Half-width:** `54.0 mm` (outer tyres) · **Body:** `±45.0 mm` (`x = -75.5 .. +27.0 mm`) · **Spin radius:** `94.9 mm` (`24.1 mm` clearance per side in a `238 mm` cell when centred).
- **8-ToF cone coverage (`±12.5°` per VL53L0X):**
  1. **Front-diagonal blind wedges (`±12.5° .. ±32.5°`):** Between `F (0°)` and `FL45 / FR45 (±45°)`. A `12 mm` doorway wall post `35–55 mm` off-centre slips through this gap and catches the outer front jaw (`y = -37..+47 mm`) or front tyre (`±54 mm`).
  2. **Rear-diagonal blind wedges (`±102.5° .. ±167.5°`):** Between `L/R (±90°)` and `B (180°)`. When KATI spins `90°` off-centre, its rear canopy corners (`-75.5, ±45 mm`) sweep blindly through this wedge into wall posts it just passed.
  3. **Open-cell drift:** Across 1–2 cells without side walls, slow gyro heading drift (`11° → 67°` observed over 2 min in sim) produces `30–55 mm` lateral error before the next doorway.

---

## Stage 1 — Clean ZUPT & Opportunistic Cardinal-Heading Snap (Fixes #1 Root Cause)
*Files:* `stm32h7/app/control/sensing.hpp`, `stm32h7/app/control/maze.hpp`, `stm32h7/app/drivers/mpu6050.cppm`

### Why
Eliminates the cumulative heading creep that causes `30–55 mm` sideways drift across open maze cells — without poisoning gyro bias during brief chassis-rocking pauses.

### Implementation
1. **Strict dead-still bias re-track (ZUPT):**
   - Only update `bias_lsb` when **all three** hold for `≥ 350 ms`: motors commanded `0`, encoder delta `== 0`, and `|rate_dps| < 2.0 dps`.
   - Never re-track during short `100–200 ms` braking settles.
2. **Stationary Cardinal-Heading Snap (`maze.hpp`):**
   - Whenever KATI stops at a cell centre (`still ≥ 150 ms`):
     - **Case A (parallel corridor):** `w.both && w.angles_agree` (`|left.angle - right.angle| < 2.5°`) and `|w.heading_err| < 12°` → blend/snap `odom.heading` to `nearest_90_deg(heading) + w.heading_err`.
     - **Case B (single clean wall):** Only when `left.angle_ok` (or `right.angle_ok`) AND `|angle| < 6°` AND the cell map confirms a continuous wall (not a wall end-post!) → apply a damped `0.5×` correction toward the nearest `90°`.
     - **Case C (front wall square-up):** When `w.front && w.front_mm < 150 mm` and `FL45 / FR45` both see the same flat front wall (`|y_L - y_R|` consistent with flat wall within `±4 mm`) → compute wall normal and snap heading.

### Test Gate
- Log max `|true_heading - belief_heading|` over a 16-run maze batch.
- **Pass criteria:** Peak heading error `< 6°` (down from `11°–67°`) and open-cell arrival lateral error drops below `25 mm`.

---

## Stage 2 — Forward Swept-Corridor Pre-Trigger Guard ("ADAS AEB + Lane Keep")
*Files:* `stm32h7/app/control/sensing.hpp`, `stm32h7/app/control/motion_ctrl.hpp`, `stm32h7/app/control/maze.hpp`

### Why
Catches wall posts and corners *before* KATI enters the "bound to collide" circle — even when `ds_f (0°)` reads open space.

### Implementation
1. **Add `corridor_guard(const TofFilter &t, float v_mm_s)` in `sensing.hpp`:**
   - Project every valid forward-hemisphere ToF hit (`F`, `FL45`, `FR45`, `FL70`, `FR70`) into robot frame `(x, y)` relative to the axle (`kAxleX = 8 mm`).
   - Define **two nested safety envelopes** ahead of the front jaws (`x_front = 84 mm`):
     - **Warning / Steer-Away Zone (`|y| < 62 mm`, `x ∈ [20, 145 mm]`):** Compute a lateral repulsion bias (`steer_bias_rad`, clamped to `±10°`) away from the encroaching side AND cap forward speed linearly down to `120 mm/s`.
     - **Hard Pre-Collision Bubble (`|y| < 56 mm`, `x ∈ [15, 102 mm]`):** Trigger **pre-collision stop** *before* physical contact (`~18 mm` ahead of tyres/jaws), back off `25 mm`, re-centre away from the hit side, and retry.
2. **Enable in `maze.hpp` forward legs** (and optional soft-cap in `trial1.hpp` open corridors, disabled during final Trial 3 piece pickup so jaws can close onto the target cube!).

### Test Gate
- Replay the 4 previously-failing maze seeds with `--trace` in `sim/physics/preview_3d.py` and confirm pre-collision triggers fire *before* contact (`0` post hooks).
- 16-run full batch: wall-touch count drops by `≥ 50%` with zero false stops in clear `238 mm` corridors.

---

## Stage 3 — Doorway "Funnel" Centring (Pre-Entry Gate Alignment)
*Files:* `stm32h7/app/control/maze.hpp`

### Why
Fixes the exact failure mode where KATI crosses an open cell `35 mm` off-centre and enters the next walled doorway already misaligned.

### Implementation
1. **Doorway-edge detection from `FL45 / FR45`:**
   - During a forward leg into the next cell, compare `y_fl45` and `y_fr45` against the expected `±119 mm` wall lines whenever a beam hits within `x ∈ [85, 220 mm]` (the upcoming cell's doorway posts).
   - If one post is `< 85 mm` from the centreline (`> 34 mm` off-centre) while the opposite side is open (`> 135 mm`), inject a smooth **pre-entry lateral funnel offset** (`target_y` shifted `20–30 mm` toward the open side) **60–90 mm before crossing the cell boundary**.
2. **Longitudinal `mod 238 mm` snap:**
   - Whenever `ds_f` sees a confirmed dead-end wall `≤ 260 mm` ahead (or `ds_b` sees a rear wall `≤ 200 mm` behind), snap longitudinal cell position so KATI always stops dead-centre in X (`±5 mm`) before spinning.

### Test Gate
- 16-run maze batch: zero doorway-post snags; cell-centre arrival error `< 18 mm` in both X and Y.

---

## Stage 4 — Local Rolling Blind-Spot Memory (Protects Rear Corners `±115°..±165°`)
*Files:* `stm32h7/app/control/sensing.hpp`, `stm32h7/app/control/maze.hpp`

### Why
Solves the rear-diagonal blind zone (`±102.5°..±167.5°`) where no ToF sensor exists: KATI remembers wall posts it just passed `0.5–1.5 s` ago so its `-75.5, ±45 mm` rear corners never swing into them during a `90°` spin.

### Implementation
1. **Tiny fixed ring buffer (`struct PostMem`, 8 points, ~96 bytes RAM — zero heap):**
   - Whenever `FL45 / FR45 / L / R` sees a close wall edge (`< 160 mm`), record its world `(wx, wy)` + timestamp (deduplicated within `20 mm`, expires after `3.0 s`).
2. **Pre-spin swept-circle check against `PostMem`:**
   - Before executing any `±90°` or `180°` spin, test all active points in `PostMem` against KATI's `kSpinRadiusMm + 6 mm` (`101 mm`) circle around the axle `(odom.x, odom.y)`.
   - If any remembered post lies inside the spin circle, compute the exact `15–35 mm` pull-forward / dog-leg vector that moves the axle out of the danger circle *before* spinning!

### Test Gate
- 24-run full mission batch (`Trial 1 → Maze → Trial 3 → END`):
  - **Target:** `≥ 20/24 (83%+)` full mission completion, `≥ 15/24` zero-touch strict.

---

## Stage 5 — Optional Speed Upgrade: Smooth-Arc `90°` Turns (Only If Stages 1–4 Pass)
*Files:* `stm32h7/app/control/maze.hpp`, `stm32h7/app/control/motion_ctrl.hpp`

- In already-mapped maze cells (`visited == true` during shortest-path exit) where both incoming and outgoing cells are open, replace `stop → spin 90° → drive` with a constant-radius **`R = 95 mm` smooth circular arc** (`v_inner / v_outer = (95 - 44.5) / (95 + 44.5) = 0.36`).
- Keeps rear corners sweeping *inside* the lane and cuts maze exit time by `~25–35%`.
- **Skip if tight on time before `12 Dec`** — Stages 1–4 already solve reliability.

---

## Stage 6 — Real-Robot Calibration & Camera-in-the-Loop Verification
*Files:* `stm32h7/app/control/robot_geometry.hpp`, `sim/cam_bridge.py`, `esp32cam/src/camera_app.cpp`

1. **Sync `kLineAheadMm` in `robot_geometry.hpp`:** Update `29.3f → 32.3f` (since `LINE4_DX` moved from `-4.0 → -1.0` for the front nose mounting ears).
2. **Camera-in-the-loop end-to-end test:** Run `cam_bridge.py` + `cam_sim` on 4 full missions to verify Trial 2 colour-tile counting and Trial 3 piece detection with live CV frames.
3. **Real KATI bench calibration (once printed & wired):**
   - Warm up MPU-9250/6500 for `30 s`, log `#SEN` stationary for `60 s` → measure real bias drift vs sim.
   - Run calibration drive (`logparse.py` / `fit_drive.py`) → fit real wheel diameter, track (`89 mm`), and turn scale.
   - Capture real arena photos → tune ESP32-CAM HSV thresholds & white balance.
   - Flip `#define ENABLE_ESPNOW 0` before competition day (`12 Dec 2026`).
