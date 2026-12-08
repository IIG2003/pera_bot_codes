# Overnight work, 8 Dec 2026 (user asleep): full run until it passes, then the print set

## Order
1. Full run A in the simulator (Trial 1 -> corridor -> maze -> Trial 3 -> END) until it passes reliably. Each
   change is tested in sequence (no parallel batches; 2 sims per batch).
2. Then: all printed parts in one folder, oriented for the fewest tree supports, sliced in OrcaSlicer (Ender-6,
   PETG, the user's "Ender6 PETG 0.2 - RackLift" settings) and saved as 3MF plates.

## Log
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

## Where to go next (morning)
1. Maze touches: the robot arrives 30-55 mm off-centre after open cells (no side wall to steer by). Options: centre
   on the far wall seen by the 45 deg sensors; a slower, shorter leg in open cells; spin only after centring.
2. Measure on the real robot: gyro bias drift, spin accuracy and wheel slip decide how much of this is real.
3. Use 16-24 runs per comparison (the simulator's batch-to-batch spread is large).
