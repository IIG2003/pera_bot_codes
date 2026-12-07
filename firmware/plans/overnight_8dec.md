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
