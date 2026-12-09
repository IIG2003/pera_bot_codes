// Trial 3: from the maze exit along the black line to the collection points, take OUR piece (Blue cylinder if the
// maze had more blue tiles, else the Green cube), place it on the Nine-Point Board's winning position, leave the
// board and drive to END. One file for the firmware and the simulator (like trial1.hpp).
//
// The Section 3 layout is fixed by the rulebook (and sim/physics/arena_template.xml), arena frame, mm:
//   exit tile (2220, 2385) -> line north x = 2220 to the junction (2220, 3050) -> line west y = 3050:
//   collection junction (2000, 3050), line x = 2000 to the pieces: Green cube (2000, 2700), Blue cylinder (2000, 3400)
//   board: entrance (east) edge line x = 1700, grid lines x = 1700 / 1300 / 900 / 500 and y = 2600 / 2900 / 3200 /
//   3500; positions = cell centres: rows (from the entrance) x = 1500 / 1100 / 700, columns (left -> right seen from
//   the entrance, robot facing west) y = 2750 / 3050 / 3350; numbering mission_brain.hpp kLoShuGrid
//   END tile (125, 3050), reached along y = 3050 from the board's west line x = 500
// How it drives: straight legs between known points (turn on the spot, then move), steered onto the black line by
// the QTR whenever a line is under it, and the position snapped to a crossing line's known coordinate whenever the
// QTR sees a junction (odometry drift corrected every few hundred mm). The piece is taken by measuring it with the
// front ToF from ~15 cm and driving the rest (the VL53L0X can't range under 15 mm), then closing the jaws.
// To place: along the grid line next to the winning cell (between two columns: the robot never drives over a
// position), turn to face it, drive the piece onto the cell centre, lower, open, back out.
#pragma once
#include <cmath>
#include <cstdint>
#ifdef PB_T1_TRACE
#include <cstdio>
#endif

#include "mission_brain.hpp"
#include "motion_ctrl.hpp"
#include "robot_geometry.hpp"
#include "sensing.hpp"

#ifdef PB_SIM
namespace phys { void pose_arena(double &x_mm, double &y_mm, double &hd_deg); }   // simulator truth (diagnostics only)
#endif
namespace trial3 {

struct Pt { float x, y; };
inline constexpr Pt kExit{2220.0f, 2400.0f}, kJ1{2220.0f, 3050.0f}, kJ2{2000.0f, 3050.0f}, kJ3{1700.0f, 3050.0f};
inline constexpr Pt kGreen{2000.0f, 2700.0f}, kBlue{2000.0f, 3400.0f}, kEnd{125.0f, 3050.0f};
inline constexpr float kRowX[3] = {1500.0f, 1100.0f, 700.0f};     // board rows, from the entrance (east)
inline constexpr float kColY[3] = {2750.0f, 3050.0f, 3350.0f};    // columns, left -> right seen from the entrance
inline constexpr float kLineX[4] = {1700.0f, 1300.0f, 900.0f, 500.0f}, kLineY[4] = {2600.0f, 2900.0f, 3200.0f, 3500.0f};
inline constexpr float kWestX = 500.0f;
// every line a junction can be on (for snapping): vertical lines (x) and horizontal lines (y)
inline constexpr float kSnapX[6] = {2220.0f, 2000.0f, 1700.0f, 1300.0f, 900.0f, 500.0f};
inline constexpr float kSnapY[5] = {3050.0f, 2600.0f, 2900.0f, 3200.0f, 3500.0f};

enum class Arm : uint8_t { Ready, Grip, Carry, Lower, Release };   // app_main maps these to servo poses

class Runner {
public:
    enum State : uint8_t { Idle, Turn, Drive, Grab, Place, Done, Failed, Search };

    // blue: our side (more blue tiles); target 1..9: the winning position (mission_brain solve_from_maze_clues)
    void start(motion::Controller &C, bool blue, uint8_t target, float x0 = kExit.x, float y0 = kExit.y,
               float h0 = 1.5707963f) {
        x = x0 - robot::kAxleX * std::cos(h0); y = y0 - robot::kAxleX * std::sin(h0); h = h0;
        h_ref = C.heading_rad(); d_ref = C.distance_mm();
        blue_ = blue; target_ = target; n_ = 0; k_ = 0; t = 0; t_state = 0;
        last_snap_ = -1.0f; e0_valid_ = false; measured_ = false; searched_ = false; door_done_ = false;
        wall_done_ = false; wn_ = 0; wsum_a_ = 0.0f; wsum_d_ = 0.0f;   // a 2nd run in one boot kept the old snap time
        if (C.P.v_max > 160.0f) C.P.v_max = 160.0f;      // on lines, with a piece: gentle
        if (C.P.w_max > 1.5f) C.P.w_max = 1.5f;
        build_plan();
        arm_ = Arm::Ready;
        st = n_ > 0 ? Turn : Failed;
        begin(C);
    }
    State state() const { return st; }
    Arm arm() const { return arm_; }
    float pos_x() const { return x; }
    float pos_y() const { return y; }
    float heading() const { return h; }
    int step_index() const { return k_; }
    uint8_t target() const { return target_; }

    // every control step; tof: the filtered ToF
    void step(motion::Controller &C, const sensing::TofFilter &tof) {
        t += motion::kDt;
        odometry(C);
        if (st == Idle || st == Done || st == Failed) return;
        if (!door_done_ && k_ == 0 && st == Turn) door_fix(C, tof);
        Op &o = plan_[k_];
        const float ax = x + robot::kAxleX * std::cos(h), ay = y + robot::kAxleX * std::sin(h);
        switch (st) {
            case Turn:
                if (C.done()) { st = Drive; t_state = t; start_move(C, o, ax, ay, tof); }
                return;
            case Drive: {
                if (k_ == 0 && !wall_done_) { if (east_wall_fix(C, tof, ax, ay)) return; }
                // on the line for the approach too: a few degrees carried into the pickup put the jaw edge on the piece
                if (o.kind == Go || o.kind == Back || o.kind == Approach) on_line(C, o, ax, ay);
                // measure the piece from ~15 cm and correct the rest of the approach once
                if (o.kind == Approach && !measured_ && tof.ok[sensing::F] && tof.mm[sensing::F] < 170.0f) {
                    measured_ = true;
                    const float face = tof.mm[sensing::F] + (robot::kTof[sensing::F].x - robot::kAxleX);   // axle -> piece face
                    const float rest = face + 25.0f - robot::kJawSeatMm;                                   // piece centre into the jaws
                    C.move(rest > 0.0f ? rest : 0.0f);
#ifdef PB_T1_TRACE
                    std::fprintf(stderr, "[t3] t %.2f piece seen at %.0f mm: %.0f mm more\n", t, tof.mm[sensing::F], rest);
#endif
                }
                if (C.done()) {
                    // guard rail G: never grab blind. 9 Dec, 105 cloud runs: the piece seen on the approach -> placed 82 of
                    // 86; NOT seen -> 13 of 19 grabbed nothing (handed over from the maze 11-14 deg off, the robot came
                    // in beside it). Back out, sweep for it with the front ToF, turn to it and drive in by measurement.
                    if (o.kind == Approach && !measured_ && !searched_ && search_on()) { start_search(C); return; }
                    next(C);
                }
                else if (t - t_state > 12.0f) fail("leg timeout");
                return;
            }
            case Search: search_step(C, tof); return;
            case Grab:
                // close (0.5 s), then lift to carry (0.6 s)
                if (t - t_state < 0.5f) { arm_ = Arm::Grip; return; }
                arm_ = Arm::Carry;
                if (t - t_state < 1.1f) return;
                next(C);
                return;
            case Place:
                // lower (0.6 s), open (0.4 s)
                if (t - t_state < 0.6f) { arm_ = Arm::Lower; return; }
                arm_ = Arm::Release;
                if (t - t_state < 1.0f) return;
                next(C);
                return;
            default: return;
        }
    }

private:
    // guard rail D: at the hand-off the robot stands in the exit doorway (posts at x 2095 / 2345, faces 2101 / 2339,
    // 238 mm apart, 98 mm long) and its side ToF (52 mm behind the axle) look straight at the posts: its x from them.
    // 9 Dec cloud: hand-offs 47-58 mm off in x left the line sensor (+-33 mm) off the line for all of Trial 3 and the
    // jaws beside the piece.
    static bool door_on() {
#ifdef PB_SIM
        if (const char *e = std::getenv("SIM_T3_DOOR")) return e[0] == '1';
#endif
        return false;   // OFF: 9 Dec cloud 40+40 (doorway x + east-wall heading): placed 26/31 vs 29/35, board knocked 4 vs 1 -
                        // the x fix works (14.6 -> 2.6 mm) but the robot leaves the maze up to 14 deg off and turns the wrong
                        // way before the east wall is in reach; the heading has to be fixed in the maze's exit cell
    }
    void door_fix(motion::Controller &C, const sensing::TofFilter &tof) {
        if (t > 0.4f || !door_on()) { door_done_ = true; return; }
        if (!tof.ok[sensing::L] || !tof.ok[sensing::R]) return;
        const float l = tof.mm[sensing::L], r = tof.mm[sensing::R];
        if (l + r < 115.0f || l + r > 160.0f || std::fabs(std::sin(h)) < 0.9f) return;   // not the 238 mm gap / not facing north
        door_done_ = true;
        const float side = std::sin(h) > 0.0f ? 1.0f : -1.0f;              // facing north: left = west
        const float xs = kExit.x + side * 0.5f * (l - r);                    // centre line at the side sensors
        // (the axle is 52 mm ahead of the sensors: no correction for it - it needs the heading, which may be the very thing
        //  that is wrong here; the east wall fixes the heading a moment later)
        const float ax_new = xs;
        const float ax_old = x + robot::kAxleX * std::cos(h);
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[t3] t %.2f doorway: L %.0f R %.0f -> axle x %.0f (thought %.0f)\n", t, l, r, ax_new, ax_old);
#endif
        x += ax_new - ax_old;
        begin(C);   // re-plan the first turn from the corrected position
    }
    bool door_done_ = false;
    // guard rail D2: the heading. The maze's wall snaps reject any angle > 8 deg, so a robot more than 8 deg off can't be
    // brought back by the maze walls and carries it into Trial 3 (9 Dec cloud: 11-18 deg -> piece missed / east wall hit).
    // On the first leg (north along x = 2220) the right ToF see Section 3's east wall (face x = 2434, 1.2 m, straight,
    // ~160 mm away): average 5 readings, set heading (90 deg + the wall angle) and x, restart the leg from there.
    bool east_wall_fix(motion::Controller &C, const sensing::TofFilter &tof, float ax, float ay) {
        if (!door_on() || ay < 2620.0f || ay > 2980.0f) return false;   // past the doorway shoulder (corner readings)
        const sensing::Walls w = sensing::walls(tof, 330.0f);
        if (!w.right.angle_ok || w.right.dist < 110.0f || w.right.dist > 330.0f || std::fabs(w.right.angle) > 0.52f) return false;
        wsum_a_ += w.right.angle; wsum_d_ += w.right.dist;
        if (wn_ == 0 || w.right.angle < wmin_) wmin_ = w.right.angle;
        if (wn_ == 0 || w.right.angle > wmax_) wmax_ = w.right.angle;
        if (++wn_ < 5) return false;
        if (wmax_ - wmin_ > 0.07f) { wn_ = 0; wsum_a_ = wsum_d_ = 0.0f; return false; }   // readings disagree > 4 deg: again
        wall_done_ = true;
        const float a = wsum_a_ / static_cast<float>(wn_), dist = wsum_d_ / static_cast<float>(wn_);
        const float h_new = 1.5707963f + a, ax_new = 2434.0f - dist;
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[t3] t %.2f east wall: angle %.1f deg, %.0f mm -> heading %.1f (thought %.1f), axle x %.0f (thought %.0f)\n",
                     t, a * 57.3f, dist, h_new * 57.3f, h * 57.3f, ax_new, ax);
#endif
#if defined(PB_SIM) && defined(PB_T1_TRACE)
        { double tx, ty, thd; phys::pose_arena(tx, ty, thd);
          std::fprintf(stderr, "[t3] east wall truth: heading %.1f body x %.0f\n", thd, tx); }
#endif
        h = h_new;
        x = ax_new - robot::kAxleX * std::cos(h); y = ay - robot::kAxleX * std::sin(h);
        C.stop();
        begin(C);   // turn to face the junction again from the corrected pose, and drive on
        return true;
    }
    bool wall_done_ = false;
    int wn_ = 0;
    float wsum_a_ = 0.0f, wsum_d_ = 0.0f, wmin_ = 0.0f, wmax_ = 0.0f;
    static bool search_on() {
#ifdef PB_SIM
        if (const char *e = std::getenv("SIM_T3_SEARCH")) return e[0] == '1';
#endif
        return false;   // OFF: 9 Dec cloud 40+40 it ran twice, placed 0 (the cause was a 50 mm x error: guard rail D)
    }
    void start_search(motion::Controller &C) {
        searched_ = true; sphase_ = 0; best_mm_ = 1e9f; best_h_ = h; w_keep_ = C.P.w_max;
        C.move(-90.0f);
        st = Search; t_state = t;
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[t3] t %.2f piece not seen on the approach: back out, sweep for it\n", t);
#endif
    }
    void search_step(motion::Controller &C, const sensing::TofFilter &tof) {
        if (sphase_ == 2 && tof.ok[sensing::F] && tof.mm[sensing::F] < best_mm_) { best_mm_ = tof.mm[sensing::F]; best_h_ = h; }
        if (!C.done()) { if (t - t_state > 8.0f) { C.P.w_max = w_keep_; next(C); } return; }
        t_state = t;
        if (sphase_ == 0) { C.turn(-30.0f); ++sphase_; return; }
        if (sphase_ == 1) { C.P.w_max = 0.6f; C.turn(60.0f); ++sphase_; return; }
        if (sphase_ == 2) {
            C.P.w_max = w_keep_;
            if (best_mm_ > 320.0f) {   // nothing there: grab where planned (the old behaviour)
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[t3] t %.2f sweep found nothing (closest %.0f mm): grab as planned\n", t, best_mm_);
#endif
                C.turn(-30.0f); sphase_ = 5; return;
            }
            float dh = best_h_ - h;
            while (dh > 3.14159265f) dh -= 6.2831853f;
            while (dh < -3.14159265f) dh += 6.2831853f;
#ifdef PB_T1_TRACE
            std::fprintf(stderr, "[t3] t %.2f sweep: piece at %.0f mm, %.0f deg off the line: turn to it\n", t, best_mm_, (best_h_ - leg_h_) * 57.3f);
#endif
            C.turn(dh * 57.2958f); ++sphase_; return;
        }
        if (sphase_ == 3) {
            const float d = tof.ok[sensing::F] && tof.mm[sensing::F] < 400.0f ? tof.mm[sensing::F] : best_mm_;
            const float face = d + (robot::kTof[sensing::F].x - robot::kAxleX);
            const float rest = face + 25.0f - robot::kJawSeatMm;
            C.move(rest > 0.0f ? rest : 0.0f); measured_ = true; ++sphase_;
#ifdef PB_T1_TRACE
            std::fprintf(stderr, "[t3] t %.2f piece at %.0f mm: %.0f mm in\n", t, d, rest);
#endif
            return;
        }
        if (sphase_ == 5) { C.move(90.0f); sphase_ = 4; return; }   // nothing found: back to where it was
        next(C);   // -> GrabOp
    }

    enum Kind : uint8_t { Go, Approach, Back, GrabOp, PlaceOp, Finish };
    struct Op { Kind kind; float x, y; bool line; };
    static constexpr int kMaxOps = 24;
    Op plan_[kMaxOps]{};
    int n_ = 0, k_ = 0;

    void add(Kind k, float px = 0, float py = 0, bool line = false) { if (n_ < kMaxOps) plan_[n_++] = {k, px, py, line}; }

    void build_plan() {
        // 1. to the collection junction along the line
        add(Go, kJ1.x, kJ1.y, true);
        add(Go, kJ2.x, kJ2.y, true);
        // 2. our piece: along x = 2000 to ~15 cm before it, then measure and drive in, grab
        const Pt pc = blue_ ? kBlue : kGreen;
        const float sgn = pc.y > kJ2.y ? 1.0f : -1.0f;
        add(Go, pc.x, pc.y - sgn * (robot::kJawSeatMm + 130.0f), true);
        add(Approach, pc.x, pc.y - sgn * robot::kJawSeatMm, true);
        add(GrabOp);
        add(Back, kJ2.x, kJ2.y, true);                  // reverse back to the junction (no spin with the piece there)
        // 3. to the board's entrance edge, then to the grid line beside the winning cell
        add(Go, kJ3.x, kJ3.y, true);
        uint8_t row = 1, col = 1;
        if (!mission::loshu_num_to_rc(target_, row, col)) { row = 1; col = 1; }
        const float tx = kRowX[row], ty = kColY[col];
        // the horizontal grid line next to the target column: between it and the neighbour toward the middle
        // (col 0 -> line y 2900, col 2 -> line y 3200, middle col -> 2900)
        const float ly = col == 2 ? kLineY[2] : kLineY[1];
        add(Go, kJ3.x, ly, true);
        add(Go, tx, ly, true);
        // 4. face the cell, put the piece on its centre, back out
        add(Go, tx, ty - (ty > ly ? 1.0f : -1.0f) * robot::kJawSeatMm, false);
        add(PlaceOp, tx, ty);
        add(Back, tx, ly, false);
        // 5. leave west along the same line, down the west edge to y = 3050, to END
        add(Go, kWestX, ly, true);
        add(Go, kWestX, kEnd.y, true);
        add(Go, kEnd.x, kEnd.y, true);
        add(Finish);
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[t3] plan: %s piece, position %u = row %u col %u (%.0f,%.0f) via line y %.0f, %d steps\n",
                     blue_ ? "BLUE cylinder" : "GREEN cube", target_, row, col, tx, ty, ly, n_);
#endif
    }

    void begin(motion::Controller &C) {
        // turn to face the next point (Back: face away from it, it is reached in reverse)
        Op &o = plan_[k_];
        if (o.kind == GrabOp) { st = Grab; t_state = t; return; }
        if (o.kind == PlaceOp) { st = Place; t_state = t; return; }
        if (o.kind == Finish) { st = Done; return; }
        const float ax = x + robot::kAxleX * std::cos(h), ay = y + robot::kAxleX * std::sin(h);
        float want = std::atan2(o.y - ay, o.x - ax);
        // on a line (all of them run north-south or east-west): face along the line's axis, not at the point - a few
        // cm of position error made the robot leave the line diagonally (it missed the piece by 13 deg)
        if (o.line && o.kind != Approach) want = axis_of(want);
        if (o.kind == Approach) want = axis_of(want);
        if (o.kind == Back) want += 3.14159265f;
        float dh = want - h;
        while (dh > 3.14159265f) dh -= 6.2831853f;
        while (dh < -3.14159265f) dh += 6.2831853f;
        if (std::hypot(o.x - ax, o.y - ay) < 8.0f) dh = 0.0f;
        if (std::fabs(dh) > 0.05f) C.turn(dh * 57.2958f); else C.hold();
        st = Turn; t_state = t;
    }

    void start_move(motion::Controller &C, Op &o, float ax, float ay, const sensing::TofFilter &) {
        float d = std::hypot(o.x - ax, o.y - ay);
        measured_ = false;
        leg_h_ = std::atan2(o.y - ay, o.x - ax) + (o.kind == Back ? 3.14159265f : 0.0f);
        if (o.line || o.kind == Approach) {   // the distance along the line's axis
            const float a = axis_of(std::atan2(o.y - ay, o.x - ax));
            d = std::fabs((o.x - ax) * std::cos(a) + (o.y - ay) * std::sin(a));
            leg_h_ = a + (o.kind == Back ? 3.14159265f : 0.0f);
        }
        C.move(o.kind == Back ? -d : d);
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[t3] t %.2f step %d %s to (%.0f,%.0f): %.0f mm from (%.0f,%.0f) hd %.0f\n", t, k_,
                     o.kind == Go ? "go" : o.kind == Back ? "back" : "approach", o.x, o.y, d, ax, ay, h * 57.3f);
#endif
    }

    // on a line: steer onto it (QTR offset) and snap to crossing lines at junctions
    void on_line(motion::Controller &C, const Op &o, float ax, float ay) {
        if (!o.line || !C.line_seen()) { e0_valid_ = false; return; }
        const bool fwd = o.kind != Back;
        const bool crossing = C.junction();
        float e = C.line_now_mm();                             // + = line left of the sensor centre
        // HEADING from the line: angled to it, the line drifts sideways under the sensor as the robot drives:
        // d(offset) / d(distance) = sin(angle). The maze can hand over a heading 10 deg off (the robot then drove
        // diagonally into Section 3's wall); the line is the truth here.
        if (fwd && !crossing && std::fabs(e) < 20.0f) {
            const float s = C.distance_mm();
            if (!e0_valid_) { e0_ = e; s0_ = s; e0_valid_ = true; }
            else if (s - s0_ > 40.0f) {
                const float phi = std::atan2(e - e0_, s - s0_);   // + : the robot points right of the line
                if (std::fabs(phi) < 0.35f) {
                    // the robot's real heading is the line's axis minus phi; pull the belief halfway there
                    float dh = leg_h_ - phi - h;
                    while (dh > 3.14159265f) dh -= 6.2831853f;
                    while (dh < -3.14159265f) dh += 6.2831853f;
                    h += 0.5f * dh;
                }
                e0_ = e; s0_ = s;
            }
        } else e0_valid_ = false;
        if (fwd && !crossing) {                                // over a crossing the line sensor sees both lines
            const float es = e > 15.0f ? 15.0f : (e < -15.0f ? -15.0f : e);
            // steer toward the line and keep the leg's axis (the crossing lines must not turn the robot)
            float dh = leg_h_ - h;
            while (dh > 3.14159265f) dh -= 6.2831853f;
            while (dh < -3.14159265f) dh += 6.2831853f;
            C.steer(C.heading_rad() - C.move_heading() + 0.5f * dh + 0.012f * es);
        }
        if (!crossing && std::fabs(e) < 12.0f) {
            // across the line: its coordinate is known (vertical line: x, horizontal: y) - pull the belief onto it
            const float qx = ax + robot::kLineAheadMm * std::cos(h), qy = ay + robot::kLineAheadMm * std::sin(h);
            const float lx = qx - e * std::sin(h), ly = qy + e * std::cos(h);    // where the line is, by the belief
            const bool vertical = std::fabs(std::cos(leg_h_)) < 0.7f;
            if (vertical) { float best = 1e9f, sx = lx; for (float vx : kSnapX) if (std::fabs(vx - lx) < best) { best = std::fabs(vx - lx); sx = vx; }
                            if (best < 40.0f) x += 0.2f * (sx - lx); }
            else { float best = 1e9f, sy = ly; for (float hy : kSnapY) if (std::fabs(hy - ly) < best) { best = std::fabs(hy - ly); sy = hy; }
                   if (best < 40.0f) y += 0.2f * (sy - ly); }
        }
        if (C.junction() && t - last_snap_ > 0.4f) {
            // which crossing line is under the QTR (it sits kLineAheadMm ahead of the axle)? snap along the leg
            const float qx = ax + robot::kLineAheadMm * std::cos(h), qy = ay + robot::kLineAheadMm * std::sin(h);
            const bool along_x = std::fabs(std::cos(leg_h_)) > 0.7f;
            float best = 1e9f, snap = 0.0f;
            if (along_x) { for (float lx : kSnapX) if (std::fabs(lx - qx) < best) { best = std::fabs(lx - qx); snap = lx; } }
            else { for (float ly : kSnapY) if (std::fabs(ly - qy) < best) { best = std::fabs(ly - qy); snap = ly; } }
            if (best < 45.0f) {
                if (along_x) x += snap - qx; else y += snap - qy;
                last_snap_ = t;
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[t3] t %.2f junction: snapped %s by %.0f mm\n", t, along_x ? "x" : "y", along_x ? snap - qx : snap - qy);
#endif
            }
        }
    }

    static float axis_of(float a) {   // the nearest of 0, 90, 180, 270 deg
        const float q = std::round(a / 1.5707963f);
        return q * 1.5707963f;
    }
    void next(motion::Controller &C) {
        ++k_;
        if (k_ >= n_) { st = Done; return; }
        begin(C);
    }
    void fail(const char *why) {
        (void)why;
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[t3] t %.2f FAILED at step %d: %s\n", t, k_, why);
#endif
        st = Failed;
    }
    void odometry(const motion::Controller &C) {   // robot origin; the controller turns about the axle
        const float dd = C.distance_mm() - d_ref, dh = C.heading_rad() - h_ref;
        d_ref = C.distance_mm(); h_ref = C.heading_rad();
        float ax = x + robot::kAxleX * std::cos(h), ay = y + robot::kAxleX * std::sin(h);
        const float mid = h + 0.5f * dh;
        ax += dd * std::cos(mid); ay += dd * std::sin(mid);
        h += dh;
        x = ax - robot::kAxleX * std::cos(h); y = ay - robot::kAxleX * std::sin(h);
    }

    State st = Idle;
    Arm arm_ = Arm::Ready;
    bool blue_ = true, measured_ = false, searched_ = false;
    int sphase_ = 0;
    float best_mm_ = 1e9f, best_h_ = 0.0f, w_keep_ = 1.5f;
    uint8_t target_ = 7;
    float x = 0, y = 0, h = 0, h_ref = 0, d_ref = 0, t = 0, t_state = 0, leg_h_ = 0, last_snap_ = -1.0f;
    float e0_ = 0, s0_ = 0;          // line offset / distance at the last heading-from-line sample
    bool e0_valid_ = false;
};

}  // namespace trial3
