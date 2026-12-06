// Trial 1 (Cross the Fallen Stones): Red A -> Red B through the cube field, without touching anything.
// One file for the firmware and the simulator.
//
//   - the map starts with the arena's fixed walls (rulebook layout); the cubes are found by the 8 ToF as it drives
//   - route: mission::Section1Planner::plan_route (straight legs at any angle; turns on the spot only where the
//     real robot outline - body + arm - rotates clear; 12 mm safety margin, 6 mm if nothing else fits)
//   - drives a leg as turn-on-the-spot + straight move (motion_ctrl.hpp); every new ToF reading is mapped, and if
//     something new now lies on the rest of the leg it brakes and plans again; a fresh plan at every corner
//   - unknown space counts as free: it heads for Red B and discovers the cubes on the way
// Arena frame (mm): x along the long side from the left wall, y up from the bottom wall; robot ORIGIN pose
// (x, y, heading). The planner works with the wheel AXLE (8 mm ahead of the origin).
#pragma once
#include <cmath>
#include <cstdint>
#ifdef PB_T1_TRACE
#include <cstdio>
#endif

#include "mission_brain.hpp"
#include "motion_ctrl.hpp"
#include "sensing.hpp"
#include "trial1_layout.hpp"

#if defined(PB_SIM) || !defined(__arm__)
#define PB_AXI_BSS
#else
#define PB_AXI_BSS __attribute__((section(".axi_bss")))
#endif

namespace trial1 {

inline constexpr float kAxle = 8.0f;
inline constexpr float kStartX = 2315.0f, kStartY = 125.0f, kStartH = 3.14159265f;   // Red A, facing the field
inline constexpr float kGoalX = 220.0f, kGoalY = 1275.0f;                            // Red B tile centre (axle)

// the fixed walls of section 1 (rulebook arena): x0, x1, y0, y1 in mm
inline constexpr float kWalls[][4] = {
    {-6, 2446, -6, 6},        // bottom
    {-6, 6, -6, 1226},        // left
    {2434, 2446, -6, 1226},   // right
    {-6, 101, 1214, 1226},    // top, left of the chamber
    {339, 2446, 1214, 1226},  // top, right of the chamber
    {89, 101, 1226, 1324},    // chamber walls (the opening to Red B is 238 mm)
    {339, 351, 1226, 1324},
};

inline void map_box(mission::Section1Planner &P, const float (&w)[4]) {
    {
        for (float x = w[0]; x <= w[1]; x += 3.0f) { P.mark_prior_surface(x, w[2]); P.mark_prior_surface(x, w[3]); }
        for (float y = w[2]; y <= w[3]; y += 3.0f) { P.mark_prior_surface(w[0], y); P.mark_prior_surface(w[1], y); }
        // every 25 mm cell the wall overlaps (thin walls: sample by cell, not by a fixed step from the edge)
        const auto c0 = mission::Section1Planner::world_to_cell(w[0], w[2]), c1 = mission::Section1Planner::world_to_cell(w[1], w[3]);
        for (int gy = c0.gy; gy <= c1.gy; ++gy)
            for (int gx = c0.gx; gx <= c1.gx; ++gx) P.mark(gx, gy);
    }
}
inline void map_walls(mission::Section1Planner &P) { for (const auto &w : kWalls) map_box(P, w); }
inline void map_cubes(mission::Section1Planner &P) { for (const auto &w : kCubes) map_box(P, w); }

// Pose correction against the map: try small shifts of the robot ORIGIN pose (x, y mm, h rad) and keep the one where
// the ToF readings best match the distances the map predicts (each sensor = nearest surface in its 25 deg cone).
// Returns how many sensors took part (0 = no correction).
inline int localize(const mission::Section1Planner &P, const sensing::TofFilter &tf, float &x, float &y, float &h) {
    auto cost = [&](float px, float py, float ph, int &used) {
        float c = 0.0f;
        used = 0;
        const float cy = std::cos(ph), sy = std::sin(ph);
        for (int i = 0; i < 8; ++i) {
            if (!tf.ok[i] || tf.mm[i] > 1200.0f) continue;
            const auto &s = sensing::kTof[i];
            const float sx = px + s.x * cy - s.y * sy, syw = py + s.x * sy + s.y * cy, a = ph + s.yaw_deg * 0.0174533f;
            float pred = 1800.0f;
            for (int k = -2; k <= 2; ++k) pred = std::fmin(pred, P.predict(sx, syw, a + 0.109f * static_cast<float>(k)));
            const float e = std::fabs(tf.mm[i] - pred);
            c += e < 60.0f ? e : 60.0f;   // robust: a reading the map can't explain costs at most 60
            ++used;
        }
        return c;
    };
    int used = 0;
    const float c0 = cost(x, y, h, used);
    if (used < 3) return 0;
    float bx = x, by = y, bh = h, bc = c0;
    // position only: the gyro heading is already good to ~1 deg, and with 8 narrow cones near shallow walls the
    // heading is what the match gets wrong (it turned a true 128 deg into 123 in the simulator)
    for (int ih = 0; ih <= 0; ++ih)                  // 10 mm steps
        for (int ix = -3; ix <= 3; ++ix)
            for (int iy = -3; iy <= 3; ++iy) {
                int u;
                const float c = cost(x + 10.0f * ix, y + 10.0f * iy, h + 0.01745f * ih, u);
                if (c < bc) { bc = c; bx = x + 10.0f * ix; by = y + 10.0f * iy; bh = h + 0.01745f * ih; }
            }
    const float cx = bx, cyy = by, ch = bh;
    for (int ih = 0; ih <= 0; ++ih)                  // refine: 4 mm
        for (int ix = -2; ix <= 2; ++ix)
            for (int iy = -2; iy <= 2; ++iy) {
                int u;
                const float c = cost(cx + 4.0f * ix, cyy + 4.0f * iy, ch + 0.007f * ih, u);
                if (c < bc) { bc = c; bx = cx + 4.0f * ix; by = cyy + 4.0f * iy; bh = ch + 0.007f * ih; }
            }
    // only a clear improvement that also fits well (average error under 15 mm), at most 20 mm / 3 deg per stop
    int u2 = 0;
    cost(bx, by, bh, u2);
    if (u2 >= 4 && bc < 0.8f * c0 - 5.0f && bc / static_cast<float>(u2) < 15.0f &&
        std::fabs(bx - x) <= 20.0f && std::fabs(by - y) <= 20.0f && std::fabs(bh - h) <= 0.0524f) {
        x = bx; y = by; h = bh;
    }
    return used;
}

class Runner {
public:
    enum State : uint8_t { Idle, Plan, Turn, Drive, Done, Failed, BackOff };

    // use_layout: start with the official cube layout on the map (the ToF corrects it); false = discover everything
    void start(motion::Controller &C, mission::Section1Planner &P, bool use_layout = true, float x0 = kStartX,
               float y0 = kStartY, float h0 = kStartH) {
        P.reset();
        map_walls(P);
        if (use_layout) map_cubes(P);
        // gentle motion in the cube field: the trained limits (2.8 rad/s, 40 rad/s^2 turns) are tuned for open
        // floor; fast turns on the spot skid the tyres and every skid is pose error in lanes with ~30 mm to spare
        if (C.P.v_max > 150.0f) C.P.v_max = 150.0f;
        if (C.P.w_max > 1.5f) C.P.w_max = 1.5f;
        if (C.P.alpha_max > 10.0f) C.P.alpha_max = 10.0f;
        if (C.P.a_acc > 600.0f) C.P.a_acc = 600.0f;
        x = x0; y = y0; h = h0;
        h_ref = C.heading_rad(); d_ref = C.distance_mm();
        st = Plan; t = 0; t_state = 0; replans = 0; legs = 0; stops = 0;
    }
    State state() const { return st; }
    float pos_x() const { return x; }
    float pos_y() const { return y; }
    float heading() const { return h; }
    int legs_driven() const { return legs; }
    int replans_done() const { return replans; }
    int route_len() const { return n; }

    // a new ToF reading (30 Hz): put it on the map; if something now blocks the rest of the leg, brake
    void on_tof(motion::Controller &C, mission::Section1Planner &P, const sensing::TofFilter &tf) {
        last_tf = tf;
        if (st == Plan && C.done() && !localized) {          // standing still
            const float ox = x, oy = y, oh = h;
            // pose correction is off: with 8 narrow cones its match score is too flat (it moved the heading +-4 deg
            // on a robot standing still in the simulator); odometry alone stays within ~1 deg / 20 mm here
            if (use_localize) localize(P, tf, x, y, h);
            localized = true;
#ifdef PB_T1_TRACE
            std::fprintf(stderr, "[t1] localize: (%.0f,%.0f,%.1f) -> (%.0f,%.0f,%.1f)\n", ox, oy, oh * 57.3f, x, y, h * 57.3f);
#endif
            (void)ox; (void)oy; (void)oh;
        }
        correct_from_sides(P, tf, st == Drive || (st == Plan && C.done()));
        P.integrate_tof(x, y, h, tf);
        tof_ok_b = tf.ok[sensing::B]; tof_b = tf.mm[sensing::B]; tof_ok_f = tf.ok[sensing::F]; tof_f = tf.mm[sensing::F];
        if (st == Drive) {
            const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
            // while driving, stop only for something that would really be touched (the margin is for planning)
            const int keep = P.margin_cells;
            P.margin_cells = 0;
            const bool blocked = !P.segment_clear(ax, ay, route[leg].x, route[leg].y, 0.0f);
            P.margin_cells = keep;
            if (blocked) {
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[t1] t %.2f new obstacle on the leg at (%.0f,%.0f) hd %.0f: stop\n", t, ax, ay, h * 57.3f);
#endif
                C.stop(); st = Plan; localized = false; t_state = t; ++stops;
            }
        }
    }

    void step(motion::Controller &C, mission::Section1Planner &P) {
        t += motion::kDt;
        odometry(C);
        switch (st) {
            case Idle: case Done: case Failed: return;
            case Plan: {
                if (!C.done() || t - t_state < 0.1f || !localized) return;   // standing still, pose fixed, fresh ToF
                const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
                if (std::hypot(kGoalX - ax, kGoalY - ay) < 30.0f) { st = Done; return; }
                n = P.plan_route(ax, ay, h, kGoalX, kGoalY, route);
                ++replans;
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[t1] t %.2f plan #%d from axle (%.0f,%.0f) hd %.0f -> %d points", t, replans, ax, ay, h * 57.3f, n);
                for (int i = 0; i < n; ++i) std::fprintf(stderr, " (%.0f,%.0f)", route[i].x, route[i].y);
                std::fprintf(stderr, "\n");
#endif
                if (n <= 0) {
                    ++fails_in_row;
#ifdef PB_T1_TRACE
                    if (fails_in_row == 1) { P.dump("t1_map.bin"); std::fprintf(stderr, "[t1] map dumped (pose %.1f %.1f %.4f)\n", ax, ay, h); }
#endif
                    if (fails_in_row > 40) { st = Failed; return; }   // 40 failed plans in a row (backing off between)
                    if (fails_in_row % 3 == 0) {   // boxed in: back off 60 mm (or creep forward) where the ToF says it's clear
                        const bool back_free = !tof_ok_b || tof_b > 160.0f, front_free = !tof_ok_f || tof_f > 200.0f;
                        if (back_free) { C.move(-60.0f); st = BackOff; } else if (front_free) { C.move(40.0f); st = BackOff; }
                    }
                    t_state = t;
                    return;
                }
                fails_in_row = 0;
                leg = 0;
                begin_leg(C);
                return;
            }
            case Turn:
                if (C.done()) {
                    const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
                    C.move(std::hypot(route[leg].x - ax, route[leg].y - ay));
                    leg_x0 = ax; leg_y0 = ay;
                    st = Drive; t_state = t;
                }
                return;
            case Drive:
                follow_line(C);
                if (C.done()) { ++legs; st = Plan; localized = false; t_state = t; }   // a fresh plan at every corner (the map grew)
                return;
            case BackOff:
                if (C.done()) { st = Plan; localized = false; t_state = t; }
                return;
        }
    }

private:
    void begin_leg(motion::Controller &C) {
        const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
        const float want = std::atan2(route[leg].y - ay, route[leg].x - ax);
        float dh = want - h;
        while (dh > 3.14159265f) dh -= 6.2831853f;
        while (dh < -3.14159265f) dh += 6.2831853f;
        if (std::fabs(dh) > 0.035f) { C.turn(dh * 57.2958f); st = Turn; }
        else { C.move(std::hypot(route[leg].x - ax, route[leg].y - ay)); leg_x0 = ax; leg_y0 = ay; st = Drive; }
        t_state = t;
    }
    // Small, safe pose corrections: the side sensors look square at the lane's walls / cubes, so their nearest
    // point is the perpendicular one and the reading can be compared with the map directly. Each agreeing reading
    // (within 40 mm) moves the believed position sideways by 15 % of the difference; the front sensor does the
    // same along the heading when the robot stands facing a known surface.
    void correct_from_sides(const mission::Section1Planner &P, const sensing::TofFilter &tf, bool allowed) {
        if (!allowed) return;
        const float cy = std::cos(h), sy = std::sin(h);
        auto pred_of = [&](int i) {
            const auto &s = sensing::kTof[i];
            const float sx = x + s.x * cy - s.y * sy, syw = y + s.x * sy + s.y * cy, a = h + s.yaw_deg * 0.0174533f;
            float p = 1800.0f;
            for (int k = -2; k <= 2; ++k) p = std::fmin(p, P.predict(sx, syw, a + 0.109f * static_cast<float>(k)));
            return p;
        };
        float lat = 0.0f;   // + = the robot is really further LEFT than believed
        int n = 0;
        if (tf.ok[sensing::L] && tf.mm[sensing::L] < 350.0f) {
            const float e = pred_of(sensing::L) - tf.mm[sensing::L];   // closer to the left thing than predicted
            if (std::fabs(e) < 40.0f) { lat += e; ++n; }
        }
        if (tf.ok[sensing::R] && tf.mm[sensing::R] < 350.0f) {
            const float e = tf.mm[sensing::R] - pred_of(sensing::R);   // further from the right thing than predicted
            if (std::fabs(e) < 40.0f) { lat += e; ++n; }
        }
        if (n) { lat = 0.15f * lat / n; x += -sy * lat; y += cy * lat; }
        if (st == Plan && tf.ok[sensing::F] && tf.mm[sensing::F] < 350.0f) {
            const float e = pred_of(sensing::F) - tf.mm[sensing::F];   // + = really further forward
            if (std::fabs(e) < 40.0f) { x += cy * 0.15f * e; y += sy * 0.15f * e; }
        }
    }
    // stay ON the planned line: aim at a point 80 mm further along it (pure pursuit), so a small heading error
    // can't turn into sideways drift in a lane with ~30 mm to spare
    void follow_line(motion::Controller &C) {
        const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
        const float lx = route[leg].x - leg_x0, ly = route[leg].y - leg_y0, L = std::hypot(lx, ly);
        if (L < 60.0f) return;
        const float ux = lx / L, uy = ly / L;
        const float along = (ax - leg_x0) * ux + (ay - leg_y0) * uy;
        if (L - along < 40.0f) return;                           // nearly there: just finish the move
        const float px = leg_x0 + ux * (along + 80.0f), py = leg_y0 + uy * (along + 80.0f);
        float want = std::atan2(py - ay, px - ax) - h;           // heading change wanted (arena frame)
        while (want > 3.14159265f) want -= 6.2831853f;
        while (want < -3.14159265f) want += 6.2831853f;
        if (want > 0.3f) want = 0.3f;
        if (want < -0.3f) want = -0.3f;
        // controller frame: the heading the move started with + (current offset + wanted change)
        C.steer(C.heading_rad() - C.move_heading() + want);
    }
    void odometry(const motion::Controller &C) {   // robot origin; the controller turns about the axle
        const float dd = C.distance_mm() - d_ref, dh = C.heading_rad() - h_ref;
        d_ref = C.distance_mm(); h_ref = C.heading_rad();
        float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
        const float mid = h + 0.5f * dh;
        ax += dd * std::cos(mid); ay += dd * std::sin(mid);
        h += dh;
        x = ax - kAxle * std::cos(h); y = ay - kAxle * std::sin(h);
    }

    State st = Idle;
    mission::Section1Planner::Pt route[mission::Section1Planner::kMaxRoute]{};
    int n = 0, leg = 0, replans = 0, legs = 0, stops = 0, fails_in_row = 0;
    bool tof_ok_b = false, tof_ok_f = false, localized = false, use_localize = false;   // see localize(): not reliable yet
    sensing::TofFilter last_tf{};
    float tof_b = 2000.0f, tof_f = 2000.0f;
    float x = kStartX, y = kStartY, h = kStartH, h_ref = 0, d_ref = 0, t = 0, t_state = 0, leg_x0 = 0, leg_y0 = 0;
};

}  // namespace trial1
