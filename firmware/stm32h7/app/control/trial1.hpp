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
inline constexpr float kGoalX = 220.0f, kGoalY = 1275.0f;
inline constexpr float kStageY = kGoalY - 175.0f;   // staging point south of the Red B chamber (axle), facing north                            // Red B tile centre (axle)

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
    enum State : uint8_t { Idle, Plan, Turn, Drive, Done, Failed, BackOff, PanScan, Cruise, Recover };

    // use_layout: start with the official cube layout on the map (the ToF corrects it); false = discover everything
    void start(motion::Controller &C, mission::Section1Planner &P, bool use_layout = true, float x0 = kStartX,
               float y0 = kStartY, float h0 = kStartH) {
        P.reset();
        map_walls(P);
        if (use_layout) map_cubes(P);
        // gentle motion in the cube field: fast turns skid tyres and create pose drift in tight lanes
        if (C.P.v_max > 150.0f) C.P.v_max = 150.0f;
        base_vmax_ = C.P.v_max;
        if (C.P.w_max > 1.4f) C.P.w_max = 1.4f;
        if (C.P.alpha_max > 9.0f) C.P.alpha_max = 9.0f;
        if (C.P.a_acc > 550.0f) C.P.a_acc = 550.0f;
        x = x0; y = y0; h = h0;
        h_ref = C.heading_rad(); d_ref = C.distance_mm();
        // Start with a quick 3-angle panoramic camera sweep (-42 -> 0 -> +42 deg) before moving!
        st = enable_pan_scan ? PanScan : Plan;
        scan_idx_ = 0;
        cam_pan_ = enable_pan_scan ? kScanAngles[0] : 0.0f;
        cam_tilt_ = 32.0f;
        t = 0; t_state = 0; replans = 0; legs = 0; stops = 0; fails_in_row = 0; localized = false;
    }
    void (*before_plan)() = nullptr;   // firmware: stop the motors (a plan can take a few hundred ms on the MCU)
    // The camera is a GUIDE in Trial 1, not a range sensor: the 8 ToF + odometry + the known layout drive. No
    // stop-and-look pan scans (0.5 s at every stop) and no camera "hits" in the obstacle map (the real ESP32-CAM
    // can't range a ray; the simulator's stand-in left phantoms that sealed the lane to Red B).
    bool enable_pan_scan = false;     // Pan-Tilt Mars Rover panoramic optical scan before moving / after stops
    bool use_camera_map = false;      // camera rays / gaps written into the obstacle map
    // full run: the chamber walls on Red B showed the robot is really at origin x = x_new (mm): take it and plan back
    // onto Red B (the planner reverses out of the chamber first if it can't turn there)
    void resume_at_x(float x_new) { x = x_new; st = Plan; localized = false; fails_in_row = 0; t_state = t; }
    State state() const { return st; }
    float pos_x() const { return x; }
    float pos_y() const { return y; }
    float heading() const { return h; }
    float cam_pan_cmd() const { return cam_pan_; }
    float cam_tilt_cmd() const { return cam_tilt_; }
    bool  want_cam_scan() const { return st == PanScan && (t - t_state >= 0.08f); }
    int legs_driven() const { return legs; }
    int replans_done() const { return replans; }
    int route_len() const { return n; }

    // Feed a panned camera optical ray (from ESP32-CAM virtual LiDAR or MuJoCo cam_scan_ray) into the fine map
    void on_camera_ray(mission::Section1Planner &P, float actual_pan_deg, float ray_rel_deg, float dist_mm, bool hit) {
        if (st == Idle || st == Done || st == Failed || !use_camera_map) return;
        P.integrate_camera_ray(x, y, h, actual_pan_deg, ray_rel_deg, dist_mm, hit);
    }

    // Feed ESP32-CAM free-space gap estimate (adjusted by current horizontal pan angle!)
    void on_camera_gap(mission::Section1Planner &P, float actual_pan_deg, float gap_deg, float gap_cm) {
        if (st == Idle || st == Done || st == Failed || gap_cm < 12.0f || !use_camera_map) return;
        P.integrate_camera_gap(x, y, h + actual_pan_deg * 0.0174533f, gap_deg, gap_cm);
    }

    // a new ToF reading (30 Hz): put it on the map; heavy corner protection brakes early before touching cubes!
    void on_tof(motion::Controller &C, mission::Section1Planner &P, const sensing::TofFilter &tf) {
        last_tf = tf;
        if ((st == Plan || st == PanScan) && C.done() && !localized) {          // standing still
            const float ox = x, oy = y, oh = h;
            if (use_localize) localize(P, tf, x, y, h);
            localized = true;
#ifdef PB_T1_TRACE
            std::fprintf(stderr, "[t1] localize: (%.0f,%.0f,%.1f) -> (%.0f,%.0f,%.1f)\n", ox, oy, oh * 57.3f, x, y, h * 57.3f);
#endif
            (void)ox; (void)oy; (void)oh;
        }
        correct_from_sides(P, tf, st == Drive || st == Cruise || ((st == Plan || st == PanScan) && C.done()));
        P.integrate_tof(x, y, h, tf);
        tof_ok_b = tf.ok[sensing::B]; tof_b = tf.mm[sensing::B]; tof_ok_f = tf.ok[sensing::F]; tof_f = tf.mm[sensing::F];
        if (st == Drive || st == Cruise) {
            // 1. Dynamic corner speed cushion: slow down smoothly to 95 mm/s near any cube corner!
            static constexpr int kGuardIds[5] = {sensing::FL45, sensing::FR45, sensing::L, sensing::R, sensing::F};
            float near_mm = 999.0f;
            for (int k = 0; k < 5; ++k) {
                const int si = kGuardIds[k];
                if (tf.ok[si] && tf.mm[si] < near_mm) near_mm = tf.mm[si];
            }
            C.P.v_max = (near_mm < 155.0f) ? 95.0f : base_vmax_;
            // smooth drive: look AHEAD. A cube beside the lane is passed on purpose (the route keeps 18 mm from it);
            // something in front within 250 mm scales the speed down to 95 mm/s at 100 mm; only a very close side
            // (< 70 mm) slows it (130 mm/s)
            float front = 999.0f, side = 999.0f;
            static constexpr int kFront[3] = {sensing::F, sensing::FL45, sensing::FR45};
            static constexpr int kSide[4] = {sensing::L, sensing::R, sensing::FL70, sensing::FR70};
            for (int si : kFront) if (tf.ok[si] && tf.mm[si] < front) front = tf.mm[si];
            for (int si : kSide) if (tf.ok[si] && tf.mm[si] < side) side = tf.mm[si];
            float cap = kCruiseV;
            if (front < 250.0f) cap = std::fmax(95.0f, std::fmin(cap, 95.0f + (front - 100.0f) * (kCruiseV - 95.0f) / 150.0f));
            if (side < 70.0f) cap = std::fmin(cap, 130.0f);
            near_mm_ = cap;   // (Cruise reads it as its speed cap)

            // 2. Direct hardware VL53L0X corner emergency guard (prevents brushing front-45 or front cube corners!)
            const float v_now = 0.5f * (C.v_est[0] + C.v_est[1]);
            const float brake = (v_now > 0.0f) ? (v_now * v_now / (2.0f * C.P.a_dec)) : 0.0f;
            // ...but only for what the map doesn't explain: the route passes known cubes on purpose (planned with a
            // margin), and braking for them made a brake / re-plan / brake loop in Design 3's tight lanes
            const float cyh = std::cos(h), syh = std::sin(h);
            auto unexpected = [&](int i, float limit) {
                if (!tf.ok[i] || tf.mm[i] >= limit) return false;
                // about to touch: always. 25 mm: the route may pass 18 mm from a known cube on purpose and the 45 deg
                // sensors sit ~12 mm inside the body edge, so a legal pass reads 30-40 mm (45 mm stopped the robot there)
                if (tf.mm[i] < 25.0f) return true;
                const auto &sp = sensing::kTof[i];
                const float sx = x + sp.x * cyh - sp.y * syh, syw = y + sp.x * syh + sp.y * cyh, a0 = h + sp.yaw_deg * 0.0174533f;
                float pred = 1800.0f;
                for (int k = -2; k <= 2; ++k) pred = std::fmin(pred, P.predict(sx, syw, a0 + 0.109f * static_cast<float>(k)));
                // the SAME test as the mapper (integrate_tof): a reading it calls "explained" must not stop the robot,
                // or the guard stops, the map stays unchanged and the planner hands back the same route (stop loop)
                if (tf.mm[i] >= pred - 60.0f) return false;
                const float hx = sx + tf.mm[i] * std::cos(a0), hy = syw + tf.mm[i] * std::sin(a0);
                if (P.near_prior(hx, hy, 80.0f)) return false;
                guard_id_ = i;
                return true;
            };
            guard_id_ = -1;
            const bool corner_hit = unexpected(sensing::F, 105.0f + brake) || unexpected(sensing::FL45, 80.0f + 0.6f * brake) ||
                                    unexpected(sensing::FR45, 80.0f + 0.6f * brake);

            // 3. Map check along remaining leg ONLY when a NEW obstacle was added since this route was planned!
            //    Checking only when map_version changed prevents contradicting a brand-new mc=0 route 0.01 s later.
            const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
            bool map_blocked = false;
            if (!corner_hit && P.map_version() != plan_ver_) {
                const int keep = P.margin_cells;
                P.margin_cells = 1;
                P.new_only = true;
                map_blocked = !P.segment_clear_from(ax, ay, route[leg].x, route[leg].y, true);
                P.new_only = false;
                P.margin_cells = keep;
            }
            const bool blocked = corner_hit || map_blocked;
            if (blocked) {
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[t1] t %.2f corner/obstacle guard at (%.0f,%.0f) hd %.0f (corner=%d tof%d %.0f mm): brake & pan-scan\n",
                             t, ax, ay, h * 57.3f, corner_hit ? 1 : 0, guard_id_ + 1, guard_id_ >= 0 ? tf.mm[guard_id_] : 0.0f);
#endif
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[t1]   brake: v %.0f, brake %.0f mm, a_dec %.0f, v_max %.0f\n", v_now, brake, C.P.a_dec, C.P.v_max);
#endif
                C.stop();
                st = enable_pan_scan ? PanScan : Plan;
                scan_idx_ = 0;
                cam_pan_ = enable_pan_scan ? kScanAngles[0] : 0.0f;
                cam_tilt_ = 32.0f;
                localized = false; t_state = t; ++stops;
            }
        }
    }

    void step(motion::Controller &C, mission::Section1Planner &P) {
        t += motion::kDt;
        odometry(C);
        // STALL (PeraBots_UC back_off_and_scan): wheels driven but not turning while moving = touching something.
        // Back away (reverse if the rear is clear, else forward), look left and right (the ToF map the area),
        // face the old heading again, forget what was learned close by, then plan again.
        if ((st == Cruise || st == Drive || st == Turn) && C.stall.stuck) {
            ++stalls_;
#ifdef PB_T1_TRACE
            std::fprintf(stderr, "[t1] t %.2f STALL at (%.0f,%.0f) hd %.0f in state %d: back off and scan\n", t, x, y, h * 57.3f, static_cast<int>(st));
#endif
            C.stall.t = 0.0f; C.stall.stuck = false;
            rec_phase_ = 0; rec_h_ = C.heading_rad();
            const bool back_free = !tof_ok_b || tof_b > 120.0f;
            C.move(back_free ? -50.0f : 35.0f);
            st = Recover; t_state = t;
            return;
        }
        switch (st) {
            case Idle: case Done: case Failed: return;
            case PanScan: {
#ifdef PB_T1_TRACE
                if (static_cast<int>(t * 4.0f) != static_cast<int>((t - motion::kDt) * 4.0f))
                    std::fprintf(stderr, "[t1] t %.2f panscan: done %d mode %d v %.0f %.0f dist %.0f\n", t, C.done(),
                                 static_cast<int>(C.mode_now()), C.v_est[0], C.v_est[1], C.distance_mm());
#endif
                // Fast 3-angle panoramic Mars Rover Mast sweep (-42 -> 0 -> +42 deg at tilt=32 deg):
                // turns 66 deg FOV into 150 deg optical LiDAR BEFORE planning or moving!
                if (!C.done()) { t_state = t; return; }
                cam_pan_ = kScanAngles[scan_idx_];
                cam_tilt_ = 32.0f;
                if (t - t_state < 0.16f) return;   // wait for 360 dps SG90 pan settle + fresh camera frame
                ++scan_idx_;
                if (scan_idx_ < 3) {
                    cam_pan_ = kScanAngles[scan_idx_];
                    t_state = t;
                    return;
                }
                cam_pan_ = 0.0f;
                cam_tilt_ = 34.0f;
                st = Plan; t_state = t;
                return;
            }
            case Plan: {
                if (!C.done() || t - t_state < 0.1f || !localized) return;   // standing still, pose fixed, fresh ToF
                const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
                if (std::hypot(kGoalX - ax, kGoalY - ay) < 30.0f) { st = Done; return; }
                // Red B sits in a 238 mm chamber: drive in straight, like parking. Plan to a staging point 175 mm
                // south of it facing north (the planner checks that turn fits), then straight in. Turning inside
                // the chamber touched its walls and left the maze start 40-50 deg off (Design 4, 8 Dec).
                {
                    float dn = h - 1.5707963f;
                    while (dn > 3.14159265f) dn -= 6.2831853f;
                    while (dn < -3.14159265f) dn += 6.2831853f;
                    const bool on_line = std::fabs(ax - kGoalX) < 22.0f && ay > kStageY - 45.0f && ay < kGoalY + 20.0f;
                    if (on_line && std::fabs(dn) < 0.10f) {                 // lined up: straight in
                        route[0] = {kGoalX, kGoalY}; n = 1; leg = 0; fails_in_row = 0; plan_ver_ = P.map_version();
                        ++replans;
                        begin_leg(C, P);
                        return;
                    }
                    if (std::hypot(kGoalX - ax, kStageY - ay) < 20.0f) {   // at the staging point (< on_line): face north
                        C.turn(-dn * 57.2958f); st = BackOff; t_state = t;   // BackOff: wait for the turn, then Plan
                        return;
                    }
                }
                // Boxed in (after a brake or a stall next to a cube): if neither a 90 deg turn left nor right fits
                // here with 6 mm to spare, back straight out first (the way it came is free), up to twice, and only
                // then plan. 8 Dec: planning from here returned "no route", the fallback forgot the cube it had just
                // seen, and the next plan turned on the spot into it (right jaw, 3 stalls in 10 s).
                if (backouts_ < 2 && backout_on()) {
                    const int keep = P.margin_cells;
                    P.margin_cells = 1;
                    const bool turn_room = P.sweep_clear(ax, ay, h, h + 1.5708f) || P.sweep_clear(ax, ay, h, h - 1.5708f);
                    P.margin_cells = keep;
                    const float back_room = tof_ok_b ? tof_b - 40.0f : 120.0f;
                    if (!turn_room && back_room > 25.0f) {
                        const float d = back_room > 80.0f ? 80.0f : back_room;
                        ++backouts_;
#ifdef PB_T1_TRACE
                        std::fprintf(stderr, "[t1] t %.2f no room to turn at (%.0f,%.0f) hd %.0f: back straight out %.0f mm first (%d)\n",
                                     t, ax, ay, h * 57.3f, d, backouts_);
#endif
                        C.move(-d); st = BackOff; t_state = t;
                        return;
                    }
                }
                if (before_plan) before_plan();   // motors off: planning blocks the control loop for a while
                n = P.plan_route(ax, ay, h, kGoalX, kStageY, route, true, 1.5707963f);
                if (n <= 0) n = P.plan_route(ax, ay, h, kGoalX, kGoalY, route);   // no staging route: straight to Red B
                ++replans;
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[t1] t %.2f plan #%d from axle (%.0f,%.0f) hd %.0f -> %d points", t, replans, ax, ay, h * 57.3f, n);
                for (int i = 0; i < n; ++i) std::fprintf(stderr, " (%.0f,%.0f)", route[i].x, route[i].y);
                std::fprintf(stderr, "\n");
#endif
                if (n <= 0) {
                    ++fails_in_row;
                    // Safety nets from the PeraBots_UC submission (in this order):
                    //  1. forget what was LEARNED within 20 cm (drift and phantoms near the robot box it in)
                    //  2. drive reactively toward the goal a little (turn toward it if the turn fits, or creep on)
                    //  3. same failure spot again and again: stamp it a dead end so the routes go elsewhere
                    // (the cube right next to the robot is usually REAL: forget only after backing out was tried)
                    if (fails_in_row == 2 && (backouts_ >= 2 || !backout_on())) { P.forget_near(ax, ay, 220.0f); t_state = t; return; }
                    // Fast escape well under the 15 s no-progress rulebook limit:
                    if (fails_in_row == 5 || fails_in_row == 11) { P.forget_near(ax, ay, 3000.0f); t_state = t; return; }
                    if (fails_in_row == 3 || fails_in_row == 6 || fails_in_row % 4 == 0) {
                        if (std::hypot(ax - fail_x_, ay - fail_y_) < 50.0f) { if (++fail_here_ >= 2) P.mark_dead_end(ax, ay, h); }
                        else { fail_here_ = 1; fail_x_ = ax; fail_y_ = ay; }
                        float dh = std::atan2(kGoalY - ay, kGoalX - ax) - h;
                        while (dh > 3.14159265f) dh -= 6.2831853f;
                        while (dh < -3.14159265f) dh += 6.2831853f;
                        dh = dh > 0.5f ? 0.5f : (dh < -0.5f ? -0.5f : dh);
                        const int keep = P.margin_cells;
                        P.margin_cells = 0;
                        const bool turn_fits = std::fabs(dh) > 0.1f && P.sweep_clear(ax, ay, h, h + dh);
                        P.margin_cells = keep;
                        if (turn_fits) { C.turn(dh * 57.2958f); st = BackOff; }
                        else if (!tof_ok_b || tof_b > 140.0f) { C.move(-65.0f); st = BackOff; }
                        else if (!tof_ok_f || tof_f > 220.0f) { C.move(85.0f); st = BackOff; }
                        t_state = t;
                        return;
                    }
#ifdef PB_T1_TRACE
                    if (fails_in_row == 1) { P.dump("t1_map.bin"); std::fprintf(stderr, "[t1] map dumped (pose %.1f %.1f %.4f)\n", ax, ay, h); }
#endif
                    if (fails_in_row > 22) { st = Failed; return; }
                    if (fails_in_row % 3 == 0) {
                        const bool back_free = !tof_ok_b || tof_b > 140.0f, front_free = !tof_ok_f || tof_f > 200.0f;
                        if (back_free) { C.move(-65.0f); st = BackOff; } else if (front_free) { C.move(45.0f); st = BackOff; }
                    }
                    t_state = t;
                    return;
                }
                fails_in_row = 0; backouts_ = 0;
                leg = 0;
                plan_ver_ = P.map_version();
                begin_leg(C, P);
                return;
            }
            case Turn: {
                // Active Look-Into-Turn panning: aim the Mars Rover Mast into the turn corridor before we arrive!
                const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
                float rem = std::atan2(route[leg].y - ay, route[leg].x - ax) - h;
                while (rem > 3.14159265f) rem -= 6.2831853f;
                while (rem < -3.14159265f) rem += 6.2831853f;
                float want_pan = rem * 57.2958f;
                if (want_pan > 50.0f) want_pan = 50.0f;
                if (want_pan < -50.0f) want_pan = -50.0f;
                cam_pan_ = want_pan;
                cam_tilt_ = 38.0f;
                if (C.done()) {
                    cam_pan_ = 0.0f; cam_tilt_ = 34.0f;
                    if (smooth) { start_cruise(C, P, ax, ay); return; }
                    C.move(std::hypot(route[leg].x - ax, route[leg].y - ay));
                    leg_x0 = ax; leg_y0 = ay;
                    st = Drive; t_state = t;
                }
                return;
            }
            case Cruise: {
                cam_pan_ = 0.0f;
                const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
                cam_tilt_ = (std::hypot(kGoalX - ax, kGoalY - ay) < 350.0f) ? 48.0f : 34.0f;
                cruise_step(C, P, ax, ay);
                return;
            }
            case Drive: {
                const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
                // Dip camera vertically as we approach Red B to verify the red arrival tile early!
                cam_pan_ = 0.0f;
                cam_tilt_ = (std::hypot(kGoalX - ax, kGoalY - ay) < 350.0f) ? 48.0f : 34.0f;
                follow_line(C);
                if (C.done()) {
                    ++legs;
                    // the next leg of the same route, unless the map changed since it was planned (re-planning at
                    // every corner cost a long pause each time)
                    if (leg + 1 < n && P.map_version() == plan_ver_) { ++leg; begin_leg(C, P); }
                    else { st = Plan; localized = false; t_state = t; }
                }
                else if (t - t_state > 8.0f) { C.stop(); st = Plan; localized = false; t_state = t; }   // leg timeout (UC: 8 s)
                return;
            }
            case Recover: {
                // 0 back away -> 1 look +25 deg -> 2 look -25 deg -> 3 back to the old heading -> plan
                if (!C.done() && t - t_state < 3.0f) return;
                const float now = C.heading_rad();
                // the look-around turns only where they fit (a stalled robot is next to something by definition)
                auto fits = [&](float dth) {
                    const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
                    const int keep = P.margin_cells; P.margin_cells = 0;
                    const bool ok = P.sweep_clear(ax, ay, h, h + dth);
                    P.margin_cells = keep; return ok;
                };
                const bool chk = backout_on();   // SIM_T1_BACKOUT=0: the old behaviour, for A/B tests
                if (rec_phase_ == 0) { if (!chk || fits(0.436f)) C.turn(25.0f); else { rec_phase_ = 2; t_state = t; return; } }
                else if (rec_phase_ == 1) { if (!chk || fits(-0.873f)) C.turn(-50.0f); }
                else if (rec_phase_ == 2) { C.turn((rec_h_ - now) * 57.2958f); }
                else {
                    const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
                    P.forget_near(ax, ay, 150.0f);
                    st = Plan; localized = false; t_state = t;
                    return;
                }
                ++rec_phase_; t_state = t;
                return;
            }
            case BackOff:
                cam_pan_ = 0.0f; cam_tilt_ = 34.0f;
                if (C.done()) { st = (enable_pan_scan && fails_in_row == 0) ? PanScan : Plan; scan_idx_ = 0; localized = false; t_state = t; }
                return;
        }
    }

private:
    void begin_leg(motion::Controller &C, mission::Section1Planner &P) {
        const float ax = x + kAxle * std::cos(h), ay = y + kAxle * std::sin(h);
        const float want = std::atan2(route[leg].y - ay, route[leg].x - ax);
        float dh = want - h;
        while (dh > 3.14159265f) dh -= 6.2831853f;
        while (dh < -3.14159265f) dh += 6.2831853f;
        if (std::fabs(dh) > 0.035f) { C.turn(dh * 57.2958f); st = Turn; }
        else if (smooth) { start_cruise(C, P, ax, ay); return; }
        else { C.move(std::hypot(route[leg].x - ax, route[leg].y - ay)); leg_x0 = ax; leg_y0 = ay; st = Drive; }
        t_state = t;
    }

    // ---- smooth driving: the route as ONE continuous drive, curving through the corners like a driver ----------
    // Pure pursuit: steer for a point kLook mm ahead along the route. Through a corner of angle th that rounds it
    // with an arc of radius R = T / tan(th / 2), starting T before the corner. A corner is driven as a curve only if
    // the robot's whole outline along that arc (+ 12 mm) touches nothing on the map; otherwise the drive stops there
    // and the robot spins on the spot as before. Speed: kCruiseV on straights, w <= kCurveW in curves, braking for
    // the next curve and for the stop at the end, 95 mm/s with something within 155 mm (the cushion).
    static constexpr float kCruiseV = 240.0f, kCurveW = 1.3f, kLook = 100.0f;
    bool smooth = true;
    int run_end_ = 0;                                                // the route point where this drive stops
    float run_T_[mission::Section1Planner::kMaxRoute]{};             // per corner: blend length (0 = stop there)
    float run_vc_[mission::Section1Planner::kMaxRoute]{};            // per corner: speed through the curve
    float run_x0_ = 0, run_y0_ = 0, near_mm_ = kCruiseV, run_len_ = 0;   // near_mm_: Cruise speed cap from the ToF

    float seg_start_x(int i) const { return i == leg0_ ? run_x0_ : route[i - 1].x; }
    float seg_start_y(int i) const { return i == leg0_ ? run_y0_ : route[i - 1].y; }
    int leg0_ = 0;

    bool arc_clear(const mission::Section1Planner &P, float cx, float cy, float h_in, float th, float T) const {
        // tangent point T before the corner, arc of angle th, radius R; sample the outline every ~12 mm
        const float R = T / std::tan(0.5f * std::fabs(th)), sg = th > 0 ? 1.0f : -1.0f;
        const float tx = cx - T * std::cos(h_in), ty = cy - T * std::sin(h_in);
        const float ox = tx - sg * R * std::sin(h_in), oy = ty + sg * R * std::cos(h_in);   // arc centre
        const int k = 2 + static_cast<int>(R * std::fabs(th) / 12.0f);
        for (int i = 0; i <= k; ++i) {
            const float a = h_in + th * static_cast<float>(i) / static_cast<float>(k);
            const float px = ox + sg * R * std::sin(a), py = oy - sg * R * std::cos(a);
            if (P.outline_hits(px, py, a)) return false;
        }
        return true;
    }

    void start_cruise(motion::Controller &C, mission::Section1Planner &P, float ax, float ay) {
        leg0_ = leg; run_x0_ = ax; run_y0_ = ay;
        const int keep = P.margin_cells;
        P.margin_cells = 3;                                         // 18 mm around the curve (the real path drifts outward)
        run_end_ = n - 1;
        for (int k = leg; k < n - 1; ++k) {
            const float sx = seg_start_x(k), sy = seg_start_y(k);
            const float L1 = std::hypot(route[k].x - sx, route[k].y - sy);
            const float L2 = std::hypot(route[k + 1].x - route[k].x, route[k + 1].y - route[k].y);
            const float h1 = std::atan2(route[k].y - sy, route[k].x - sx), h2 = std::atan2(route[k + 1].y - route[k].y, route[k + 1].x - route[k].x);
            float th = h2 - h1;
            while (th > 3.14159265f) th -= 6.2831853f;
            while (th < -3.14159265f) th += 6.2831853f;
            run_T_[k] = 0.0f; run_vc_[k] = 0.0f;
            if (std::fabs(th) < 0.03f) { run_T_[k] = 1.0f; run_vc_[k] = kCruiseV; continue; }   // straight on
            bool ok = false;
            if (std::fabs(th) < 1.75f) {
                for (float T = kLook; T >= 40.0f && !ok; T -= 20.0f) {
                    if (T > 0.45f * L1 || T > 0.45f * L2) continue;
                    if (arc_clear(P, route[k].x, route[k].y, h1, th, T)) {
                        const float R = T / std::tan(0.5f * std::fabs(th));
                        // 75 % of the turn-rate limit: spare steering to pull back onto the curve
                        run_T_[k] = T; run_vc_[k] = std::fmin(kCruiseV, 0.75f * kCurveW * R); ok = true;
                    }
                }
            }
            if (!ok) { run_end_ = k; break; }
        }
        P.margin_cells = keep;
        run_len_ = std::hypot(route[leg].x - ax, route[leg].y - ay);
        for (int k = leg + 1; k <= run_end_; ++k) run_len_ += std::hypot(route[k].x - route[k - 1].x, route[k].y - route[k - 1].y);
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[t1] t %.2f cruise from leg %d to point %d:", t, leg, run_end_);
        for (int k = leg; k < run_end_; ++k) std::fprintf(stderr, " corner %d T %.0f v %.0f;", k, run_T_[k], run_vc_[k]);
        std::fprintf(stderr, "\n");
#endif
        st = Cruise; t_state = t;
    }

    void cruise_step(motion::Controller &C, mission::Section1Planner &P, float ax, float ay) {
        // where on the route: project onto the current segment, move on once past its end
        float px = 0, py = 0, along = 0, L = 0;
        for (;;) {
            const float sx = seg_start_x(leg), sy = seg_start_y(leg);
            const float dx = route[leg].x - sx, dy = route[leg].y - sy;
            L = std::fmax(std::hypot(dx, dy), 1.0f);
            along = ((ax - sx) * dx + (ay - sy) * dy) / L;
            // on to the next segment once past the corner's bisector (a curve cuts inside the corner and never
            // reaches it; "ahead along the next segment" misfired at sharp corners: it is the side offset there)
            if (leg < run_end_) {
                const float nx = route[leg + 1].x - route[leg].x, ny = route[leg + 1].y - route[leg].y, nl = std::fmax(std::hypot(nx, ny), 1.0f);
                const float bx = dx / L + nx / nl, by = dy / L + ny / nl;   // u_in + u_out: the curve's direction at its middle
                if ((ax - route[leg].x) * bx + (ay - route[leg].y) * by >= 0.0f) { ++leg; ++legs; continue; }
            }
            px = sx + dx / L * along; py = sy + dy / L * along;
            break;
        }
        // distance left to the stop, and to the next curve
        float rem = L - along;
        for (int k = leg + 1; k <= run_end_; ++k) rem += std::hypot(route[k].x - route[k - 1].x, route[k].y - route[k - 1].y);
        // look-ahead point kLook along the route (straight on past the stop point)
        float look = kLook;
        if (leg < run_end_ && run_T_[leg] > 1.0f) look = std::fmin(kLook, run_T_[leg]);
        float lx = px, ly = py, left = look, segrem = L - along;
        int k = leg;
        float ux = (route[k].x - seg_start_x(k)) / L, uy = (route[k].y - seg_start_y(k)) / L;
        while (left > segrem && k < run_end_) {
            left -= segrem; lx = route[k].x; ly = route[k].y; ++k;
            const float sl = std::fmax(std::hypot(route[k].x - route[k - 1].x, route[k].y - route[k - 1].y), 1.0f);
            ux = (route[k].x - route[k - 1].x) / sl; uy = (route[k].y - route[k - 1].y) / sl; segrem = sl;
        }
        if (k == leg) { lx = px + ux * left; ly = py + uy * left; } else { lx += ux * left; ly += uy * left; }
        float alpha = std::atan2(ly - ay, lx - ax) - h;
        while (alpha > 3.14159265f) alpha -= 6.2831853f;
        while (alpha < -3.14159265f) alpha += 6.2831853f;
        // speed: straight, near something, before the next curve, before the stop
        float v = std::fmin(kCruiseV, near_mm_);
        const float a_dec = 0.8f * C.P.a_dec;
        if (leg < run_end_ && run_T_[leg] > 1.0f) {
            const float to_curve = std::fmax(0.0f, (L - along) - run_T_[leg]);
            v = std::fmin(v, std::sqrt(run_vc_[leg] * run_vc_[leg] + 2.0f * a_dec * to_curve));
        }
        v = std::fmin(v, std::sqrt(2.0f * a_dec * std::fmax(0.0f, rem - 2.0f)));
        if (std::fabs(alpha) > 0.6f) v = std::fmin(v, 60.0f);     // well off the line: slow down and turn back
        if (rem > 6.0f) v = std::fmax(v, 25.0f);
        float w = 2.0f * v * std::sin(alpha) / std::fmax(look, 40.0f);
        const float wl = kCurveW * 1.3f;
        w = w > wl ? wl : (w < -wl ? -wl : w);
        if (rem <= 4.0f || (rem < 12.0f && along > L)) {           // there
            C.hold();
            leg = run_end_;
            if (leg + 1 < n && P.map_version() == plan_ver_) { ++leg; ++legs; begin_leg(C, P); }
            else { ++legs; st = Plan; localized = false; t_state = t; }
            return;
        }
        C.velocity(v, w);
#ifdef PB_T1_TRACE
        if (static_cast<int>(t * 10.0f) != static_cast<int>((t - motion::kDt) * 10.0f))
            std::fprintf(stderr, "[cruise] t %.2f axle (%.0f,%.0f) hd %.1f leg %d along %.0f/%.0f rem %.0f look (%.0f,%.0f) alpha %.1f v %.0f w %.2f vest %.0f %.0f\n",
                         t, ax, ay, h * 57.3f, leg, along, L, rem, lx, ly, alpha * 57.3f, v, w, C.v_est[0], C.v_est[1]);
#endif
        if (t - t_state > 6.0f + run_len_ / 80.0f) { C.stop(); st = Plan; localized = false; t_state = t; }   // timeout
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
        // along the heading from the front sensor: at the stops (Plan) and, gently, while cruising (it hardly stops
        // now, and without this the odometry's length error reached ~50 mm at Red B)
        if ((st == Plan || st == Cruise) && tf.ok[sensing::F] && tf.mm[sensing::F] < 350.0f) {
            const float e = pred_of(sensing::F) - tf.mm[sensing::F];   // + = really further forward
            const float g = st == Plan ? 0.15f : 0.06f;
            if (std::fabs(e) < 40.0f) { x += cy * g * e; y += sy * g * e; }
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

    static constexpr float kScanAngles[3] = {-42.0f, 0.0f, 42.0f};
    State st = Idle;
    mission::Section1Planner::Pt route[mission::Section1Planner::kMaxRoute]{};
    int n = 0, leg = 0, replans = 0, legs = 0, stops = 0, fails_in_row = 0, scan_idx_ = 0, fail_here_ = 0;
    float fail_x_ = -1e6f, fail_y_ = -1e6f;
    uint32_t plan_ver_ = 0;   // map version the current route was planned on
    int guard_id_ = -1;       // the sensor that last tripped the guard (trace)
    int stalls_ = 0, rec_phase_ = 0;   // stall recoveries; Recover step
    int backouts_ = 0;                 // straight back-outs before planning since the last good plan
    static bool backout_on() {
#ifdef PB_SIM
        static const bool on = !(std::getenv("SIM_T1_BACKOUT") && std::getenv("SIM_T1_BACKOUT")[0] == '0');
        return on;
#else
        return true;
#endif
    }
    float rec_h_ = 0.0f;              // heading before the recovery
    bool tof_ok_b = false, tof_ok_f = false, localized = false, use_localize = false;
    sensing::TofFilter last_tf{};
    float tof_b = 2000.0f, tof_f = 2000.0f, base_vmax_ = 150.0f;
    float cam_pan_ = 0.0f, cam_tilt_ = 34.0f;
    float x = kStartX, y = kStartY, h = kStartH, h_ref = 0, d_ref = 0, t = 0, t_state = 0, leg_x0 = 0, leg_y0 = 0;
};

}  // namespace trial1
