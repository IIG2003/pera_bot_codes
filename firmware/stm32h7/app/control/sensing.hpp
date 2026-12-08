// Sensor layer for the mission: what the 8 ToF sensors and the drive say about the world, in robot terms.
// One file for the firmware and the simulator (like motion_ctrl.hpp).
//
//   TofFilter   median of the last 3 readings per sensor, invalid / missing -> "nothing in range"
//   walls()     left / right / front walls from the ToF: distance from the wheel axle, open or closed, and the
//               wall's ANGLE from two sensors on the same side (70 + 90 deg) -> heading error against the maze
//               walls (fixes gyro drift) and the centring error in a corridor
//   Stall       wheels commanded but not turning (pushing a wall / caught on an obstacle)
//
// Robot frame: x forward, y left, mm, angles CCW. The wheel axle is at x = +8 mm.
// Blind spots: each VL53L0X sees about +-12.5 deg, so 12.5..32.5 deg either side of straight ahead is not covered
// (between ds_f and ds_fl45 / ds_fr45): something narrow there is only seen once the robot turns or gets close.
#pragma once
#include <cmath>
#include <cstdint>

#include "robot_geometry.hpp"

namespace sensing {

using TofPose = robot::TofPose;
inline constexpr const TofPose (&kTof)[8] = robot::kTof;   // the robot's ToF positions (robot_geometry.hpp)
enum Tof { F = 0, FL45, FR45, FL70, FR70, L, R, B };
inline constexpr float kAxleX = robot::kAxleX;
inline constexpr float kFar = 2000.0f;          // "nothing in range"
inline constexpr uint16_t kMinValid = 15, kMaxValid = 1800;   // VL53L0X: 8190 / 8191 / 65535 = no target

struct TofFilter {
    uint16_t hist[8][3] = {};
    uint8_t n[8] = {};
    float mm[8] = {kFar, kFar, kFar, kFar, kFar, kFar, kFar, kFar};
    bool ok[8] = {};                            // a real target in range (median of valid readings)

    // raw: last reading per sensor (mm); online: bit i = sensor i answered on the bus
    void update(const uint16_t *raw, uint8_t online) {   // raw[8]
        for (int i = 0; i < 8; ++i) {
            const bool valid = ((online >> i) & 1U) && raw[i] >= kMinValid && raw[i] <= kMaxValid;
            uint16_t v = valid ? raw[i] : 0xFFFF;    // invalid = far
            hist[i][2] = hist[i][1]; hist[i][1] = hist[i][0]; hist[i][0] = v;
            if (n[i] < 3) ++n[i];
            uint16_t a = hist[i][0], b = n[i] > 1 ? hist[i][1] : a, c = n[i] > 2 ? hist[i][2] : b;
            const uint16_t med = a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b));
            ok[i] = med != 0xFFFF;
            mm[i] = ok[i] ? static_cast<float>(med) : kFar;
        }
    }
};

// Where a ToF beam hit (robot frame, mm)
inline void hit(int i, float r, float &x, float &y) {
    const float a = kTof[i].yaw_deg * 0.0174533f;
    x = kTof[i].x + r * std::cos(a);
    y = kTof[i].y + r * std::sin(a);
}

// The VL53L0X reports the NEAREST thing in its +-12.5 deg cone. For a wall alongside, the nearest return of the 70 deg
// sensor comes from the cone edge closest to the wall's normal (82.5 deg), not the 70 deg centre line: placing the
// hit on the centre line read a parallel wall as ~4 deg off (and the maze then "corrected" its heading by that again
// and again, spiralling 20+ deg off). Side sensors: the effective direction is the cone edge nearest 90 deg.
inline void hit_side(int i, float r, float &x, float &y) {
    float yaw = kTof[i].yaw_deg;
    const float s = yaw > 0.0f ? 1.0f : -1.0f;
    float a = std::fabs(yaw) + 12.5f;
    if (a > 90.0f) a = 90.0f;
    yaw = s * a;
    const float ar = yaw * 0.0174533f;
    x = kTof[i].x + r * std::cos(ar);
    y = kTof[i].y + r * std::sin(ar);
}

struct Side {
    bool wall = false;        // a wall within the threshold
    float dist = kFar;        // perpendicular distance from the axle centre line (mm)
    bool angle_ok = false;    // both sensors on this side see the same wall
    float angle = 0;          // robot heading relative to the wall (rad, + = robot turned left of the wall line)
};

struct Walls {
    Side left, right;
    bool front = false;
    float front_mm = kFar;    // from the axle
    float centre_err = 0;     // mm, + = robot is left of the corridor centre (only when both walls are seen)
    bool both = false;
    float heading_err = 0;    // rad vs the walls (+ = turned left), when angle_ok on a side
    bool heading_ok = false;
    bool angles_agree = false;  // both side walls give the same angle (within 3 deg): a trustworthy large correction
};

// wall_mm: a side reading (from the axle) below this counts as a wall. In the maze a centred robot sees its side
// walls at 119 mm, open sides at > 250 mm: 180 mm splits them.
inline Walls walls(const TofFilter &t, float wall_mm = 180.0f) {
    Walls w;
    auto side = [&](int i90, int i70, float sgn, Side &s) {
        if (!t.ok[i90]) return;
        float x90, y90;
        hit(i90, t.mm[i90], x90, y90);
        s.dist = std::fabs(y90);
        s.wall = s.dist < wall_mm;
        if (s.wall && t.ok[i70]) {
            float x70, y70;
            hit_side(i70, t.mm[i70], x70, y70);
            const float dx = x70 - x90, dy = y70 - y90;
            if (dx > 15.0f && std::fabs(std::fabs(y70) - s.dist) < 60.0f) {   // same straight wall, not a corner
                s.angle_ok = true;
                s.angle = -std::atan2(dy, dx);    // wall drifting towards +y ahead = robot turned right of it
                // perpendicular distance from the axle to the wall line through both hits
                const float L = std::sqrt(dx * dx + dy * dy);
                s.dist = std::fabs((dx * (y90 - 0.0f) - dy * (x90 - kAxleX)) / L);
                (void)sgn;
            }
        }
    };
    side(L, FL70, 1.0f, w.left);
    side(R, FR70, -1.0f, w.right);
    if (t.ok[F]) { w.front_mm = t.mm[F] + (kTof[F].x - kAxleX); w.front = true; }
    w.both = w.left.wall && w.right.wall;
    if (w.both) w.centre_err = 0.5f * (w.right.dist - w.left.dist);
    if (w.left.angle_ok && w.right.angle_ok) {
        w.heading_err = 0.5f * (w.left.angle + w.right.angle); w.heading_ok = true;
        w.angles_agree = std::fabs(w.left.angle - w.right.angle) < 0.05f;
    }
    else if (w.left.angle_ok) { w.heading_err = w.left.angle; w.heading_ok = true; }
    else if (w.right.angle_ok) { w.heading_err = w.right.angle; w.heading_ok = true; }
    return w;
}

// Stuck: a wheel commanded at least min_duty but moving slower than min_speed for longer than hold_s
struct Stall {
    float t = 0;
    bool stuck = false;
    void update(const float (&duty)[2], const float (&v_est)[2], float dt, float min_duty = 0.25f,
                float min_speed = 15.0f, float hold_s = 0.4f) {
        bool pushing = false;
        for (int i = 0; i < 2; ++i)
            if (std::fabs(duty[i]) >= min_duty && std::fabs(v_est[i]) < min_speed) pushing = true;
        t = pushing ? t + dt : 0.0f;
        stuck = t > hold_s;
    }
};

}  // namespace sensing
