// KATI ADAS Anti-Collision & Maze Safety Module (zero-heap, shared by STM32H7 firmware & MuJoCo sim).
// Implements the 4 core safety upgrades from plans/adas_maze_safety_plan.md:
//   1. corridor_guard()        - Swept-corridor pre-trigger AEB + lateral steer-away (catches doorway posts in +-45 deg)
//   2. doorway_funnel()        - Pre-entry gate alignment using FL45/FR45 before crossing into the next cell
//   3. front_wall_heading()    - Stationary flat-front-wall heading snap using F + FL45 + FR45 (anchors heading in open cells)
//   4. PostMem                 - Rolling 8-point blind-spot memory protecting rear corners (+-102.5..167.5 deg) during spins
#pragma once
#include <cmath>
#include <cstdint>

#include "robot_geometry.hpp"
#include "sensing.hpp"

namespace adas {

struct CorridorOut {
    float steer_bias_rad = 0.0f;   // + = steer left (away from right post), - = steer right (away from left post)
    bool  pre_brake      = false;  // hard pre-collision bubble breached ahead of jaws/tyres
    int   hit_side       = 0;      // +1 = left encroachment, -1 = right encroachment
    float min_front_x    = sensing::kFar;
};

// 1. Forward Swept-Corridor Pre-Trigger Guard (ADAS AEB + Lane Keep)
// Checks FL45, FR45, FL70, FR70 hits in robot axle frame (xr = x - kAxleX, yr = y).
// KATI outer tyres = +-54 mm, front jaws reach xr = +84 mm.
inline CorridorOut corridor_guard(const sensing::TofFilter &t) {
    CorridorOut out;
    constexpr int kFwdSide[4] = {sensing::FL45, sensing::FR45, sensing::FL70, sensing::FR70};
    float left_pen = 0.0f, right_pen = 0.0f;   // encroachment inside the 76 mm soft corridor (mm)

    for (int idx : kFwdSide) {
        if (!t.ok[idx]) continue;
        float wx, wy;
        sensing::hit(idx, t.mm[idx], wx, wy);
        const float xr = wx - robot::kAxleX;
        const float yr = wy;
        const float ay = std::fabs(yr);

        // Hard Pre-Collision Bubble: obstacle inside tyre/jaw half-width (+2 mm margin) right ahead of jaws
        if (xr > 18.0f && xr < 98.0f && ay < robot::kHalfWidthMm + 2.0f) {
            out.pre_brake = true;
            if (xr < out.min_front_x) {
                out.min_front_x = xr;
                out.hit_side = (yr >= 0.0f) ? 1 : -1;
            }
        }
        // Soft Steer-Away Zone: encroaching inside +-78 mm (24 mm clearance to 54 mm outer tyre) up to 150 mm ahead
        if (xr > 15.0f && xr < 150.0f && ay < 78.0f) {
            const float pen = 78.0f - ay;
            if (yr >= 0.0f) {
                if (pen > left_pen) left_pen = pen;
            } else {
                if (pen > right_pen) right_pen = pen;
            }
        }
    }

    // Net lateral repulsion (gentle bias away from encroaching wall post without fighting corridor steering)
    const float net = right_pen - left_pen;   // + = push left, - = push right
    float bias = 0.0025f * net;               // up to +-0.06 rad (+-3.4 deg)
    if (bias > 0.06f) bias = 0.06f;
    if (bias < -0.06f) bias = -0.06f;
    out.steer_bias_rad = bias;
    return out;
}

// 2. Doorway "Funnel" Centring (Pre-Entry Gate Alignment)
// Uses FL45/FR45 in the upcoming doorway zone (xr in [85, 225 mm]) when side walls aren't guiding us.
// Returns lateral offset error (mm, + = robot is left of upcoming doorway centre -> steer right), ok = valid.
inline float doorway_funnel(const sensing::TofFilter &t, float half_cell_mm, bool &ok) {
    ok = false;
    bool has_l = false, has_r = false;
    float yl = 0.0f, yr = 0.0f, xl = 0.0f, xr = 0.0f;

    if (t.ok[sensing::FL45]) {
        float x, y;
        sensing::hit(sensing::FL45, t.mm[sensing::FL45], x, y);
        const float dx = x - robot::kAxleX;
        if (dx >= 85.0f && dx <= 225.0f && y > 45.0f && y < 175.0f) {
            has_l = true; xl = dx; yl = y;
        }
    }
    if (t.ok[sensing::FR45]) {
        float x, y;
        sensing::hit(sensing::FR45, t.mm[sensing::FR45], x, y);
        const float dx = x - robot::kAxleX;
        if (dx >= 85.0f && dx <= 225.0f && y < -45.0f && y > -175.0f) {
            has_r = true; xr = dx; yr = -y;   // positive distance to right post
        }
    }

    float err = 0.0f;
    if (has_l && has_r && std::fabs(xl - xr) < 60.0f && (yl + yr) > 175.0f && (yl + yr) < 285.0f) {
        // Both doorway posts visible: exact midpoint error
        err = 0.5f * (yr - yl);
        ok = true;
    } else if (has_l && yl < half_cell_mm - 12.0f) {
        // Left post encroaching (< 107 mm): robot is left of gate centre
        err = half_cell_mm - yl;
        ok = true;
    } else if (has_r && yr < half_cell_mm - 12.0f) {
        // Right post encroaching (< 107 mm): robot is right of gate centre
        err = -(half_cell_mm - yr);
        ok = true;
    }

    if (err > 35.0f) err = 35.0f;
    if (err < -35.0f) err = -35.0f;
    return err;
}

// 3. Stationary Flat Front-Wall Heading Snap (F + FL45 + FR45)
// When side walls are absent (open cells / T-junctions) but a flat wall is straight ahead,
// measures heading error relative to the front wall normal (+ = robot turned left of wall normal).
inline float front_wall_heading(const sensing::TofFilter &t, bool &ok) {
    ok = false;
    if (!t.ok[sensing::F] || !t.ok[sensing::FL45] || !t.ok[sensing::FR45]) return 0.0f;
    float xf, yf, xl, yl, xr, yr;
    sensing::hit(sensing::F,    t.mm[sensing::F],    xf, yf);
    sensing::hit(sensing::FL45, t.mm[sensing::FL45], xl, yl);
    sensing::hit(sensing::FR45, t.mm[sensing::FR45], xr, yr);
    const float dxf = xf - robot::kAxleX;
    if (dxf < 55.0f || dxf > 195.0f) return 0.0f;
    // All 3 hits must lie on the same flat line (midpoint of L & R matches F within 10 mm)
    const float mid_x = 0.5f * (xl + xr);
    if (std::fabs(mid_x - xf) > 10.0f) return 0.0f;
    const float span_y = yl - yr;
    if (span_y < 45.0f) return 0.0f;
    // Wall line runs from (xr, yr) to (xl, yl): a robot turned left (+) sees the wall's left end FARTHER (xl > xr).
    // (8 Dec review: this was atan2(xr - xl, ...), the opposite sign to Walls::heading_err - a square-up on it doubled
    //  the error; checked numerically: turned +5 deg -> +5.00)
    const float ang = std::atan2(xl - xr, span_y);
    if (std::fabs(ang) > 0.14f) return 0.0f;   // reject corners / bogus readings > 8 deg
    ok = true;
    return ang;
}

// 4. Rolling 8-Point Blind-Spot Memory (protects rear corners +-102.5..167.5 deg during 90-deg spins)
struct PostMem {
    static constexpr int kCap = 8;
    struct Pt { float x = 0.0f, y = 0.0f, t = -10.0f; };
    Pt pts[kCap] = {};
    int head = 0;

    void reset() {
        for (int i = 0; i < kCap; ++i) pts[i].t = -10.0f;
        head = 0;
    }

    void add(float wx, float wy, float now_s) {
        // Deduplicate within 22 mm so one wall post doesn't fill all 8 slots
        for (int i = 0; i < kCap; ++i) {
            if (now_s - pts[i].t < 3.0f) {
                const float dx = pts[i].x - wx, dy = pts[i].y - wy;
                if (dx * dx + dy * dy < 484.0f) {
                    pts[i].x = 0.5f * (pts[i].x + wx);
                    pts[i].y = 0.5f * (pts[i].y + wy);
                    pts[i].t = now_s;
                    return;
                }
            }
        }
        pts[head] = {wx, wy, now_s};
        head = (head + 1) % kCap;
    }

    // Record close wall/post hits in maze world frame
    void observe(const sensing::TofFilter &t, float rx, float ry, float rth, float now_s) {
        const float ct = std::cos(rth), st = std::sin(rth);
        constexpr int kSensors[4] = {sensing::FL45, sensing::FR45, sensing::L, sensing::R};
        for (int idx : kSensors) {
            if (!t.ok[idx] || t.mm[idx] > 155.0f) continue;
            float lx, ly;
            sensing::hit(idx, t.mm[idx], lx, ly);
            const float ax = lx - robot::kAxleX;
            const float wx = rx + ax * ct - ly * st;
            const float wy = ry + ax * st + ly * ct;
            add(wx, wy, now_s);
        }
    }

    // Before spinning on the spot: check if any remembered post lies inside the spin circle (kSpinRadiusMm + margin).
    // If so, returns a recommended longitudinal step (+ = pull forward, - = back off, mm) to clear the spin circle.
    float spin_escape_step(float rx, float ry, float rth, float now_s, float margin_mm = 4.0f) const {
        const float r_safe = robot::kSpinRadiusMm + margin_mm;
        const float r_sq = r_safe * r_safe;
        const float ux = std::cos(rth), uy = std::sin(rth);
        float best_step = 0.0f;
        for (int i = 0; i < kCap; ++i) {
            if (now_s - pts[i].t > 3.0f) continue;
            const float dx = pts[i].x - rx, dy = pts[i].y - ry;
            const float d2 = dx * dx + dy * dy;
            if (d2 >= r_sq || d2 < 900.0f) continue;   // ignore outside spin circle or bogus self-hits
            // Project onto robot heading: if post is behind axle (along < 0), pull forward (+); if ahead, back off (-)
            const float along = dx * ux + dy * uy;
            const float across = std::fabs(-dx * uy + dy * ux);
            if (across >= r_safe) continue;
            const float need_along = std::sqrt(r_sq - across * across);
            const float step = (along < 0.0f) ? (need_along + along) : -(need_along - along);
            if (std::fabs(step) > std::fabs(best_step)) best_step = step;
        }
        if (best_step > 38.0f) best_step = 38.0f;
        if (best_step < -38.0f) best_step = -38.0f;
        return best_step;
    }
};

}  // namespace adas
