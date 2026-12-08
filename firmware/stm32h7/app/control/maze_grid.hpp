// KATI maze occupancy grid: the dense map the robot keeps of everything its 8 ToF have seen in the maze.
//
// The cell map (maze.hpp Map: 4 sides per cell, first answer wins) is what the planner needs, but it forgets the
// evidence behind each answer. This grid keeps it: every ToF reading (~30 Hz, while not spinning fast) traces the
// free space along its beam and marks its hit, in log-odds, on 10 mm squares over the whole maze (228 x 104 = 23.7 KB).
// Walls then show up as lines of many hits from many places; one bad reading can't make or delete one. Uses:
//  - "is that side a wall?" from all the evidence (wall_evidence)
//  - scan matching: which pose makes the readings fit the walls seen so far best (match) - finds a robot one cell off
//  - saved to the SD card (KATIGRID.BIN) and, in the simulator, to maze_grid.bin for the 3D viewer
// Frame: the maze frame of maze.hpp (cell (0,0) centre = origin, x east, y north, mm).
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "robot_geometry.hpp"
#include "sensing.hpp"

namespace maze_grid {

inline constexpr float kRes = 10.0f;                       // mm per square
inline constexpr float kX0 = -140.0f, kY0 = -140.0f;       // world position of square (0, 0)'s corner
inline constexpr int kW = 228, kH = 104;                   // 2280 x 1040 mm: 9 x 4 cells of 250 mm and a margin
inline constexpr int8_t kHit = 14, kFree = -3, kMax = 100, kMin = -60, kOcc = 35;
inline constexpr float kMaxRange = 600.0f;                 // beyond this a VL53L0X reading is too vague to map

struct Grid {
    int8_t v[kH][kW]{};
    uint32_t updates = 0, corner_returns = 0;   // readings filed as cone-edge (corner) returns

    void clear() { for (auto &row : v) for (auto &e : row) e = 0; updates = 0; corner_returns = 0; }
    static bool to_cell(float x, float y, int &gx, int &gy) {
        gx = static_cast<int>(std::floor((x - kX0) / kRes)); gy = static_cast<int>(std::floor((y - kY0) / kRes));
        return gx >= 0 && gy >= 0 && gx < kW && gy < kH;
    }
    int8_t at(float x, float y) const { int gx, gy; return to_cell(x, y, gx, gy) ? v[gy][gx] : 0; }
    bool occupied(float x, float y) const { return at(x, y) >= kOcc; }

    // one ToF reading from the robot at axle pose (x, y, th): free along the beam, a hit at its end
    void insert(int i, float mm, bool hit, float x, float y, float th) {
        const auto &s = robot::kTof[i];
        const float c = std::cos(th), sn = std::sin(th);
        const float sx = x + (s.x - robot::kAxleX) * c - s.y * sn, sy = y + (s.x - robot::kAxleX) * sn + s.y * c;
        const float a = th + s.yaw_deg * 0.0174533f, dx = std::cos(a), dy = std::sin(a);
        const float r = mm < kMaxRange ? mm : kMaxRange;
        // The VL53L0X sees a ~25 deg cone and reports the NEAREST thing in it, but where in the cone is unknown.
        //  - free space: carved along the centre and +-6 deg (not the cone's +-12 deg edges: that erased real walls)
        //  - corner rule: if the centre-line point lies in space already known FREE, the return can only have come
        //    from the cone's edge - a wall end / corner off to the side (the "triangle" of ghosts inside corners on
        //    the 3D map). The hit goes to the edge (+-12 / +-6 deg) that points at a wall or unseen space.
        //  - otherwise the reading is "something at this range somewhere across the cone": votes along the arc,
        //    most in the middle; true walls collect votes from many places, stray arc ends do not.
        // Offline on 3 runs (true pose, same readings) vs hits on the centre line: squares > 20 mm off a real wall
        // 17-19 % -> 3-4 %, > 40 mm 6-7 % -> 0.1-0.5 %, real wall covered 64 % -> 73 %.
        static constexpr float kFreeOff[3] = {0.0f, 0.105f, -0.105f};
        for (float off : kFreeOff) {
            const float ca = std::cos(a + off), sa = std::sin(a + off);
            for (float d = 0.0f; d < r - 12.0f; d += kRes * 0.8f) {
                int gx, gy;
                if (!to_cell(sx + d * ca, sy + d * sa, gx, gy)) break;
                int8_t &e = v[gy][gx];
                if (e > kMin) e = static_cast<int8_t>(e + kFree < kMin ? kMin : e + kFree);
            }
        }
        if (hit && mm < kMaxRange) {
            auto bump = [&](float off, int w) {
                int gx, gy;
                if (!to_cell(sx + mm * std::cos(a + off), sy + mm * std::sin(a + off), gx, gy)) return;
                int8_t &e = v[gy][gx];
                e = static_cast<int8_t>(e + w > kMax ? kMax : e + w);
            };
            if (at(sx + mm * dx, sy + mm * dy) <= -20) {
                static constexpr float kEdge[4] = {0.209f, -0.209f, 0.105f, -0.105f};
                float best_off = 0.0f; int best = -1000;
                for (float off : kEdge) {
                    const int e = at(sx + mm * std::cos(a + off), sy + mm * std::sin(a + off));
                    if (e > best) { best = e; best_off = off; }
                }
                if (best > -20) { bump(best_off, kHit); ++corner_returns; }
            } else {
                bump(0.0f, 6); bump(0.105f, 4); bump(-0.105f, 4); bump(0.209f, 3); bump(-0.209f, 3);
            }
        }
        ++updates;
    }
    void insert_all(const sensing::TofFilter &t, float x, float y, float th) {
        for (int i = 0; i < 8; ++i) {
            const bool ok = t.ok[i];
            insert(i, ok ? t.mm[i] : kMaxRange, ok, x, y, th);
        }
    }

    // How sure is the grid that the side d (0 N, 1 E, 2 S, 3 W) of cell (r, c) is a wall? Squares along the side's
    // middle 170 mm (the corner posts left out), +-10 mm across: occupied ones count for a wall, clearly free ones
    // for an opening. Returns +n (wall evidence), -n (open evidence), 0 (not seen).
    int wall_evidence(int r, int c, int d, float pitch) const {
        const float cx = c * pitch, cy = r * pitch, h = 0.5f * pitch;
        int occ = 0, fr = 0;
        for (float u = -85.0f; u <= 85.0f; u += kRes) {
            for (float w = -10.0f; w <= 10.0f; w += kRes) {
                float px, py;
                if (d == 0) { px = cx + u; py = cy + h + w; }
                else if (d == 2) { px = cx + u; py = cy - h + w; }
                else if (d == 1) { px = cx + h + w; py = cy + u; }
                else { px = cx - h + w; py = cy + u; }
                const int8_t e = at(px, py);
                if (e >= kOcc) ++occ; else if (e <= -20) ++fr;
            }
        }
        if (occ >= 4) return occ;
        if (fr >= 25 && occ == 0) return -fr;
        return 0;
    }

    // first occupied square along a ray (mm), for scan matching
    float predict(float x, float y, float a, float max_mm = kMaxRange) const {
        const float dx = std::cos(a), dy = std::sin(a);
        for (float d = 0.0f; d < max_mm; d += 5.0f)
            if (at(x + d * dx, y + d * dy) >= kOcc) return d;
        return max_mm;
    }
    // how badly the current readings disagree with the grid if the robot were at (x, y, th): mean |error| per
    // sensor that has something to compare (a reading or a predicted wall within range), capped at 60 mm each
    float mismatch(const sensing::TofFilter &t, float x, float y, float th, int &used) const {
        float cost = 0.0f;
        used = 0;
        const float c = std::cos(th), sn = std::sin(th);
        for (int i = 0; i < 8; ++i) {
            const auto &s = robot::kTof[i];
            const float sx = x + (s.x - robot::kAxleX) * c - s.y * sn, sy = y + (s.x - robot::kAxleX) * sn + s.y * c;
            const float a = th + s.yaw_deg * 0.0174533f;
            const float pred = predict(sx, sy, a);
            const float meas = t.ok[i] && t.mm[i] < kMaxRange ? t.mm[i] : kMaxRange;
            if (pred >= kMaxRange && meas >= kMaxRange) continue;
            const float e = std::fabs(pred - meas);
            cost += e < 60.0f ? e : 60.0f;
            ++used;
        }
        return used ? cost / static_cast<float>(used) : 1e9f;
    }

#ifdef PB_SIM
    void dump(const char *path) const {
        if (FILE *f = std::fopen(path, "wb")) { std::fwrite(v, 1, sizeof v, f); std::fclose(f); }
    }
#endif
};

}  // namespace maze_grid
