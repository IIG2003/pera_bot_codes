// KATI predictive swept-collision guard: "if I make this motion, which part of me hits which known wall, and when?"
//
// Before a maze motion (spin, square-up, pull, dog-leg, back-out, leg) the runner sweeps the robot's real outline
// (robot::kOutline: body, wheels, arm/jaws, in the axle frame) through the motion against the wall segments it already
// knows around it (Map edges; Unknown counts as a wall) and executes only if the smallest predicted clearance stays
// above a margin. 8 Dec 2026: 52 % of simulated wall touches were the blind rear corners, mostly during square-up
// spins - the maze never checked its own outline against the walls it had mapped (Trial 1 does, against cubes).
//
// Pure geometry: no I/O, no state; the maze frame is cell (r,c) centred at (c*pitch, r*pitch), N = +y.
#pragma once
#include <cmath>
#include <cstdint>

#include "robot_geometry.hpp"

namespace sweep {

enum Part : uint8_t { RearL = 0, RearR, Body, WheelL, WheelR, Jaw, kParts };
inline const char *part_name(int p) {
    static const char *n[kParts] = {"rear-left corner", "rear-right corner", "body side", "left wheel", "right wheel", "jaw/arm"};
    return p >= 0 && p < kParts ? n[p] : "-";
}

struct Seg { float x0, y0, x1, y1; };
struct Pred {
    float min_clear = 1e9f;   // mm: smallest predicted gap to a wall face along the motion (< 0 = overlap)
    float at = 0.0f;          // where it happens: rad into a turn / mm into a move
    int part = -1;            // which part of the robot
};

inline constexpr float kHalfWall = 6.0f;   // walls are 12 mm thick: segments are their centre lines (+-125 mm)
inline constexpr int kMaxPts = 240, kMaxSegs = 48;

// ---- the outline: points every ~8 mm around each kOutline rectangle (axle frame), tagged by part --------------------
struct Outline { float x[kMaxPts], y[kMaxPts]; uint8_t part[kMaxPts]; int n = 0; };
inline uint8_t classify(float x, float y, int rect) {
    if (rect == 2) return Jaw;
    if (rect == 1) return y > 0.0f ? WheelL : WheelR;
    if (x < -55.0f && std::fabs(y) > 20.0f) return y > 0.0f ? RearL : RearR;
    return Body;
}
inline const Outline &outline() {
    static Outline o = [] {
        Outline q;
        for (int k = 0; k < 3; ++k) {
            const float x0 = robot::kOutline[k][0], x1 = robot::kOutline[k][1], y0 = robot::kOutline[k][2], y1 = robot::kOutline[k][3];
            const float cx[5] = {x0, x1, x1, x0, x0}, cy[5] = {y0, y0, y1, y1, y0};
            for (int e = 0; e < 4; ++e) {
                const float L = std::hypot(cx[e + 1] - cx[e], cy[e + 1] - cy[e]);
                const int m = static_cast<int>(L / 8.0f) + 1;
                for (int i = 0; i < m && q.n < kMaxPts; ++i) {
                    const float u = static_cast<float>(i) / static_cast<float>(m);
                    const float px = cx[e] + u * (cx[e + 1] - cx[e]), py = cy[e] + u * (cy[e + 1] - cy[e]);
                    q.x[q.n] = px; q.y[q.n] = py; q.part[q.n] = classify(px, py, k); ++q.n;
                }
            }
        }
        return q;
    }();
    return o;
}
inline float reach() {   // farthest outline point from the axle (the sweep radius)
    static const float r = [] { float m = 0; const auto &o = outline(); for (int i = 0; i < o.n; ++i) m = std::fmax(m, std::hypot(o.x[i], o.y[i])); return m; }();
    return r;
}

// ---- wall segments around (r, c) from a maze Map: edge[r][c][d] with d = N, E, S, W; Open = 1 ----------------------
// skip_dir: the edge of (r, c) the robot is about to drive through (never a wall even if Unknown), -1 = none.
// Only segments within `range` mm of (px, py) are kept.
template <class MapT, int kRows, int kCols>
int local_walls(const MapT &m, int r, int c, int skip_dir, float pitch, float px, float py, float range, Seg *out) {
    int n = 0;
    const float h = 0.5f * pitch;
    for (int rr = r - 1; rr <= r + 1; ++rr)
        for (int cc = c - 1; cc <= c + 1; ++cc) {
            if (rr < 0 || rr >= kRows || cc < 0 || cc >= kCols) continue;
            const float cx = cc * pitch, cy = rr * pitch;
            for (int d = 0; d < 4; ++d) {
                if (m.edge[rr][cc][d] == 1) continue;                         // Open
                if (rr == r && cc == c && d == skip_dir) continue;
                Seg s{};
                switch (d) {
                    case 0: s = {cx - h, cy + h, cx + h, cy + h}; break;   // N
                    case 1: s = {cx + h, cy - h, cx + h, cy + h}; break;   // E
                    case 2: s = {cx - h, cy - h, cx + h, cy - h}; break;   // S
                    default: s = {cx - h, cy - h, cx - h, cy + h}; break;  // W
                }
                // nearest point of the segment to (px, py) within range?
                const float qx = std::fmin(std::fmax(px, std::fmin(s.x0, s.x1)), std::fmax(s.x0, s.x1));
                const float qy = std::fmin(std::fmax(py, std::fmin(s.y0, s.y1)), std::fmax(s.y0, s.y1));
                if (std::hypot(qx - px, qy - py) > range) continue;
                bool dup = false;   // the same wall seen from both cells
                for (int k = 0; k < n && !dup; ++k)
                    dup = std::fabs(out[k].x0 - s.x0) + std::fabs(out[k].y0 - s.y0) + std::fabs(out[k].x1 - s.x1) + std::fabs(out[k].y1 - s.y1) < 1.0f;
                if (!dup && n < kMaxSegs) out[n++] = s;
            }
            // the four corner posts of the cell: there even when every edge around them is open
            for (int k = 0; k < 4; ++k) {
                const float qx = cx + ((k & 1) ? h : -h), qy = cy + ((k & 2) ? h : -h);
                if (std::hypot(qx - px, qy - py) > range) continue;
                bool dup = false;
                for (int j = 0; j < n && !dup; ++j)
                    dup = (std::fabs(out[j].x0 - qx) + std::fabs(out[j].y0 - qy) < 1.0f && std::fabs(out[j].x1 - qx) + std::fabs(out[j].y1 - qy) < 1.0f) ||
                          // already the end of a wall segment
                          std::fabs(out[j].x0 - qx) + std::fabs(out[j].y0 - qy) < 1.0f || std::fabs(out[j].x1 - qx) + std::fabs(out[j].y1 - qy) < 1.0f;
                if (!dup && n < kMaxSegs) out[n++] = Seg{qx, qy, qx, qy};
            }
        }
    return n;
}

// ---- clearance of the whole outline at an axle pose -----------------------------------------------------------------
inline float seg_dist(const Seg &s, float x, float y) {   // axis-aligned segments
    const float qx = std::fmin(std::fmax(x, std::fmin(s.x0, s.x1)), std::fmax(s.x0, s.x1));
    const float qy = std::fmin(std::fmax(y, std::fmin(s.y0, s.y1)), std::fmax(s.y0, s.y1));
    return std::hypot(x - qx, y - qy);
}
inline float clearance(const Seg *segs, int ns, float px, float py, float ph, int *part = nullptr) {
    const auto &o = outline();
    const float ca = std::cos(ph), sa = std::sin(ph);
    float best = 1e9f;
    int bp = -1;
    for (int i = 0; i < o.n; ++i) {
        const float wx = px + o.x[i] * ca - o.y[i] * sa, wy = py + o.x[i] * sa + o.y[i] * ca;
        for (int k = 0; k < ns; ++k) {
            const float d = seg_dist(segs[k], wx, wy) - kHalfWall;
            if (d < best) { best = d; bp = o.part[i]; }
        }
    }
    if (part) *part = bp;
    return best;
}

// ---- predictions ----------------------------------------------------------------------------------------------------
// turn on the spot by dth (rad, + = CCW) from heading ph, sampled every 2 deg
inline Pred predict_turn(const Seg *segs, int ns, float px, float py, float ph, float dth) {
    Pred p;
    const int steps = static_cast<int>(std::fabs(dth) / 0.0349f) + 1;
    for (int k = 0; k <= steps; ++k) {
        const float a = dth * static_cast<float>(k) / static_cast<float>(steps);
        int part = -1;
        const float cl = clearance(segs, ns, px, py, ph + a, &part);
        if (cl < p.min_clear) { p.min_clear = cl; p.at = a; p.part = part; }
    }
    return p;
}
// drive dist (mm, - = backwards) along heading ph without turning, sampled every 5 mm
inline Pred predict_move(const Seg *segs, int ns, float px, float py, float ph, float dist) {
    Pred p;
    const int steps = static_cast<int>(std::fabs(dist) / 5.0f) + 1;
    const float ux = std::cos(ph), uy = std::sin(ph);
    for (int k = 0; k <= steps; ++k) {
        const float s = dist * static_cast<float>(k) / static_cast<float>(steps);
        int part = -1;
        const float cl = clearance(segs, ns, px + s * ux, py + s * uy, ph, &part);
        if (cl < p.min_clear) { p.min_clear = cl; p.at = s; p.part = part; }
    }
    return p;
}
inline Pred worse(const Pred &a, const Pred &b) { return a.min_clear <= b.min_clear ? a : b; }
// dog-leg: turn phi, drive d along the new heading, turn back -phi (the maze's Center state, phases 0-1;
// phase 2's along correction is checked separately by the caller)
inline Pred predict_dogleg(const Seg *segs, int ns, float px, float py, float ph, float phi, float d) {
    Pred p = predict_turn(segs, ns, px, py, ph, phi);
    p = worse(p, predict_move(segs, ns, px, py, ph + phi, d));
    const float qx = px + d * std::cos(ph + phi), qy = py + d * std::sin(ph + phi);
    return worse(p, predict_turn(segs, ns, qx, qy, ph + phi, -phi));
}

}  // namespace sweep
