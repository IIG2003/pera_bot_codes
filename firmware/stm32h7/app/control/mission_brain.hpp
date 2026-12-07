// Complete 3-Trial Competition Mission Brain for PeraBots 2026 (Option 2: Mars Rover).
//
// Zero dynamic allocation (100% static RAM — safe on STM32H743 bare-metal & macOS SIL!):
//   - Trial 1 (Fallen Stones):   25 mm OccupancyGrid + clearance-aware A* (ported from PeraBots_UC)
//   - Trial 2 (9x4 Labyrinth):   see maze.hpp
//   - Trial 3 (Lo Shu Square):   3x3 winning-move solver (Green Cube & Blue Cylinder) + 2-stage Capture FSM
#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>
#ifdef PB_T1_TRACE
#include <cstdio>
#endif
#include "robot_geometry.hpp"
#include "sensing.hpp"

namespace mission {

enum class TileColor : uint8_t {
    Unknown = 0,
    Black   = 1,
    White   = 2,
    Red     = 3,
    Blue    = 4,
    Green   = 5,
};

enum class PieceType : uint8_t {
    Empty = 0,
    Green = 1,  // 50x50x50 mm Green Cube
    Blue  = 2,  // Ø50x50 mm Blue Cylinder
};

// =============================================================================================
// 1. Trial 1 — Compact 25 mm Occupancy Grid + Clearance-Aware A* (ported from PeraBots_UC)
// =============================================================================================
class Section1Planner {
public:
    static constexpr int   kW          = 100;   // 2500 mm (Section 1 width = 2440 mm)
    static constexpr int   kH          = 52;    // 1300 mm (Section 1 depth = 1220 mm)
    static constexpr float kCellMm     = 25.0f;
    static constexpr int   kMaxNodes   = kW * kH;
    static constexpr int   kMaxPath    = 256;

    struct Cell { int16_t gx, gy; };

    void reset() {
        for (int i = 0; i < kMaxNodes; ++i) grid_[i] = 0;
        for (auto &b : fine_) b = 0U;
        ++map_ver_;
        for (auto &b : prior_) b = 0U;
        have_prior_ = false;
        for (int i = 0; i < kMaxNodes; ++i) { visited_[i] = 0U; dead_end_[i] = 0U; }
    }

    // Record visited 25 mm cells so A* avoids oscillating back over old paths
    void mark_visited(float rx_mm, float ry_mm) {
        const Cell c0 = world_to_cell(rx_mm, ry_mm);
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                const int gx = c0.gx + dx, gy = c0.gy + dy;
                if (in_bounds(gx, gy) && visited_[gy * kW + gx] < 10U) ++visited_[gy * kW + gx];
            }
    }

    // Permanently stamp a mistaken dead-end / stalled pocket ahead of the robot so A* NEVER repeats it!
    void mark_dead_end(float rx_mm, float ry_mm, float yaw_rad) {
        const float cx = rx_mm + 160.0f * std::cos(yaw_rad);
        const float cy = ry_mm + 160.0f * std::sin(yaw_rad);
        const Cell c0 = world_to_cell(cx, cy);
        for (int dy = -3; dy <= 3; ++dy)
            for (int dx = -3; dx <= 3; ++dx) {
                if (dx * dx + dy * dy > 9) continue;
                const int gx = c0.gx + dx, gy = c0.gy + dy;
                if (in_bounds(gx, gy)) dead_end_[gy * kW + gx] = 1U;
            }
    }

    // Fuse ESP32-CAM perspective & barrel-curvature-corrected free-space gap (gap_deg, gap_cm) into the map!
    void integrate_camera_gap(float rx_mm, float ry_mm, float yaw_rad, int16_t gap_deg, int16_t gap_cm) {
        if (gap_cm <= 0) return;
        const float ang = yaw_rad + static_cast<float>(gap_deg) * 0.0174533f;
        const float dx = std::cos(ang), dy = std::sin(ang);
        const float clear_mm = static_cast<float>(gap_cm) * 10.0f - 30.0f;
        for (float r = 100.0f; r < clear_mm && r < 600.0f; r += kCellMm) {
            const Cell c = world_to_cell(rx_mm + r * dx, ry_mm + r * dy);
            if (in_bounds(c.gx, c.gy)) {
                int8_t &v = grid_[c.gy * kW + c.gx];
                if (v > -4) --v;
            }
        }
        if (gap_cm < 45) {
            const float hit_mm = static_cast<float>(gap_cm) * 10.0f + 15.0f;
            const float hx = rx_mm + hit_mm * dx, hy = ry_mm + hit_mm * dy;
            mark_surface(hx, hy);
            const Cell hit = world_to_cell(hx, hy);
            if (in_bounds(hit.gx, hit.gy)) {
                int8_t &v = grid_[hit.gy * kW + hit.gx];
                if (v < 6) v = static_cast<int8_t>(v + 2);
            }
        }
    }

    static bool in_bounds(int gx, int gy) {
        return gx >= 0 && gx < kW && gy >= 0 && gy < kH;
    }

    static Cell world_to_cell(float x_mm, float y_mm) {
        return {
            static_cast<int16_t>(std::floor(x_mm / kCellMm)),
            static_cast<int16_t>(std::floor(y_mm / kCellMm)),
        };
    }

    static void cell_to_world(Cell c, float &x_mm, float &y_mm) {
        x_mm = (static_cast<float>(c.gx) + 0.5f) * kCellMm;
        y_mm = (static_cast<float>(c.gy) + 0.5f) * kCellMm;
    }

    // Fuse all 8 filtered VL53L0X beams into the occupancy grid (log-odds clamped -4..+6)
    void integrate_tof(float rx_mm, float ry_mm, float yaw_rad, const sensing::TofFilter &s) {
        const float cy = std::cos(yaw_rad), sy = std::sin(yaw_rad);
        for (uint8_t i = 0U; i < 8U; ++i) {
            if (!s.ok[i]) continue;
            const uint16_t d = static_cast<uint16_t>(s.mm[i]);
            const auto &p = sensing::kTof[i];
            const float sx = rx_mm + p.x * cy - p.y * sy;
            const float syw = ry_mm + p.x * sy + p.y * cy;
            const float ang = yaw_rad + p.yaw_deg * 0.0174533f;
            const float dx = std::cos(ang), dy = std::sin(ang);

            // The VL53L0X reports the nearest thing anywhere in its +-12.5 deg cone. So a reading is explained by the map
            // if the map has a surface in the cone at about that distance or nearer; it is NEW only if it is clearly
            // nearer than everything mapped in the cone (a cube corner at the edge of the cone is not new).
            float pred = 1800.0f;
            for (int k = -2; k <= 2; ++k) pred = std::fmin(pred, predict(sx, syw, ang + 0.109f * static_cast<float>(k)));
            bool explained = static_cast<float>(d) >= pred - 60.0f;
            // a new obstacle must be confirmed: the same sensor, 5 readings in a row, hits within 15 mm of each other
            // (a phantom from the cone's edge or a pose error moves around; a real cube stays put)
            const float hx = sx + static_cast<float>(d) * dx, hy = syw + static_cast<float>(d) * dy;
            // with a known layout, anything close to a known surface is that surface (seen with a little pose error
            // or by the cone's edge); a real stranger shows up clearly away from everything known
            if (!explained && near_prior(hx, hy, 80.0f)) explained = true;
            if (!explained && d < 450U) {
                if (std::hypot(hx - new_x_[i], hy - new_y_[i]) < 15.0f) { if (new_n_[i] < 255U) ++new_n_[i]; }
                else new_n_[i] = 1U;
                new_x_[i] = hx; new_y_[i] = hy;
                if (new_n_[i] < 5U) explained = true;
            } else new_n_[i] = 0U;
            const float clear_dist = (d < 460U) ? static_cast<float>(d) - 20.0f : 420.0f;
            // free space along the beam's centre line wipes surface marks (the VL53L0X reports the nearest thing in
            // its 25 deg cone, so a hit seen off-axis is filed on the axis: a phantom that the next beam through it
            // clears). Only cells clearly before the measured distance.
            for (float r = 20.0f; r < clear_dist - 10.0f; r += kFineMm) clear_surface(sx + r * dx, syw + r * dy);
            for (float r = 25.0f; r < clear_dist; r += kCellMm) {
                const Cell c = world_to_cell(sx + r * dx, syw + r * dy);
                if (in_bounds(c.gx, c.gy)) {
                    int8_t &v = grid_[c.gy * kW + c.gx];
                    if (v > -4 && v != 7) --v;                          // 7 = known (prior): stays
                }
            }
#ifdef PB_T1_TRACE
            if (d < 450U && !explained)
                std::fprintf(stderr, "[map] tof%d d %u pred %.0f -> new surface at (%.0f,%.0f)\n", i + 1, d, pred,
                             sx + static_cast<float>(d) * dx, syw + static_cast<float>(d) * dy);
#endif
            if (d < 450U && !explained) {   // something new (or a mapped surface seen where the map didn't expect it)
                mark_surface(sx + static_cast<float>(d) * dx, syw + static_cast<float>(d) * dy);
                const Cell hit = world_to_cell(sx + static_cast<float>(d) * dx, syw + static_cast<float>(d) * dy);
                if (in_bounds(hit.gx, hit.gy)) {
                    int8_t &v = grid_[hit.gy * kW + hit.gx];
                    if (v < 6) v = static_cast<int8_t>(v + 2 > 6 ? 6 : v + 2);
                }
            }
        }
    }

    void mark(int gx, int gy) { if (in_bounds(gx, gy)) grid_[gy * kW + gx] = 7; }   // a known obstacle cell: permanent (7)
#ifdef PB_T1_TRACE
    void dump(const char *path) const {   // simulator debugging: the map as the robot sees it
        if (FILE *f = std::fopen(path, "wb")) { std::fwrite(grid_, 1, sizeof grid_, f); std::fwrite(fine_, 1, sizeof fine_, f); std::fclose(f); }
    }
    bool load(const char *path) {
        FILE *f = std::fopen(path, "rb");
        if (!f) return false;
        const bool ok = std::fread(grid_, 1, sizeof grid_, f) == sizeof grid_ && std::fread(fine_, 1, sizeof fine_, f) == sizeof fine_;
        std::fclose(f);
        return ok;
    }
#endif
#ifdef PB_PLANNER_TEST
    // the previous planner (100 mm circle, turns anywhere) for comparisons
    int plan_old(Cell start, Cell goal, Cell out_path[kMaxPath]) {
        build_clearance();
        for (int i = 0; i < kMaxNodes; ++i) { const float c = clear_[i] * (kCellMm / 3.0f); sweep_save_[i] = clear_[i]; clear_[i] = c < 100.0f ? 0 : 60000; }
        const float keep_t = 0; (void)keep_t;
        int n = plan_raw(start, goal, out_path);
        for (int i = 0; i < kMaxNodes; ++i) clear_[i] = sweep_save_[i];
        return n;
    }
    uint16_t sweep_save_[kMaxNodes]{};
    int plan_raw(Cell start, Cell goal, Cell out_path[kMaxPath]) {   // plain A* on clear_ != 0
        for (int i = 0; i < kMaxNodes; ++i) { g_cost_[i] = 1e9f; parent_[i] = -1; closed_[i] = 0U; }
        int hs = 0; const int s_id = start.gy * kW + start.gx, g_id = goal.gy * kW + goal.gx;
        g_cost_[s_id] = 0; push_heap(hs, s_id, heur(start.gx, start.gy, goal.gx, goal.gy));
        static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1}, kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
        bool found = false;
        while (hs > 0) {
            const int cur = pop_heap(hs); if (closed_[cur]) continue; closed_[cur] = 1; if (cur == g_id) { found = true; break; }
            for (int d = 0; d < 8; ++d) {
                const int nx = cur % kW + kDx[d], ny = cur / kW + kDy[d]; if (!in_bounds(nx, ny)) continue;
                const int nid = ny * kW + nx; if (closed_[nid] || (clear_[nid] == 0 && nid != g_id)) continue;
                const float ng = g_cost_[cur] + (d < 4 ? 1.0f : 1.414f);
                if (ng < g_cost_[nid]) { g_cost_[nid] = ng; parent_[nid] = (int16_t)cur; push_heap(hs, nid, ng + heur(nx, ny, goal.gx, goal.gy)); }
            }
        }
        if (!found) return 0;
        int len = 0, cur = g_id;
        while (cur >= 0 && len < kMaxPath) { out_path[len++] = {(int16_t)(cur % kW), (int16_t)(cur / kW)}; if (cur == s_id) break; cur = parent_[cur]; }
        for (int i = 0; i < len / 2; ++i) { const Cell t = out_path[i]; out_path[i] = out_path[len - 1 - i]; out_path[len - 1 - i] = t; }
        return len;
    }
#endif

    // Forget phantom obstacles near the robot if A* gets boxed in by drift
    void forget_near(float rx_mm, float ry_mm, float radius_mm = 180.0f) {
        const Cell c0 = world_to_cell(rx_mm, ry_mm);
        const int r = static_cast<int>(radius_mm / kCellMm) + 1;
        for (int dy = -r; dy <= r; ++dy) {
            for (int dx = -r; dx <= r; ++dx) {
                if (dx * dx + dy * dy > r * r) continue;
                const int gx = c0.gx + dx, gy = c0.gy + dy;
                if (in_bounds(gx, gy) && grid_[gy * kW + gx] > 0 && grid_[gy * kW + gx] != 7) grid_[gy * kW + gx] = 0;
            }
        }
        // and the fine surfaces it learned there (the known layout stays): drift and phantoms near the robot are
        // what boxes it in (PeraBots_UC: SECTION_1_FORGET_RADIUS)
        const int n = static_cast<int>(radius_mm / kFineMm);
        const int fx0 = static_cast<int>(std::floor(rx_mm / kFineMm)), fy0 = static_cast<int>(std::floor(ry_mm / kFineMm));
        for (int dy = -n; dy <= n; ++dy)
            for (int dx = -n; dx <= n; ++dx) {
                if (dx * dx + dy * dy > n * n) continue;
                const int x = fx0 + dx, y = fy0 + dy;
                if (x < 0 || y < 0 || x >= kFW || y >= kFH) continue;
                const int b = y * kW * 4 + x;
                if (!((prior_[b >> 3] >> (b & 7)) & 1U)) fine_[b >> 3] &= static_cast<uint8_t>(~(1U << (b & 7)));
            }
    }

    // ---- Option 2's real footprint (CAD, travel pose = jaws at block width) ----
    // Driving straight needs half the body width: 79 mm (+15 mm margin). A change of direction is a turn on the spot
    // about the axle: the planner rotates the real outline (body + arm, jaw corner 123 mm from the axle) through the
    // turn and only allows it where nothing is touched. The old plain circle (75 / 100 mm, turn anywhere) let the
    // jaws hit obstacle corners whenever the route bent next to them (9 of 13 turns on the real Trial 1 layout).
    // the coarse grid only proposes routes (body half-width 79 mm minus the grid's blur); the fine outline checks decide
    static constexpr float kTravelMm = robot::kHalfWidthMm - 4.0f, kTravelTightMm = robot::kHalfWidthMm - 12.0f,
                           kComfortMm = 150.0f, kTouchMarginMm = 3.0f;

    // Robot outline around the wheel axle (mm, x forward, y left), travel pose: body (wheels, deck, cover) and the
    // arm (wrist + jaws at block width). Sampled every ~10 mm along both outlines.
    struct Pt { float x, y; };
    static constexpr int kOutline = 160;
    static const Pt *outline() {
        static Pt pts[kOutline];
        static bool made = false;
        if (!made) {
            int n = 0;
            auto edge = [&](float x0, float y0, float x1, float y1) {
                const int k = static_cast<int>(std::hypot(x1 - x0, y1 - y0) / 8.0f) + 1;
                for (int i = 0; i < k && n < kOutline; ++i) pts[n++] = {x0 + (x1 - x0) * i / k, y0 + (y1 - y0) * i / k};
            };
            // the robot's outline around the axle (robot_geometry.hpp): body, wheels, stowed arm
            for (const auto &r : robot::kOutline) {
                edge(r[0], r[2], r[1], r[2]); edge(r[1], r[2], r[1], r[3]); edge(r[1], r[3], r[0], r[3]); edge(r[0], r[3], r[0], r[2]);
            }
            while (n < kOutline) pts[n++] = pts[0];
            made = true;
        }
        return pts;
    }
    // Fine map of obstacle SURFACES (6.25 mm cells, one bit each): where the ToF actually hit. The 25 mm grid blurs
    // every edge by up to 12.5 mm, too much for a robot that has a few mm to spare when it turns in a 250 mm lane.
    static constexpr int kFine = 4, kFW = kW * kFine, kFH = kH * kFine;
    static constexpr float kFineMm = kCellMm / kFine;
    void mark_surface(float x_mm, float y_mm) {
        const int fx = static_cast<int>(std::floor(x_mm / kFineMm)), fy = static_cast<int>(std::floor(y_mm / kFineMm));
        if (fx < 0 || fy < 0 || fx >= kFW || fy >= kFH) return;
        fine_[(fy * kFW + fx) >> 3] |= static_cast<uint8_t>(1U << ((fy * kFW + fx) & 7));
        ++map_ver_;
    }
    // Integrate a single optical ray from the panned Mars Rover Mast (OV3660 virtual LiDAR).
    // Sees matte-black cubes up to 680 mm (past VL53L0X's 420 mm IR cap) BEFORE the robot moves!
    void integrate_camera_ray(float x_mm, float y_mm, float h_rad, float cam_pan_deg, float ray_rel_deg,
                              float dist_mm, bool hit) {
        if (dist_mm < 110.0f || dist_mm > 680.0f) return;
        const float pan_r = cam_pan_deg * 0.0174533f;
        const float ch = std::cos(h_rad), sh = std::sin(h_rad);
        // Design 3 Mars Rover Mast camera origin: pan axis (15.5, 0) + 18.5 mm along pan
        const float cx_r = 15.5f + 18.5f * std::cos(pan_r), cy_r = 18.5f * std::sin(pan_r);
        const float ox = x_mm + cx_r * ch - cy_r * sh;
        const float oy = y_mm + cx_r * sh + cy_r * ch;
        const float a  = h_rad + (cam_pan_deg + ray_rel_deg) * 0.0174533f;
        const float dx = std::cos(a), dy = std::sin(a);
        if (hit && dist_mm < 640.0f) {
            const float hx = ox + dx * dist_mm, hy = oy + dy * dist_mm;
            // The same rules as a ToF hit (integrate_tof): near a known surface it IS that surface (80 mm: a 2 deg
            // heading error alone moves a hit 600 mm out by 21 mm), and what it adds stays forgettable: not the
            // permanent "known" value 7. A 22 mm tolerance + permanent marks left phantom specks in the Red B lane
            // that no re-plan or forget_near could remove (the robot stood there re-planning "no route").
            if (!have_prior_ || !near_prior(hx, hy, 80.0f)) {
                mark_surface(hx, hy);
                const Cell c = world_to_cell(hx, hy);
                if (in_bounds(c.gx, c.gy)) {
                    int8_t &v = grid_[c.gy * kW + c.gx];
                    if (v < 6 && v != 7) v = static_cast<int8_t>(v + 2 > 6 ? 6 : v + 2);
                }
            }
        }
    }
    // safety margin in fine cells around every surface (1 = 6 mm): sensor noise and drift
    int margin_cells = 2;
    // true: only NEW surfaces count (not the known layout) - for "is something unexpected in my way" checks
    bool new_only = false;
    // distance along a ray (from x, y at angle a) to the first mapped surface, up to 1800 mm (exact, no margin)
    float predict(float x, float y, float a) const {
        const float dx = std::cos(a), dy = std::sin(a);
        for (float r = 0.0f; r < 1800.0f; r += 4.0f) {
            const int fx = static_cast<int>(std::floor((x + r * dx) / kFineMm)), fy = static_cast<int>(std::floor((y + r * dy) / kFineMm));
            if (fx < 0 || fy < 0 || fx >= kFW || fy >= kFH) return r;
            if ((fine_[(fy * kFW + fx) >> 3] >> ((fy * kFW + fx) & 7)) & 1U) return r;
        }
        return 1800.0f;
    }
    void clear_surface(float x_mm, float y_mm) {
        const int fx = static_cast<int>(std::floor(x_mm / kFineMm)), fy = static_cast<int>(std::floor(y_mm / kFineMm));
        if (fx < 0 || fy < 0 || fx >= kFW || fy >= kFH) return;
        const int b = fy * kFW + fx;
        if ((prior_[b >> 3] >> (b & 7)) & 1U) return;                       // known walls / cubes stay
        if ((fine_[b >> 3] >> (b & 7)) & 1U) { fine_[b >> 3] &= static_cast<uint8_t>(~(1U << (b & 7))); ++map_ver_; }
    }
    // a known (prior) surface: the arena walls and, if used, the official cube layout. Permanent.
    void mark_prior_surface(float x_mm, float y_mm) {
        mark_surface(x_mm, y_mm);
        const int fx = static_cast<int>(std::floor(x_mm / kFineMm)), fy = static_cast<int>(std::floor(y_mm / kFineMm));
        if (fx < 0 || fy < 0 || fx >= kFW || fy >= kFH) return;
        prior_[(fy * kFW + fx) >> 3] |= static_cast<uint8_t>(1U << ((fy * kFW + fx) & 7));
        have_prior_ = true;
    }
    // any known surface within r mm (square search on the fine map)
    bool near_prior(float x_mm, float y_mm, float r) const {
        if (!have_prior_) return false;
        const int n = static_cast<int>(r / kFineMm);
        const int fx = static_cast<int>(std::floor(x_mm / kFineMm)), fy = static_cast<int>(std::floor(y_mm / kFineMm));
        for (int dy = -n; dy <= n; ++dy)
            for (int dx = -n; dx <= n; ++dx) {
                const int x = fx + dx, y = fy + dy;
                if (x < 0 || y < 0 || x >= kFW || y >= kFH) continue;
                if ((prior_[(y * kFW + x) >> 3] >> ((y * kFW + x) & 7)) & 1U) return true;
            }
        return false;
    }
    // Is there a surface within the margin of this point? One lookup in a copy of the map where every surface is
    // already grown by the margin (rebuilt only when the map, the margin or new_only changed): the old way tested a
    // (2m+1)^2 block per outline point, ~25x the work, and made one plan take seconds on the MCU.
    bool surface_at(float x_mm, float y_mm) const {
        const int fx = static_cast<int>(std::floor(x_mm / kFineMm)), fy = static_cast<int>(std::floor(y_mm / kFineMm));
        if (fx < 0 || fy < 0 || fx >= kFW || fy >= kFH) return false;         // past the map edge (the real walls are mapped)
        const int b = fy * kFW + fx;
        if (margin_cells <= 0)
            return ((fine_[b >> 3] >> (b & 7)) & 1U) && !(new_only && ((prior_[b >> 3] >> (b & 7)) & 1U));
        if (dil_ver_ != map_ver_ || dil_m_ != margin_cells || dil_new_ != new_only) dilate();
        return (dil_[b >> 3] >> (b & 7)) & 1U;
    }
    // How far a real cube may sit from the official layout: placement (+-10 mm) and a small turn (+-3 deg moves a
    // 100 mm cube's corner ~3 mm more). The layout's surfaces get this much extra margin (2 fine cells = 12 mm):
    // planned 18 mm from where the rulebook says a cube is, a cube 13 mm off left 5 mm (regress.py: 1 run in 4
    // touched a cube with jittered layouts). Seen surfaces (ToF) are where they are: no extra.
    int prior_extra_cells = 2;
    void dilate() const {   // dil_ = fine_ grown by margin_cells, the layout's surfaces by margin_cells + extra
        const int m = margin_cells;
        auto bit = [](const uint8_t *a, int b) { return ((a[b >> 3] >> (b & 7)) & 1U) != 0U; };
        auto set = [](uint8_t *a, int b) { a[b >> 3] |= static_cast<uint8_t>(1U << (b & 7)); };
        // separable square dilation of the cells src() marks by r, OR-ed into dil_
        auto grow = [&](auto src, int r) {
            for (auto &v : tmp_) v = 0U;
            for (int y = 0; y < kFH; ++y) {
                if (tick && (y & 31) == 0) tick();
                int run = -1000;                              // last surface x in this row (forward)
                for (int x = 0; x < kFW; ++x) {
                    if (src(y * kFW + x)) run = x;
                    if (x - run <= r) set(tmp_, y * kFW + x);
                }
                run = 100000;                                 // backward
                for (int x = kFW - 1; x >= 0; --x) {
                    if (src(y * kFW + x)) run = x;
                    if (run - x <= r) set(tmp_, y * kFW + x);
                }
            }
            for (int x = 0; x < kFW; ++x) {
                if (tick && (x & 31) == 0) tick();
                int run = -1000;
                for (int y = 0; y < kFH; ++y) {
                    const int b = y * kFW + x;
                    if (bit(tmp_, b)) run = y;
                    if (y - run <= r) set(dil_, b);
                }
                run = 100000;
                for (int y = kFH - 1; y >= 0; --y) {
                    const int b = y * kFW + x;
                    if (bit(tmp_, b)) run = y;
                    if (run - y <= r) set(dil_, b);
                }
            }
        };
        for (auto &v : dil_) v = 0U;
        grow([&](int b) { return bit(fine_, b) && !(new_only && bit(prior_, b)); }, m);
        // the layout's extra (not for new_only checks, and only one cell at the smallest margin: tight spots)
        const int e = m <= 1 ? (prior_extra_cells > 0 ? 1 : 0) : prior_extra_cells;
        if (!new_only && have_prior_ && e > 0) grow([&](int b) { return bit(prior_, b); }, m + e);
        dil_ver_ = map_ver_; dil_m_ = m; dil_new_ = new_only;
    }
    // the outline at (cx, cy) heading a touches a surface?
    bool outline_hits(float cx, float cy, float a) const {
        // open space: nothing within the spin circle (+ margin) of the axle -> nothing can touch (planning only,
        // when the clearance map is fresh)
        if (prefilter_ && clear_at(cx, cy) > robot::kSpinRadiusMm + (margin_cells + prior_extra_cells) * kFineMm + 12.0f) return false;
        const Pt *o = outline();
        const float ca = std::cos(a), sa = std::sin(a);
        for (int i = 0; i < kOutline; ++i)
            if (surface_at(cx + o[i].x * ca - o[i].y * sa, cy + o[i].x * sa + o[i].y * ca)) return true;
        return false;
    }
    // Clearance (mm) of the grid at a world point, conservative by half a cell diagonal
    float clear_at(float x_mm, float y_mm) const {
        const Cell c = world_to_cell(x_mm, y_mm);
        if (!in_bounds(c.gx, c.gy)) return 0.0f;
        return static_cast<float>(clear_[c.gy * kW + c.gx]) * (kCellMm / 3.0f) - 12.5f;   // half a cell (obstacle cells are marked by their centre)
    }
    // Turning on the spot with the axle at (cx, cy) mm from heading a1 to a2 (rad, the short way): outline clear?
    bool sweep_clear(float cx, float cy, float a1, float a2) const {
        float da = a2 - a1;
        while (da > 3.14159265f) da -= 6.2831853f;
        while (da < -3.14159265f) da += 6.2831853f;
        const int steps = static_cast<int>(std::fabs(da) / 0.0436f) + 1;    // every 2.5 deg (jaw tip moves 5 mm)
        for (int k = 0; k <= steps; ++k)
            if (outline_hits(cx, cy, a1 + da * static_cast<float>(k) / steps)) return false;
        return true;
    }
    // a leg; from the robot's current spot the first 60 mm only need the exact surfaces (see route_core)
    bool segment_clear_from(float ax, float ay, float bx, float by, bool from_start) {
        if (!from_start) return segment_clear(ax, ay, bx, by, 0.0f);
        const float L = std::hypot(bx - ax, by - ay);
        if (L < 1.0f) return true;
        const float t = L > 60.0f ? 60.0f / L : 1.0f, mx = ax + (bx - ax) * t, my = ay + (by - ay) * t;
        const int keep = margin_cells;
        margin_cells = 0;
        const bool near_ok = segment_clear(ax, ay, mx, my, 0.0f);
        margin_cells = keep;
        return near_ok && (t >= 1.0f || segment_clear(mx, my, bx, by, 0.0f));
    }
    // Driving straight from a to b while pointing at `heading` (driving backwards keeps the robot's heading: the
    // segment's own direction would put the arm at the back). The first 60 mm count only the exact surfaces.
    bool drive_clear(float ax, float ay, float bx, float by, float heading, bool *still_touching = nullptr) {
        const float L = std::hypot(bx - ax, by - ay);
        const int n = static_cast<int>(L / 8.0f) + 1;
        const int keep = margin_cells;
        margin_cells = 0;
        const bool stuck = outline_hits(ax, ay, heading);   // already touching (map or real): moving off is the point
        // touching: the first 60 mm may still touch (sliding off the cube), up to 120 mm only the exact surfaces count
        const float skip = stuck ? 60.0f : 0.0f, exact = stuck ? 120.0f : 60.0f;
        if (stuck && L < skip) { margin_cells = keep; if (still_touching) *still_touching = true; return false; }
        bool ok = true;
        for (int k = 0; k <= n && ok; ++k) {
            const float t = static_cast<float>(k) / n, d = t * L;
            if (d < skip) continue;
            margin_cells = d < exact ? 0 : keep;
            if (outline_hits(ax + (bx - ax) * t, ay + (by - ay) * t, heading)) ok = false;
        }
        margin_cells = keep;
        return ok;
    }
    // Driving straight from a to b: the outline (at the segment's heading) touches nothing, checked every 8 mm
    bool segment_clear(float ax, float ay, float bx, float by, float travel) const {
        (void)travel;
        const float L = std::hypot(bx - ax, by - ay);
        const float h = L > 1.0f ? std::atan2(by - ay, bx - ax) : 0.0f;
        const int n = static_cast<int>(L / 8.0f) + 1;                       // the outline is sampled every 8 mm too
        for (int k = 0; k <= n; ++k) {
            const float t = static_cast<float>(k) / n;
            if (outline_hits(ax + (bx - ax) * t, ay + (by - ay) * t, h)) return false;
        }
        return true;
    }

    // The route the robot drives: straight segments at any angle, turning on the spot only at corners where the
    // rotating outline touches nothing. out = corner points (mm, axle positions) after the start, ending at the goal.
    // Returns the number of points, 0 = no route. heading = the robot's heading now (rad).
    static constexpr int kMaxRoute = 24;
    // Heavy corner protection: tries 18 mm safety margin first, then 12 mm, then 6 mm (never 0!).
    // Forces Phase 1 routes to hug the dead center of wide lanes instead of shaving past cube corners.
    // goal_heading (rad): the robot must end pointing this way (e.g. straight into Red B); NaN = any
    int plan_route(float sx, float sy, float heading, float gx, float gy, Pt out[kMaxRoute], bool allow_tight = true,
                   float goal_heading = NAN) {
        goal_h_ = goal_heading;
        struct Off { bool &f; ~Off() { f = false; } } off{prefilter_};   // the prefilter only inside planning
        // grid searches per call: planning must never freeze the robot. Each margin gets its OWN share (8 + 8 + 12 =
        // the old 28): with one shared budget a tight spot spent all 28 on the 18 mm margin and the 12 / 6 mm tries
        // never ran, so the robot stood there re-planning "no route" for the rest of the run
        // Last resort, exact surfaces (mc 0): a jittered layout left Design 4 a 180 mm lane (36 mm a side) as the only
        // way on; refusing it trapped the robot for the rest of the run. Only after every margin failed.
        static constexpr int kBudget[4] = {8, 12, 8, 8};
        for (int mc = 3; mc >= 0; --mc) {   // 18 mm, then 12 mm, then 6 mm, then the exact surfaces
            if (tick) tick();
            budget_ = kBudget[mc];
            margin_cells = mc;
            const int r = plan_route_margin(sx, sy, heading, gx, gy, out, allow_tight);
            if (r > 0) return r;
        }
        margin_cells = 2;
        return 0;
    }
    int plan_route_margin(float sx, float sy, float heading, float gx, float gy, Pt out[kMaxRoute], bool allow_tight) {
        for (int pass = 0; pass < (allow_tight ? 2 : 1); ++pass) {
            if (tick) tick();
            const bool tight = pass == 1;
            const int r = route_core(sx, sy, heading, gx, gy, out, tight);
            if (r > 0) return r;
            if (r == 0 && margin_cells > 0) continue;   // last tier: also try "straight on first" (a narrow lane the
                                                        // robot already points along, where no turn fits)
            // the first turn doesn't fit where the robot stands: drive straight on (or back) first, then route
            // (in a corridor narrower than the 246 mm the jaws sweep, the robot can't turn at all: it has to drive
            //  along it to where it opens up; backwards counts too)
            bool blocked[2] = {false, false};
            if (budget_ < 6) budget_ = 6;   // the drive-out search gets its own tries
            for (float d = 25.0f; d <= 1500.0f; d += 25.0f) {
                if (tick) tick();
                for (int sgn = 1; sgn >= -1; sgn -= 2) {
                    if (budget_ <= 0) return 0;
                    if (blocked[sgn > 0 ? 0 : 1]) continue;
                    const float px = sx + sgn * d * std::cos(heading), py = sy + sgn * d * std::sin(heading);
                    bool touching = false;
                    if (!drive_clear(sx, sy, px, py, heading, &touching)) {
                        if (touching) continue;   // not free of the cube yet: try a longer move
#ifdef PB_PLANNER_DEBUG
                        std::printf("drive-out %s blocked at %.0f mm\n", sgn > 0 ? "fwd" : "back", d);
#endif
                        blocked[sgn > 0 ? 0 : 1] = true; continue;
                    }
                    float sx2, sy2; (void)sx2; (void)sy2;
                    if (!sweep_clear(px, py, heading, heading + 1.5708f) && !sweep_clear(px, py, heading, heading - 1.5708f)) continue;   // still no room to turn here
                    Pt rest[kMaxRoute];
                    const int k = route_core(px, py, heading, gx, gy, rest, tight);
                    if (k > 0 && k < kMaxRoute) {
                        out[0] = {px, py};
                        for (int i = 0; i < k; ++i) out[i + 1] = rest[i];
                        return k + 1;
                    }
                }
            }
        }
        return 0;
    }

private:
    // grid search -> straight segments (string pulling) -> every corner checked by rotating the outline; a corner
    // that touches gets its cells blocked and the search runs again. -1 = only the first turn (at the start) fails.
    int route_core(float sx, float sy, float heading, float gx, float gy, Pt out[kMaxRoute], bool tight) {
        for (int i = 0; i < kMaxNodes; ++i) nogo_[i] = 0U;
        const float travel = tight ? kTravelTightMm : kTravelMm;
        Cell path[kMaxPath];
        bool start_failed = false;
        int start_fails = 0;
        for (int attempt = 0; attempt < 60; ++attempt) {
            if (--budget_ < 0) return start_failed ? -1 : 0;
            if (tick) tick();                // e.g. feed the watchdog: a plan can take a while on the MCU
            const int n = plan(world_to_cell(sx, sy), world_to_cell(gx, gy), tight, path);
            if (n < 2) return start_failed ? -1 : 0;
            Pt pts[kMaxRoute + 1];
            int m = 0;
            pts[m++] = {sx, sy};
            int i = 0;
            auto at = [&](int j, float &x, float &y) { if (j == n - 1) { x = gx; y = gy; } else cell_to_world(path[j], x, y); };
            while (i < n - 1 && m < kMaxRoute) {
                // farthest path cell reachable in a clear straight line: binary search (the grid route bends
                // smoothly, so "visible" is nearly monotonic along it), then accept the goal if it is visible.
                // From the start: the same "leaving" test as the route check (exact surfaces for the first 60 mm):
                // with the full margin a robot near a cube got a first corner 15 mm away = a spin on the spot that
                // failed its margin, and the no-go cells then sealed it in ("no route" for the rest of the run)
                const bool first = (m == 1);
                auto vis = [&](float ax, float ay, float bx, float by) {
                    return first ? segment_clear_from(ax, ay, bx, by, true) : segment_clear(ax, ay, bx, by, travel);
                };
                int lo = i + 1, hi = n - 1;
                float jx, jy;
                at(hi, jx, jy);
                if (vis(pts[m - 1].x, pts[m - 1].y, jx, jy)) lo = hi;
                else {
                    while (hi - lo > 1) {
                        const int mid = (lo + hi) / 2;
                        at(mid, jx, jy);
                        if (vis(pts[m - 1].x, pts[m - 1].y, jx, jy)) lo = mid; else hi = mid;
                    }
                }
                for (int j = lo + 12 < n - 1 ? lo + 12 : n - 1; j > lo; --j) {   // visibility isn't perfectly monotonic
                    at(j, jx, jy);
                    if (vis(pts[m - 1].x, pts[m - 1].y, jx, jy)) { lo = j; break; }
                }
                at(lo, jx, jy);
                pts[m++] = {jx, jy};
                i = lo;
            }
            int bad = -1;
            float h = heading;
            for (int k = 1; k < m; ++k) {
                const float hn = std::atan2(pts[k].y - pts[k - 1].y, pts[k].x - pts[k - 1].x);
                // leaving where the robot already is: the exact surfaces count, not the safety margin (it may be
                // closer than the margin already; that must never trap it)
                const int keep = margin_cells;
                if (k == 1) margin_cells = 0;
                const bool turn_ok = sweep_clear(pts[k - 1].x, pts[k - 1].y, h, hn);
                margin_cells = keep;
                if (!turn_ok) { bad = k - 1; break; }
                if (!segment_clear_from(pts[k - 1].x, pts[k - 1].y, pts[k].x, pts[k].y, k == 1)) { bad = k; break; }
                h = hn;
            }
            if (bad < 0 && goal_h_ == goal_h_ && !sweep_clear(pts[m - 1].x, pts[m - 1].y, h, goal_h_)) bad = m - 1;   // final turn
#ifdef PB_PLANNER_DEBUG
            if (attempt == 0) { std::printf("  corners:"); for (int k = 0; k < m; ++k) std::printf(" (%.0f,%.0f)", pts[k].x, pts[k].y); std::printf("\n"); }
            std::printf("attempt %d tight %d: %d grid cells -> %d corners, bad corner %d", attempt, tight, n, m, bad);
            if (bad >= 0) std::printf(" at (%.0f, %.0f) clear %.0f", pts[bad].x, pts[bad].y, clear_at(pts[bad].x, pts[bad].y) + 17.7f);
            std::printf("\n");
#endif
            if (bad < 0) {
                for (int k = 1; k < m; ++k) out[k - 1] = pts[k];
                return m - 1;
            }
            if (bad == 0) {
                // the turn at the start: steer the search away from leaving in that direction, but remember it.
                // After 3 such tries the robot can't turn where it stands (e.g. 39 mm from a cube): hand over to
                // "drive straight on / back first" instead of spending the whole budget here (it then had none left)
                start_failed = true;
                if (++start_fails >= 3) return -1;
                const float hn = std::atan2(pts[1].y - sy, pts[1].x - sx);
                const Cell c = world_to_cell(sx + 50.0f * std::cos(hn), sy + 50.0f * std::sin(hn));
                if (in_bounds(c.gx, c.gy) && !(c.gx == world_to_cell(sx, sy).gx && c.gy == world_to_cell(sx, sy).gy)) nogo_[c.gy * kW + c.gx] = 1U;
                else return -1;
                continue;
            }
            if (bad == m - 1) {   // the goal itself can't be reached in that pose: block the approach cell instead
                const Cell c = world_to_cell(pts[m - 2].x + 0.5f * (pts[m - 1].x - pts[m - 2].x), pts[m - 2].y + 0.5f * (pts[m - 1].y - pts[m - 2].y));
                if (c.gx == world_to_cell(gx, gy).gx && c.gy == world_to_cell(gx, gy).gy) return start_failed ? -1 : 0;
                if (in_bounds(c.gx, c.gy)) nogo_[c.gy * kW + c.gx] = 1U;
                continue;
            }
            // block the corner's 3 x 3 cells (75 mm): one cell at a time the search kept offering the next cell over,
            // where the same turn touched again, and used up its budget (Design 4 trial 1: 16 tries for one bend).
            // Never the start or goal cell, and never a cell that would leave the robot's own cell sealed in.
            const Cell c = world_to_cell(pts[bad].x, pts[bad].y);
            const Cell cg = world_to_cell(gx, gy), cs = world_to_cell(sx, sy);
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    const int nx = c.gx + dx, ny = c.gy + dy;
                    if (!in_bounds(nx, ny) || (nx == cg.gx && ny == cg.gy)) continue;
                    if (std::abs(nx - cs.gx) <= 1 && std::abs(ny - cs.gy) <= 1) continue;
                    nogo_[ny * kW + nx] = 1U;
                }
        }
        return start_failed ? -1 : 0;
    }

public:

    // Clearance of every cell = distance to the nearest obstacle cell (chamfer 3-4 distance transform, 3 = one cell)
    void build_clearance() {
        constexpr uint16_t kInf = 60000U;
        for (int i = 0; i < kMaxNodes; ++i) clear_[i] = grid_[i] >= 2 ? 0U : kInf;
        auto relax = [&](int i, int j, uint16_t w) {
            if (clear_[j] != kInf && static_cast<uint32_t>(clear_[j]) + w < clear_[i]) clear_[i] = static_cast<uint16_t>(clear_[j] + w);
        };
        for (int y = 0; y < kH; ++y)
            for (int x = 0; x < kW; ++x) {
                const int i = y * kW + x;
                if (x > 0) relax(i, i - 1, 3);
                if (y > 0) { relax(i, i - kW, 3); if (x > 0) relax(i, i - kW - 1, 4); if (x < kW - 1) relax(i, i - kW + 1, 4); }
            }
        for (int y = kH - 1; y >= 0; --y)
            for (int x = kW - 1; x >= 0; --x) {
                const int i = y * kW + x;
                if (x < kW - 1) relax(i, i + 1, 3);
                if (y < kH - 1) { relax(i, i + kW, 3); if (x < kW - 1) relax(i, i + kW + 1, 4); if (x > 0) relax(i, i + kW - 1, 4); }
            }
    }
    float clearance_mm(int gx, int gy) const {   // valid after plan() / build_clearance()
        if (!in_bounds(gx, gy)) return 0.0f;
        return static_cast<float>(clear_[gy * kW + gx]) * (kCellMm / 3.0f);
    }
    // The old circle test, kept for callers: true if an obstacle lies within inflate_cells of the cell
    bool is_blocked(int gx, int gy, int inflate_cells) const {
        if (!in_bounds(gx, gy)) return true;
        for (int dy = -inflate_cells; dy <= inflate_cells; ++dy)
            for (int dx = -inflate_cells; dx <= inflate_cells; ++dx) {
                if (dx * dx + dy * dy > inflate_cells * inflate_cells) continue;
                const int nx = gx + dx, ny = gy + dy;
                if (in_bounds(nx, ny) && grid_[ny * kW + nx] >= 2) return true;
            }
        return false;
    }

    // Footprint-aware 8-connected A*: number of waypoints (start..goal) in out_path, 0 = no route.
    // start_dir: robot heading as a grid direction (0 E, 1 W, 2 N, 3 S, 4 NE, 5 SE, 6 NW, 7 SW), -1 = unknown.
    int plan(Cell start, Cell goal, bool tight, Cell out_path[kMaxPath], int start_dir = -1) {
        if (!in_bounds(start.gx, start.gy) || !in_bounds(goal.gx, goal.gy)) return 0;
        build_clearance();
        prefilter_ = true;
        const float travel = tight ? kTravelTightMm : kTravelMm;
        for (int i = 0; i < kMaxNodes; ++i) { g_cost_[i] = 1e9f; parent_[i] = -1; closed_[i] = 0U; dir_[i] = -1; }
        int heap_sz = 0;
        const int s_id = start.gy * kW + start.gx;
        const int g_id = goal.gy  * kW + goal.gx;
        g_cost_[s_id] = 0.0f;
        dir_[s_id] = static_cast<int8_t>(start_dir);
        push_heap(heap_sz, s_id, heur(start.gx, start.gy, goal.gx, goal.gy));

        static constexpr int kDx[8] = {1, -1, 0, 0,  1,  1, -1, -1};
        static constexpr int kDy[8] = {0,  0, 1, -1, 1, -1,  1, -1};
        static constexpr float kStep[8] = {1.0f, 1.0f, 1.0f, 1.0f, 1.414f, 1.414f, 1.414f, 1.414f};
        static constexpr int kAng[8] = {0, 180, 90, 270, 45, 315, 135, 225};
        constexpr float kMmPerUnit = kCellMm / 3.0f;

        bool found = false;
        int pops = 0;
        while (heap_sz > 0) {
            if (tick && (++pops & 255) == 0) tick();
            const int cur = pop_heap(heap_sz);
            if (closed_[cur]) continue;
            closed_[cur] = 1U;
            if (cur == g_id) { found = true; break; }
            const int cx = cur % kW, cy = cur / kW;
            for (int d = 0; d < 8; ++d) {
                const int nx = cx + kDx[d], ny = cy + kDy[d];
                if (!in_bounds(nx, ny)) continue;
                const int nid = ny * kW + nx;
                if (closed_[nid]) continue;
                const float c_next = static_cast<float>(clear_[nid]) * kMmPerUnit;
                if (nid != g_id && c_next < travel) continue;                  // the body would touch
                const bool turn = dir_[cur] >= 0 && dir_[cur] != d;
                if (nogo_[nid]) continue;                                       // a corner here touched (plan_route)
                const float pen = (c_next < kComfortMm ? (kComfortMm - c_next) / 25.0f : 0.0f)
                                + (turn ? 0.6f : 0.0f)
                                + (visited_[nid] > 0U ? 0.35f * static_cast<float>(visited_[nid]) : 0.0f)
                                + (dead_end_[nid] ? 18.0f : 0.0f);
                const float ng = g_cost_[cur] + kStep[d] + pen;
                if (ng < g_cost_[nid]) {
                    g_cost_[nid] = ng;
                    parent_[nid] = static_cast<int16_t>(cur);
                    dir_[nid] = static_cast<int8_t>(d);
                    push_heap(heap_sz, nid, ng + heur(nx, ny, goal.gx, goal.gy));
                }
            }
        }
        if (!found) return 0;
        int len = 0;
        int cur = g_id;
        while (cur >= 0 && len < kMaxPath) {
            out_path[len++] = {static_cast<int16_t>(cur % kW), static_cast<int16_t>(cur / kW)};
            if (cur == s_id) break;
            cur = parent_[cur];
        }
        for (int i = 0; i < len / 2; ++i) { const Cell t = out_path[i]; out_path[i] = out_path[len - 1 - i]; out_path[len - 1 - i] = t; }
        return len;
    }

private:
    static float heur(int x0, int y0, int x1, int y1) {
        const float dx = static_cast<float>(x1 - x0);
        const float dy = static_cast<float>(y1 - y0);
        return std::sqrt(dx * dx + dy * dy);
    }

    void push_heap(int &sz, int id, float f) {
        if (sz >= kMaxNodes) return;
        int i = sz++;
        heap_id_[i] = static_cast<int16_t>(id);
        heap_f_[i]  = f;
        while (i > 0) {
            const int p = (i - 1) / 2;
            if (heap_f_[p] <= heap_f_[i]) break;
            swap_heap(i, p);
            i = p;
        }
    }

    int pop_heap(int &sz) {
        const int top = heap_id_[0];
        --sz;
        if (sz > 0) {
            heap_id_[0] = heap_id_[sz];
            heap_f_[0]  = heap_f_[sz];
            int i = 0;
            while (true) {
                int l = 2 * i + 1, r = 2 * i + 2, best = i;
                if (l < sz && heap_f_[l] < heap_f_[best]) best = l;
                if (r < sz && heap_f_[r] < heap_f_[best]) best = r;
                if (best == i) break;
                swap_heap(i, best);
                i = best;
            }
        }
        return top;
    }

    void swap_heap(int a, int b) {
        const int16_t ti = heap_id_[a]; heap_id_[a] = heap_id_[b]; heap_id_[b] = ti;
        const float   tf = heap_f_[a];  heap_f_[a]  = heap_f_[b];  heap_f_[b]  = tf;
    }

    int8_t  grid_[kMaxNodes]{};
    uint8_t visited_[kMaxNodes]{};  // visit count per 25 mm cell (avoids repeating old tracks)
    uint8_t dead_end_[kMaxNodes]{}; // dead-end/stall stamps (A* permanently routes around mistaken roads!)
    float   g_cost_[kMaxNodes]{};
    int16_t parent_[kMaxNodes]{};
    uint8_t closed_[kMaxNodes]{};
    int16_t heap_id_[kMaxNodes]{};
    uint8_t nogo_[kMaxNodes]{};
    mutable uint8_t dil_[(kW * 4 * kH * 4 + 7) / 8]{}, tmp_[(kW * 4 * kH * 4 + 7) / 8]{};
    mutable uint32_t dil_ver_ = 0xFFFFFFFFU;
    mutable int dil_m_ = -1;
    mutable bool dil_new_ = false;
    uint32_t map_ver_ = 0;
public:
    uint32_t map_version() const { return map_ver_; }   // changes whenever a surface is added or cleared
private:
    bool prefilter_ = false;
    uint8_t prior_[(kW * 4 * kH * 4 + 7) / 8]{};
    bool    have_prior_ = false;
    float   new_x_[8]{}, new_y_[8]{};
    uint8_t new_n_[8]{};
    float   goal_h_ = NAN;
public:
    void (*tick)() = nullptr;                // called during long planning (firmware: feed the watchdog)
private:
    int     budget_ = 150;
    uint8_t fine_[(kW * 4 * kH * 4 + 7) / 8]{};
    uint16_t clear_[kMaxNodes]{};
    int8_t  dir_[kMaxNodes]{};
    float   heap_f_[kMaxNodes]{};
};

// 2. Trial 2: see maze.hpp (Runner: map, exploration, reversing instead of 180 spins, tile counting).

// =============================================================================================
// 3. Trial 3 — Official 3x3 Lo Shu Magic Square Winning-Move Solver (Green Cube & Blue Cylinder)
// =============================================================================================
struct LoShuMove {
    bool      found      = false;
    uint8_t   row        = 1U;       // 0..2
    uint8_t   col        = 1U;       // 0..2
    PieceType piece      = PieceType::Green;
};

// Official PeraBots 2026 Nine-Point Board numbering (Rulebook Page 13):
//   "every row, column, and diagonal sums to 15; Position 1 is in the middle of the first row
//    (entrance side), and Position 6 is on the robot's LEFT when viewed from the entrance side."
//
//        LEFT(c=0)  MID(c=1)  RIGHT(c=2)
// Row 0: [   6         1         8   ]  <- entrance side
// Row 1: [   7         5         3   ]
// Row 2: [   2         9         4   ]  <- exit side
inline constexpr uint8_t kLoShuGrid[3][3] = {
    {6U, 1U, 8U},
    {7U, 5U, 3U},
    {2U, 9U, 4U},
};

inline bool loshu_num_to_rc(uint8_t num, uint8_t &row, uint8_t &col) {
    for (uint8_t r = 0U; r < 3U; ++r) {
        for (uint8_t c = 0U; c < 3U; ++c) {
            if (kLoShuGrid[r][c] == num) { row = r; col = c; return true; }
        }
    }
    return false;
}

// Reconstruct the 3x3 board directly from the 4 Trial 2 Maze clues (Rulebook Page 12):
//   B = blue tiles  -> Blue Cylinder 1     |  G = green tiles -> Green Cube 1
//   R = right turns -> Blue Cylinder 2     |  L = left turns  -> Green Cube 2
inline void build_board_from_maze_clues(uint8_t B, uint8_t G, uint8_t R, uint8_t L, PieceType board[3][3]) {
    for (uint8_t r = 0U; r < 3U; ++r)
        for (uint8_t c = 0U; c < 3U; ++c)
            board[r][c] = PieceType::Empty;
    uint8_t r = 0U, c = 0U;
    if (loshu_num_to_rc(B, r, c)) board[r][c] = PieceType::Blue;
    if (loshu_num_to_rc(R, r, c)) board[r][c] = PieceType::Blue;
    if (loshu_num_to_rc(G, r, c)) board[r][c] = PieceType::Green;
    if (loshu_num_to_rc(L, r, c)) board[r][c] = PieceType::Green;
}

// Given the 3x3 board and our clan piece (Blue if B > G else Green), returns the winning empty cell
// (preferring horizontal rows per Rulebook Page 14 placement guidance!).
inline LoShuMove solve_loshu(const PieceType board[3][3], PieceType our_piece) {
    static constexpr uint8_t kLines[8][3][2] = {
        {{0, 0}, {0, 1}, {0, 2}}, // horizontal rows checked FIRST (Page 14: more turning space!)
        {{1, 0}, {1, 1}, {1, 2}},
        {{2, 0}, {2, 1}, {2, 2}},
        {{0, 0}, {1, 1}, {2, 2}}, // diagonals
        {{0, 2}, {1, 1}, {2, 0}},
        {{0, 0}, {1, 0}, {2, 0}}, // vertical cols (tighter turning space)
        {{0, 1}, {1, 1}, {2, 1}},
        {{0, 2}, {1, 2}, {2, 2}},
    };
    const PieceType opp = (our_piece == PieceType::Green) ? PieceType::Blue : PieceType::Green;

    // 1. Immediate winning move for `our_piece` (2 ours + 1 empty -> sum = 15!)
    for (int l = 0; l < 8; ++l) {
        int ours = 0, empties = 0;
        uint8_t er = 0U, ec = 0U;
        for (int k = 0; k < 3; ++k) {
            const uint8_t r = kLines[l][k][0], c = kLines[l][k][1];
            if (board[r][c] == our_piece) ++ours;
            else if (board[r][c] == PieceType::Empty) { ++empties; er = r; ec = c; }
        }
        if (ours == 2 && empties == 1) return {true, er, ec, our_piece};
    }

    // 2. Block opponent's winning move if we don't have an immediate win
    for (int l = 0; l < 8; ++l) {
        int opps = 0, empties = 0;
        uint8_t er = 0U, ec = 0U;
        for (int k = 0; k < 3; ++k) {
            const uint8_t r = kLines[l][k][0], c = kLines[l][k][1];
            if (board[r][c] == opp) ++opps;
            else if (board[r][c] == PieceType::Empty) { ++empties; er = r; ec = c; }
        }
        if (opps == 2 && empties == 1) return {true, er, ec, our_piece};
    }

    // 3. Fallback: center (5) -> any empty corner -> any empty cell
    if (board[1][1] == PieceType::Empty) return {true, 1U, 1U, our_piece};
    static constexpr uint8_t kPref[8][2] = {{0,0},{0,2},{2,0},{2,2},{0,1},{1,0},{1,2},{2,1}};
    for (int i = 0; i < 8; ++i) {
        if (board[kPref[i][0]][kPref[i][1]] == PieceType::Empty) {
            return {true, kPref[i][0], kPref[i][1], our_piece};
        }
    }
    return {false, 1U, 1U, our_piece};
}

// One-call Trial 3 solver straight from the 4 Trial 2 Maze clues (B, G, R, L)
inline LoShuMove solve_from_maze_clues(uint8_t B, uint8_t G, uint8_t R, uint8_t L) {
    PieceType board[3][3]{};
    build_board_from_maze_clues(B, G, R, L, board);
    const PieceType our_piece = (B > G) ? PieceType::Blue : PieceType::Green;
    return solve_loshu(board, our_piece);
}

// =============================================================================================
// 4. Trial 3 — 2-Stage Camera -> Front ToF (ds_f) Precision Capture State Machine
// =============================================================================================
class CaptureFSM {
public:
    enum class Step : uint8_t {
        Idle = 0,
        AlignCamera,     // Stage 1: steer by the camera (obj_dx) until ds_f < 145 mm
        ApproachLaser,   // Stage 2: straight in until ds_f <= kSeatedMm (piece between the open jaws)
        LowerArm,        // Option 2 backhoe boom -> floor (-45 deg)
        CloseJaws,       // Optimus 12T->20T parallel jaws -> firm 50 mm grip
        LiftCarry,       // Backhoe boom -> carry (+25 mm clear)
        Done,
    };

    struct Cmd {
        float v_mms   = 0.0f;
        float w_rads  = 0.0f;
        bool  want_open_jaws  = false;
        bool  want_grip_block = false;
        bool  want_lift_floor = false;
        bool  want_lift_carry = false;
        bool  complete        = false;
    };

    void start(uint32_t now_ms) {
        step_ = Step::AlignCamera;
        step_t0_ = now_ms;
    }

    Step step() const { return step_; }

    // Call at control loop rate; obj_seen/obj_dx come from ESP32-CAM $PB packet (-100..+100),
    // front_mm comes from filtered ds_f VL53L0X.
    Cmd update(uint32_t now_ms, bool obj_seen, int16_t obj_dx, uint16_t front_mm) {
        Cmd out{};
        const uint32_t elapsed = now_ms - step_t0_;
        switch (step_) {
            case Step::Idle:
                break;

            case Step::AlignCamera:
                out.want_open_jaws  = true;
                out.want_lift_carry = true;   // not the floor yet: lowered, the jaws sit in ds_f's beam
                if (front_mm <= 145U) {
                    step_ = Step::ApproachLaser;
                    step_t0_ = now_ms;
                } else if (obj_seen) {
                    // Proportional camera steering: negative obj_dx = object on left -> CCW (+w)
                    const float w = -0.022f * static_cast<float>(obj_dx);
                    out.w_rads = (w > 1.2f) ? 1.2f : ((w < -1.2f) ? -1.2f : w);
                    out.v_mms  = 95.0f;
                } else {
                    out.v_mms = 50.0f; // creep gently while re-acquiring
                }
                break;

            case Step::ApproachLaser:
                out.want_open_jaws  = true;
                out.want_lift_carry = true;   // not the floor yet: lowered, the jaws sit in ds_f's beam
                if (front_mm <= kSeatedMm || elapsed > 2500U) {
                    step_ = Step::LowerArm;
                    step_t0_ = now_ms;
                } else {
                    out.v_mms = 55.0f;
                }
                break;

            case Step::LowerArm:
                out.want_open_jaws  = true;
                out.want_lift_floor = true;
                if (elapsed >= 350U) {
                    step_ = Step::CloseJaws;
                    step_t0_ = now_ms;
                }
                break;

            case Step::CloseJaws:
                out.want_lift_floor = true;
                out.want_grip_block = true;
                if (elapsed >= 450U) {
                    step_ = Step::LiftCarry;
                    step_t0_ = now_ms;
                }
                break;

            case Step::LiftCarry:
                out.want_grip_block = true;
                out.want_lift_carry = true;
                if (elapsed >= 450U) {
                    step_ = Step::Done;
                    step_t0_ = now_ms;
                }
                break;

            case Step::Done:
                out.want_grip_block = true;
                out.want_lift_carry = true;
                out.complete        = true;
                break;
        }
        return out;
    }

private:
    // ds_f (x 44 mm) to the piece's near face with the piece centred in the open jaws (jaws x 80..122 mm at carry
    // height -> centre 101 -> near face 76): 32 mm. VL53L0X readings under ~30 mm are shaky: verify on the robot.
    static constexpr uint16_t kSeatedMm = 34U;
    Step     step_    = Step::Idle;
    uint32_t step_t0_ = 0U;
};

} // namespace mission
