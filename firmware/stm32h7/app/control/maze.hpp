// Trial 2: the 9 x 4 maze. Map the walls, visit every cell, count the blue and green floor tiles, leave by the
// exit, show the majority colour. One file for the firmware and the simulator (like motion_ctrl.hpp).
//
// How it drives (Option 2: the jaws reach 127 mm ahead of the wheel axle, a cell is 238 mm between walls):
//   - only 90 deg turns (safe: the jaws sweep towards the open exit); NEVER a 180 spin in a cell. To go back the
//     robot drives BACKWARDS, centred between the walls by the side ToF, and turns only where a side is open
//   - legs go cell centre to cell centre, centred on the side walls and squared to them (wall angle from the
//     70 + 90 deg ToF pair, sensing.hpp), braking early when the front wall is near (the jaws must stay 8 mm off it)
//   - position: odometry, corrected at every stop by the walls (front / back distance, centring, wall angle)
//   - tiles: the camera looks at the floor ~155 mm ahead of the axle = the next cell; every sighting is
//     filed under the cell it falls in, the colour seen most often wins
// Maze frame: x east, y north, mm, origin = centre of cell (row 0, col 0) = Red B side; robot enters heading north.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdlib>
#ifdef PB_T1_TRACE
#include <cstdio>
#endif

#include "motion_ctrl.hpp"
#include "sensing.hpp"

namespace maze {

inline constexpr int kCols = 9, kRows = 4;
inline constexpr float kPitch = 250.0f, kHalf = 119.0f;      // cell pitch, centre to wall face
enum Dir : uint8_t { N = 0, E = 1, S = 2, W = 3 };
inline constexpr int kDc[4] = {0, 1, 0, -1}, kDr[4] = {1, 0, -1, 0};
enum Edge : uint8_t { Unknown = 0, Open = 1, Wall = 2 };
enum Color : uint8_t { None = 0, Blue = 1, Green = 2 };
inline constexpr int kExitC = kCols - 1, kExitR = kRows - 1;   // leave north from the top-right cell

struct Map {
    uint8_t edge[kRows][kCols][4]{};
    bool visited[kRows][kCols]{};
    uint16_t seen[kRows][kCols][3]{};       // tile sightings: none / blue / green

    void init() {
        for (int r = 0; r < kRows; ++r)
            for (int c = 0; c < kCols; ++c) {
                for (int d = 0; d < 4; ++d) edge[r][c][d] = Unknown;
                visited[r][c] = false;
                seen[r][c][0] = seen[r][c][1] = seen[r][c][2] = 0;
            }
        for (int c = 0; c < kCols; ++c) { edge[0][c][S] = Wall; edge[kRows - 1][c][N] = Wall; }
        for (int r = 0; r < kRows; ++r) { edge[r][0][W] = Wall; edge[r][kCols - 1][E] = Wall; }
        edge[0][0][S] = Open;                // entrance from Red B
        edge[kExitR][kExitC][N] = Open;      // exit
    }
    static bool inside(int r, int c) { return r >= 0 && r < kRows && c >= 0 && c < kCols; }
    void set(int r, int c, int d, uint8_t e) {
        if (!inside(r, c)) return;
        if (edge[r][c][d] == Unknown) edge[r][c][d] = e;
        const int r2 = r + kDr[d], c2 = c + kDc[d];
        if (inside(r2, c2) && edge[r2][c2][(d + 2) & 3] == Unknown) edge[r2][c2][(d + 2) & 3] = e;
    }
    // Rulebook: tiles lie only in dead ends (3 walls). A cell known to have 2+ open sides can't hold one, so what
    // the camera filed there (a mis-filed glimpse of a neighbour) doesn't count.
    int open_sides(int r, int c) const { int n = 0; for (int d = 0; d < 4; ++d) n += edge[r][c][d] == Open; return n; }
    int wall_sides(int r, int c) const { int n = 0; for (int d = 0; d < 4; ++d) n += edge[r][c][d] == Wall; return n; }
    bool may_be_dead_end(int r, int c) const { return open_sides(r, c) <= 1 && !(r == 0 && c == 0) && !(r == kExitR && c == kExitC); }
    Color tile(int r, int c) const {
        if (!may_be_dead_end(r, c)) return None;
        const auto &s = seen[r][c];
        if (s[1] + s[2] < 3) return None;
        return s[1] >= s[2] ? Blue : Green;
    }
    // dead ends whose tile could still change the count: not yet visited, or visited but not clearly seen
    int open_questions() const {
        int n = 0;
        for (int r = 0; r < kRows; ++r)
            for (int c = 0; c < kCols; ++c)
                if (may_be_dead_end(r, c) && (!visited[r][c] || (tile(r, c) == None && seen[r][c][0] < 20))) ++n;
        return n;
    }
    // PeraBots_UC majority_is_decided: the lead can't be overturned by the dead ends still open
#ifdef PB_T1_TRACE
    void dump() const {   // simulator: the map as the robot believes it (sim/physics/regress.py compares it with the truth)
        for (int r = 0; r < kRows; ++r)
            for (int c = 0; c < kCols; ++c)
                std::fprintf(stderr, "[maze-map] %d %d v%d e%d%d%d%d s%u,%u,%u\n", r, c, visited[r][c] ? 1 : 0, edge[r][c][0], edge[r][c][1],
                             edge[r][c][2], edge[r][c][3], seen[r][c][0], seen[r][c][1], seen[r][c][2]);
    }
#endif
    bool majority_decided() const { const int b = count(Blue), g = count(Green); return b != g && std::abs(b - g) > open_questions(); }
    int count(Color k) const {
        int n = 0;
        for (int r = 0; r < kRows; ++r) for (int c = 0; c < kCols; ++c) n += tile(r, c) == k;
        return n;
    }
    int visited_count() const {
        int n = 0;
        for (int r = 0; r < kRows; ++r) for (int c = 0; c < kCols; ++c) n += visited[r][c];
        return n;
    }
};

// Shortest route (in legs, + 0.5 per turn) over known-open edges from (r, c) facing h to the nearest cell that
// is unvisited (or to the exit cell when goal_exit). Returns the first direction to drive, or -1 if none.
inline int plan(const Map &m, int r0, int c0, int h0, bool goal_exit, int &tr, int &tc, int *run = nullptr, bool allow_unknown = false) {
    constexpr int kN = kRows * kCols * 4;
    float cost[kN];
    int16_t prev[kN];
    bool done[kN] = {};
    for (int i = 0; i < kN; ++i) { cost[i] = 1e9f; prev[i] = -1; }
    auto id = [](int r, int c, int h) { return (r * kCols + c) * 4 + h; };
    cost[id(r0, c0, h0)] = 0;
    int best = -1;
    float best_cost = 1e9f;
    for (;;) {   // Dijkstra on (cell, heading); small graph (144 nodes)
        int u = -1;
        float cu = 1e9f;
        for (int i = 0; i < kN; ++i) if (!done[i] && cost[i] < cu) { cu = cost[i]; u = i; }
        if (u < 0 || cu >= best_cost) break;
        done[u] = true;
        const int h = u & 3, cell = u >> 2, r = cell / kCols, c = cell % kCols;
        const bool goal = goal_exit ? (r == kExitR && c == kExitC) : !m.visited[r][c];
        if (goal && cu < best_cost) {
            // explore near the entrance first a little (less backtracking at the end)
            best = u; best_cost = cu;
            continue;
        }
        for (int d = 0; d < 4; ++d) {
            if (m.edge[r][c][d] != Open && !(allow_unknown && m.edge[r][c][d] == Unknown)) continue;
            const int r2 = r + kDr[d], c2 = c + kDc[d];
            if (!Map::inside(r2, c2)) continue;
            // driving in direction d: forwards if d == h, backwards if opposite, else turn 90 first
            const int rel = (d - h + 4) & 3;
            const int h2 = rel == 2 ? h : d;          // reversing keeps the heading
            const float step = 1.0f + (rel == 1 || rel == 3 ? 0.5f : 0.0f) + (rel == 2 ? 0.2f : 0.0f);
            const int v = id(r2, c2, h2);
            if (cu + step < cost[v]) { cost[v] = cu + step; prev[v] = static_cast<int16_t>(u); }
        }
    }
    if (best < 0) return -1;
    tr = (best >> 2) / kCols; tc = (best >> 2) % kCols;
    // the route's cells from the start (walk back from the goal)
    int path[kN], n = 0;
    for (int v = best; v >= 0 && n < kN; v = prev[v]) { path[n++] = v; if (v == id(r0, c0, h0)) break; }
    if (n < 2 || path[n - 1] != id(r0, c0, h0)) return -1;     // already there
    const int v1 = path[n - 2];
    const int r2 = (v1 >> 2) / kCols, c2 = (v1 >> 2) % kCols;
    int d0 = -1;
    for (int d = 0; d < 4; ++d) if (r0 + kDr[d] == r2 && c0 + kDc[d] == c2) d0 = d;
    if (run) {   // how many cells in a row the route goes the same way, through cells already visited (no stop needed)
        *run = 1;
        int pr = r2, pc = c2;
        for (int k = n - 3; k >= 0; --k) {
            const int rk = (path[k] >> 2) / kCols, ck = (path[k] >> 2) % kCols;
            if (rk != pr + kDr[d0] || ck != pc + kDc[d0] || !m.visited[pr][pc]) break;
            ++*run; pr = rk; pc = ck;
        }
    }
    return d0;
}

// Rulebook 3.2: the number of right and left turns along the SHORTEST path through the maze. A turn = a 90 deg
// change of direction within a cell, counted from entering the maze (cell (0,0), heading north) to the last exit
// cell; turns inside the exit cell (to line up with the exit door) are not counted. Unknown walls count as closed.
// Among equally short paths, the one with the fewest turns. Returns the path length in cells, -1 if no path.
inline int shortest_path_turns(const Map &m, int &right, int &left, bool unknown_open = false) {
    constexpr int kN = kRows * kCols * 4;
    int cost[kN], prev[kN];
    bool done[kN] = {};
    for (int i = 0; i < kN; ++i) { cost[i] = 1 << 30; prev[i] = -1; }
    auto id = [](int r, int c, int h) { return (r * kCols + c) * 4 + h; };
    const int s0 = id(0, 0, N);
    cost[s0] = 0;
    int goal = -1;
    for (;;) {
        int u = -1, cu = 1 << 30;
        for (int i = 0; i < kN; ++i) if (!done[i] && cost[i] < cu) { cu = cost[i]; u = i; }
        if (u < 0) break;
        done[u] = true;
        const int h = u & 3, cell = u >> 2, r = cell / kCols, c = cell % kCols;
        if (r == kExitR && c == kExitC) { goal = u; break; }    // the exit cell: whatever turn follows is not counted
        for (int d = 0; d < 4; ++d) {
            if (m.edge[r][c][d] != Open && !(unknown_open && m.edge[r][c][d] == Unknown)) continue;
            const int r2 = r + kDr[d], c2 = c + kDc[d];
            if (!Map::inside(r2, c2)) continue;
            if (((d - h + 4) & 3) == 2) continue;                 // never straight back
            const int w = 1000 + (d != h ? 1 : 0);                // length first, then fewer turns
            const int v = id(r2, c2, d);
            if (cu + w < cost[v]) { cost[v] = cu + w; prev[v] = u; }
        }
    }
    right = left = 0;
    if (goal < 0) return -1;
    int len = 0;
    for (int v = goal; prev[v] >= 0; v = prev[v]) {
        const int h_out = v & 3, h_in = prev[v] & 3;             // turned in cell prev[v] from h_in to h_out
        const int rel = (h_out - h_in + 4) & 3;
        if (rel == 1) ++right; else if (rel == 3) ++left;
        ++len;
    }
    return len + 1;
}

// ------------------------------------------------------------------ the runner (200 Hz)
struct Inputs {
    sensing::Walls walls;            // from the filtered ToF
    const sensing::TofFilter *tof;   // raw-ish distances (back sensor)
    Color floor_ahead;               // camera: colour of the floor tile under the panned/tilted camera ROI
    bool floor_valid;
    float cam_pan_deg  = 0.0f;       // actual Mars Rover Mast horizontal pan (+90 left, -90 right)
    float cam_tilt_deg = 44.0f;      // actual Mars Rover Mast vertical tilt (deg down from horizon)
    bool  cam_settled  = true;       // true when pan servo is within ~4 deg of target (prevents blur mis-filing)
};

// How far off the cell centre the robot may spin: the half-cell (119 mm to a wall face) minus the spin radius, less
// 8 mm for the wall-reading noise. Design 4: 119 - 94.9 - 8 = 16 mm (the fixed 25 / 20-30 mm suited Design 3 less
// badly and let Design 4 brush walls in spins). Never below 10 mm (the ToF can't centre finer than that).
inline constexpr float kSpinTol = (119.0f - robot::kSpinRadiusMm - 8.0f) < 10.0f ? 10.0f : (119.0f - robot::kSpinRadiusMm - 8.0f);

class Runner {
public:
    enum State : uint8_t { Idle, Enter, Settle, Align, Turn, Leg, Exit, Done, Failed, Peek, Center };

    // start from where Trial 1 left the robot: axle (x0, y0) mm in the maze frame (cell (0,0) centre = origin),
    // facing north (the full run turns it first). The Enter leg drives to cell (0,0)'s centre.
    void start_at(motion::Controller &C, float x0, float y0) {
        start(C);
        x = x0; y = y0;
        C.move(-y0 > 20.0f ? -y0 : 20.0f);
    }
    void start(motion::Controller &C) {
        m.init();
        decided_logged_ = false; aborts_ = 0; leg_cells_ = 1;
        // gentler turns in the maze: the trained limits (3.3 rad/s) touched a wall in 3 of 400 safe turns in the
        // simulator; 2 rad/s / 15 rad/s^2 keeps the spin circle where plan_spin expects it
        if (C.P.w_max > 2.0f) C.P.w_max = 2.0f;
        if (C.P.alpha_max > 15.0f) C.P.alpha_max = 15.0f;
        st = Enter; r = 0; c = 0; h = N;
        // start: on Red B facing north, axle ~250 mm south of cell (0,0)'s centre (set from the front ToF later)
        x = 0; y = -start_back_mm; th = kPi2;
        h_ref = C.heading_rad(); d_ref = C.distance_mm();
        C.move(start_back_mm);
        cam_pan_ = 0.0f; cam_tilt_ = 40.0f; peek_mask_ = 0;
        t = 0; legs = 0;
    }
    bool enable_side_peek = true;    // Pan-Tilt Mars Rover Mast: peek +-90 deg into unseen open side corridors!
    State state() const { return st; }
    const Map &map() const { return m; }
    int row() const { return r; }
    int col() const { return c; }
    float pos_x() const { return x; }
    float pos_y() const { return y; }
    float heading() const { return th; }   // maze frame = arena frame rotation (north = +90 deg)
    float cam_pan_cmd() const { return cam_pan_; }
    float cam_tilt_cmd() const { return cam_tilt_; }
    Color majority() const { return m.count(Blue) > m.count(Green) ? Blue : Green; }   // rulebook: never a tie
    int right_turns() const { return right_; }      // along the shortest path (valid once the maze is done)
    int left_turns() const { return left_; }
    int shortest_len() const { return path_len_; }
    int legs_driven() const { return legs; }

    void step(motion::Controller &C, const Inputs &in) {
        t += motion::kDt;
        odometry(C);
        file_tile(in);
        switch (st) {
            case Idle: case Done: case Failed: return;
            case Enter:
                cam_pan_ = 0.0f; cam_tilt_ = 40.0f;
                steer_leg(C, in, true);
                if (C.done()) { arrive(); }
                return;
            case Settle:
                cam_pan_ = 0.0f;
                // Dynamic 3-zone vertical tilt:
                // - wall < 220 mm ahead -> tilt steep down (54 deg) to inspect current cell floor
                // - open >= 2 cells ahead (> 450 mm) & 1-ahead already seen, 2-ahead unseen -> tilt UP (22 deg, ~410 mm reach!)
                // - normal 1-cell lookahead -> tilt 40 deg (~207 mm reach)
                if (in.walls.front && in.walls.front_mm < 220.0f) {
                    cam_tilt_ = 54.0f;
                } else if ((!in.walls.front || in.walls.front_mm > 450.0f)
                           && !cell_unseen(r + kDr[h], c + kDc[h])
                           && cell_unseen(r + 2 * kDr[h], c + 2 * kDc[h])) {
                    cam_tilt_ = 22.0f;
                } else {
                    cam_tilt_ = 40.0f;
                }
                // stand still ~0.15 s so the ToF median holds 3 fresh readings, then read the walls
                if (t - t_state < 0.15f) return;
                sense(in);
                // square up to the walls: > 2.5 deg off, at most twice per cell (the wall angle is noisy: it looped 7x)
                if (in.walls.heading_ok && std::fabs(in.walls.heading_err) > 0.044f && std::fabs(in.walls.heading_err) < 0.14f && aligns_ < 2) {
                    ++aligns_;
                    C.turn(-in.walls.heading_err * 57.2958f);
                    st = Align; t_state = t;
                    return;
                }
                // Before moving: peek +-90 deg into any open left/right side corridor whose tile color is still unseen!
                if (enable_side_peek && start_side_peek()) return;
                decide(C, in);
                return;
            case Peek: {
                // Hold panned +-90 deg at tilt=38 deg (~220 mm reach = center of adjacent 250 mm cell!) for 0.28 s
                if (t - t_state < 0.28f) return;
                if (advance_side_peek()) return;
                cam_pan_ = 0.0f;
                cam_tilt_ = (in.walls.front && in.walls.front_mm < 220.0f) ? 54.0f : 40.0f;
                decide(C, in);
                return;
            }
            case Align:
                if (C.done()) { st = Settle; t_state = t - 0.1f; }
                return;
            case Turn:
                cam_pan_ = 0.0f; cam_tilt_ = 40.0f;
                if (C.done()) {
                    if (turn_backing_) { turn_backing_ = false; C.turn(turn_rest_deg_); t_state = t; return; }
                    // did it really turn? (a spin that hits a wall stops part-way and the controller still calls it
                    // done after its time is up: the next leg then went off at 40-50 deg)
                    float e = th - grid_th();
                    while (e > 3.14159265f) e -= 6.2831853f;
                    while (e < -3.14159265f) e += 6.2831853f;
                    if (std::fabs(e) > 0.21f && turn_retries_ < 2) {
                        ++turn_retries_;
#ifdef PB_T1_TRACE
                        std::fprintf(stderr, "[maze] t %.2f turn short by %.0f deg at (%d,%d): back off 30 mm, turn the rest\n", t, e * 57.3f, r, c);
#endif
                        C.move(-30.0f); turn_backing_ = true; turn_rest_deg_ = -e * 57.2958f; t_state = t;
                        return;
                    }
                    turn_retries_ = 0;
                    st = Settle; t_state = t - 0.1f; turned = true; aligns_ = 0;
                }
                return;
            case Center: {
                // dog-leg back to the corridor centre before a spin: turn toward it, drive (forward OR reverse to
                // avoid hitting a front wall!), turn back, then undo along-axis shift
                if (!C.done()) return;
                if (center_phase_ == 0) { C.move(center_sign_ * center_d_); }
                else if (center_phase_ == 1) { C.turn(-center_phi_); }
                else if (center_phase_ == 2) { C.move(-center_sign_ * center_d_ * std::cos(center_phi_ * 0.0174533f)); }
                else { st = Settle; t_state = t - 0.1f; return; }
                ++center_phase_;
                return;
            }
            case Leg:
                cam_pan_ = 0.0f;
                cam_tilt_ = (!reverse && in.walls.front && in.walls.front_mm < 220.0f) ? 54.0f : 40.0f;
                steer_leg(C, in, !reverse);
                // brake early for a wall ahead (forwards: the jaws stop 8 mm short of it)
                // (Design 3's front reaches 91 mm ahead of the axle: it can stop with the axle at the cell centre)
                // ONCE per leg: stop() restarts the braking move, so calling it every step near the wall meant the
                // move never finished and the leg timed out (then got marked blocked)
                if (!braked_ && !reverse && in.walls.front && in.walls.front_mm < kHalf + 2.0f + brake_mm(C)) { C.stop(); braked_ = true; }
                if (!braked_ && reverse && in.tof->ok[sensing::B] && in.tof->mm[sensing::B] + 70.1f < 92.0f + brake_mm(C)) { C.stop(); braked_ = true; }
                if (C.done()) {
                    // where did it really get to? cells actually driven, from the distance along the heading (a leg
                    // stopped early by a wall it didn't know about used to count as arrived: one cell off from then on)
                    const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
                    const float moved = (x - leg_x0_) * ux + (y - leg_y0_) * uy;   // + forwards along h
                    int n = static_cast<int>(std::lround((reverse ? -moved : moved) / kPitch));
                    n = n < 0 ? 0 : (n > leg_cells_ ? leg_cells_ : n);
                    const int sd = reverse ? ((h + 2) & 3) : static_cast<int>(h);
                    const float fnow = (!reverse && in.walls.front) ? in.walls.front_mm : sensing::kFar;
                    // unconfirmed (a lone front beam): don't file a wall the first time, but the same stop at the same
                    // place and direction again means something really is there (no endless retry)
                    bool confirmed = reverse || front_confirmed(in, fnow);
                    if (n < leg_cells_ && !confirmed) {
                        const int rw = r + kDr[sd] * n, cw = c + kDc[sd] * n;
                        if (rw == weak_r_ && cw == weak_c_ && sd == weak_d_) confirmed = true;
                        weak_r_ = rw; weak_c_ = cw; weak_d_ = sd;
                    }
                    if (n < leg_cells_ && confirmed) {
                        const int rw = r + kDr[sd] * n, cw = c + kDc[sd] * n;   // stopped here: the way on is a wall
                        const int r3 = rw + kDr[sd], c3 = cw + kDc[sd];
                        const bool already_crossed = Map::inside(rw, cw) && Map::inside(r3, c3)
                            && m.edge[rw][cw][sd] == Open && m.visited[rw][cw] && m.visited[r3][c3];
                        if (Map::inside(rw, cw) && !already_crossed) {
                            m.edge[rw][cw][sd] = Wall;
                            if (Map::inside(r3, c3)) m.edge[r3][c3][(sd + 2) & 3] = Wall;
                        }
#ifdef PB_T1_TRACE
                        std::fprintf(stderr, "[maze] t %.2f leg stopped after %d of %d cells (moved %.0f mm): %s\n",
                                     t, n, leg_cells_, moved, already_crossed ? "proven open (kept)" : "wall filed");
#endif
                    }
                    r += kDr[sd] * n; c += kDc[sd] * n;
                    if (n > 0) { aborts_ = 0; norev_r_ = norev_c_ = -1; }   // progress: the give-up count is per stuck stretch, not per run (it gave up
                                              // a whole maze after 7 aborts spread over 4 minutes)
                    ++legs; arrive(); return;
                }
                // stuck (wheels driven, not turning) or far too long: back to the cell it left, call that way blocked
                // and plan again (PeraBots_UC recover_from_aborted_leg + loop guard; it used to give up: Failed)
                if (C.stall.stuck || t - t_state > 4.0f + 2.0f * static_cast<float>(leg_cells_)) {
                    const bool was_stall = C.stall.stuck;
                    C.stall.t = 0.0f; C.stall.stuck = false;
                    (void)was_stall;
                    if (++aborts_ > 6) { st = Failed; C.stop(); return; }
#ifdef PB_T1_TRACE
                    std::fprintf(stderr, "[maze] t %.2f leg (%d,%d)->(%d,%d) aborted (%s): back to the cell, way marked blocked\n",
                                 t, r, c, tr_, tc_, was_stall ? "stall" : "timeout");
#endif
                    // Only stamp Wall if a sensor actually sees a wall ahead (or the neighbor was never visited).
                    // If the corridor ahead is proven open (> 240 mm) and/or already visited, this was a corner clip
                    // from lateral drift — back up and re-align WITHOUT corrupting the map with a phantom wall!
                    const int r2 = r + kDr[leg_dir_], c2 = c + kDc[leg_dir_];
                    const float way_mm = reverse
                        ? (in.tof->ok[sensing::B] ? in.tof->mm[sensing::B] + 70.1f : sensing::kFar)
                        : (in.walls.front ? in.walls.front_mm : sensing::kFar);
                    const bool proven_open = (way_mm > 240.0f) || (Map::inside(r2, c2) && m.visited[r2][c2] && m.edge[r][c][leg_dir_] == Open);
                    if (!proven_open) {
                        m.edge[r][c][leg_dir_] = Wall;
                        if (Map::inside(r2, c2)) m.edge[r2][c2][(leg_dir_ + 2) & 3] = Wall;
                    }
                    if (reverse) { norev_r_ = r; norev_c_ = c; }   // a reversing leg stalled: from here turn and drive forwards
                    const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
                    C.move(-((x - c * kPitch) * ux + (y - r * kPitch) * uy));   // back to where the leg started
                    st = Align; t_state = t;                                       // (Align: wait, then Settle)
                }
                return;
            case Exit:
                cam_pan_ = 0.0f; cam_tilt_ = 44.0f;
                // the exit is a 238 mm gap like every doorway: steer on its walls (a blind 200 mm move left the robot
                // scraping the exit walls for 10 s and Trial 3 starting from the wrong place)
                steer_leg(C, in, h == N);
                if (C.done()) {
                    path_len_ = shortest_path_turns(m, right_, left_); st = Done;
#ifdef PB_T1_TRACE
                    m.dump();
#endif
                }
                return;
        }
    }

private:
    static constexpr float kPi2 = 1.5707963f;
    float start_back_mm = 180.0f;   // Red B tile centre (axle) to cell (0,0) centre

    // + = the robot is LEFT of the corridor centre. Both walls: their difference; one wall: its distance vs half a
    // corridor (119 mm) - the outer walls of the maze and every corner have only one side. ok = false: no wall.
    // A wall straight ahead at `fwd` mm (from the axle) only counts if a 45 deg front sensor sees the same wall: a
    // lone front beam catching a wall post / corner (robot a few degrees off) made a false wall, a 39 mm wrong
    // position fix and a cut-off maze. True = confirmed; false = unconfirmed (braking still reacts, nothing filed).
    static bool front_confirmed(const Inputs &in, float fwd) {
        if (fwd >= 180.0f) return false;
        static constexpr int kFront45[2] = {sensing::FL45, sensing::FR45};
        for (int i : kFront45) {
            if (!in.tof->ok[i]) continue;
            float x, y;
            sensing::hit(i, in.tof->mm[i], x, y);
            if (std::fabs((x - robot::kAxleX) - fwd) < 40.0f && std::fabs(y) < kHalf + 10.0f) return true;
        }
        return false;
    }
    static float centre_err(const sensing::Walls &w, bool &ok) {
        ok = true;
        if (w.both) return w.centre_err;
        float e;
        if (w.left.wall) e = kHalf - w.left.dist;
        else if (w.right.wall) e = w.right.dist - kHalf;
        else { ok = false; return 0.0f; }
        if (std::fabs(e) > 70.0f) { ok = false; return 0.0f; }    // a post or a wall end, not the corridor wall
        return e;
    }
    float brake_mm(const motion::Controller &C) const {
        const float v = 0.5f * (C.v_est[0] + C.v_est[1]);
        return v * v / (2.0f * C.P.a_dec);
    }

    // dead reckoning of the axle in the maze frame
    void odometry(const motion::Controller &C) {
        const float dd = C.distance_mm() - d_ref, dh = C.heading_rad() - h_ref;
        d_ref = C.distance_mm(); h_ref = C.heading_rad();
        const float mid = th + 0.5f * dh;
        x += dd * std::cos(mid); y += dd * std::sin(mid);
        th += dh;
    }
    float grid_th() const { return kPi2 - h * kPi2; }   // N = +90 deg, E = 0, S = -90, W = 180

    bool cell_unseen(int rr, int cc) const {
        if (!Map::inside(rr, cc)) return false;
        return static_cast<int>(m.seen[rr][cc][None] + m.seen[rr][cc][Blue] + m.seen[rr][cc][Green]) < 4;
    }

    bool start_side_peek() {
        peek_mask_ = 0;
        const int dl = (h + 3) & 3, dr = (h + 1) & 3;
        if (m.edge[r][c][dl] == Open && cell_unseen(r + kDr[dl], c + kDc[dl])) peek_mask_ |= 1U; // bit0 = left (+90)
        if (m.edge[r][c][dr] == Open && cell_unseen(r + kDr[dr], c + kDc[dr])) peek_mask_ |= 2U; // bit1 = right (-90)
        return advance_side_peek();
    }

    bool advance_side_peek() {
        if (peek_mask_ & 1U) {
            peek_mask_ &= ~1U;
            cam_pan_ = 90.0f; cam_tilt_ = 38.0f;
            st = Peek; t_state = t;
            return true;
        }
        if (peek_mask_ & 2U) {
            peek_mask_ &= ~2U;
            cam_pan_ = -90.0f; cam_tilt_ = 38.0f;
            st = Peek; t_state = t;
            return true;
        }
        return false;
    }

    void file_tile(const Inputs &in) {
        if (!in.floor_valid || !in.cam_settled) return;
        // Exact 3D ray-floor landing point from Design 3's Mars Rover Mast (z = 158.5 mm, pan axis +7.5 mm ahead of axle)
        const float tilt_r = (in.cam_tilt_deg < 20.0f ? 20.0f : (in.cam_tilt_deg > 72.0f ? 72.0f : in.cam_tilt_deg)) * 0.0174533f;
        const float pan_r  = in.cam_pan_deg * 0.0174533f;
        float look_mm = 158.5f / std::tan(tilt_r) + 18.5f;
        if (look_mm < 80.0f) look_mm = 80.0f;
        if (look_mm > 520.0f) look_mm = 520.0f;   // supports shallow 22-deg far-corridor look (~411 mm = 2 cells ahead!)
        // Pan axis sits at x = 15.5 mm = +7.5 mm ahead of wheel axle (x = 8.0 mm)
        const float ox = x + 7.5f * std::cos(th), oy = y + 7.5f * std::sin(th);
        const float ray_a = th + pan_r;
        const float lx = ox + look_mm * std::cos(ray_a), ly = oy + look_mm * std::sin(ray_a);
        const int cc = static_cast<int>(std::floor((lx + 125.0f) / kPitch)), rr = static_cast<int>(std::floor((ly + 125.0f) / kPitch));
        if (!Map::inside(rr, cc)) return;
        const float fx = lx - cc * kPitch, fy = ly - rr * kPitch;      // stay clear of the cell borders
        if (std::fabs(fx) > 95.0f || std::fabs(fy) > 95.0f) return;
        if (m.seen[rr][cc][in.floor_ahead] < 60000) ++m.seen[rr][cc][in.floor_ahead];
    }

    void arrive() { st = Settle; t_state = t; aligns_ = 0; centers_ = 0; doglegs_ = 0; turn_retries_ = 0; grid_fixes_ = 0; }

    // read the four sides in maze directions, fix the position from the walls
    void sense(const Inputs &in) {
        m.visited[r][c] = true;
        const auto &w = in.walls;
        const float fwd = in.walls.front ? w.front_mm : sensing::kFar;
        const float back = in.tof->ok[sensing::B] ? in.tof->mm[sensing::B] + 70.1f : sensing::kFar;
        auto edge_of = [](float d) { return d < 175.0f ? Wall : (d > 215.0f ? Open : Unknown); };
        // A side wall is judged by the 70 deg sensor: it hits the wall level with the cell centre. The 90 deg side
        // sensor sits ~53 mm BEHIND the axle: stopped a little short, it saw the previous cell's wall and filed a
        // wall where the side was open (the maze then had no route). The 90 deg one only confirms: if they
        // disagree, the 70 deg one wins; without a 70 deg reading the side stays unknown unless the 90 is sure.
        auto side_of = [&](int i90, int i70) -> uint8_t {
            float x, y;
            const bool ok70 = in.tof->ok[i70];
            float lat70 = sensing::kFar;
            if (ok70) { sensing::hit_side(i70, in.tof->mm[i70], x, y); lat70 = std::fabs(y); }
            else lat70 = sensing::kFar;                       // nothing in range = open
            float lat90 = sensing::kFar;
            if (in.tof->ok[i90]) { sensing::hit(i90, in.tof->mm[i90], x, y); lat90 = std::fabs(y); }
            const uint8_t e70 = edge_of(lat70), e90 = edge_of(lat90);
            if (e70 == e90) return e70;
            return e70 != Unknown ? e70 : Unknown;
        };
        {
            uint8_t ef = edge_of(fwd);
            if (ef == Wall && !front_confirmed(in, fwd)) ef = Unknown;
            m.set(r, c, h, ef);
        }
        m.set(r, c, (h + 1) & 3, side_of(sensing::R, sensing::FR70));
        m.set(r, c, (h + 3) & 3, side_of(sensing::L, sensing::FL70));
        m.set(r, c, (h + 2) & 3, edge_of(back));
        // the cell ahead shows a coloured tile and its far wall is where it should be: tiles lie only in dead ends
        // (rulebook), so it IS one - closed on its other three sides. File it without driving in (PeraBots_UC
        // peek_at_dead_end_ahead; there the 30 deg ToF proved the walls, here the tile does).
        {
            const int ra = r + kDr[h], ca = c + kDc[h];
            if (Map::inside(ra, ca) && !m.visited[ra][ca] && m.edge[r][c][h] == Open && fwd > kHalf + kPitch - 35.0f &&
                fwd < kHalf + kPitch + 45.0f) {
                const auto &sa = m.seen[ra][ca];
                if (sa[1] + sa[2] >= 4) {
                    m.set(ra, ca, h, Wall); m.set(ra, ca, (h + 1) & 3, Wall); m.set(ra, ca, (h + 3) & 3, Wall);
                    m.visited[ra][ca] = true;
#ifdef PB_T1_TRACE
                    std::fprintf(stderr, "[maze] t %.2f dead end (%d,%d) seen from (%d,%d): %s tile, not entered\n", t, ra, ca, r, c,
                                 sa[1] >= sa[2] ? "blue" : "green");
#endif
                }
            }
        }
        // position fixes (axle vs the cell centre), along the heading and across it
        const float cx = c * kPitch, cy = r * kPitch;
        const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
        float along = (x - cx) * ux + (y - cy) * uy, across = -(x - cx) * uy + (y - cy) * ux;
        const bool fwd_wall  = front_confirmed(in, fwd) || (m.edge[r][c][h] == Wall && fwd < 240.0f && front_confirmed(in, fwd < 179.0f ? fwd : 179.0f));
        // the rear ToF has no 45 deg partners to confirm it: a post at the entrance's door edge (176 mm behind) moved
        // the position 57 mm and every leg after it ended off-centre. Only behind a wall the map already knows.
        const bool back_wall = m.edge[r][c][(h + 2) & 3] == Wall && back < 240.0f;
        if (fwd_wall) along = kHalf - fwd;
        else if (back_wall) along = back - kHalf;
        bool cok = false;
        const float ce = centre_err(w, cok);
        if (cok) across = ce;
        x = cx + along * ux - across * uy;
        y = cy + along * uy + across * ux;
        // the wall angle only when plausible: at a corner / wall end the 70 and 90 deg sensors hit different walls
        // and the 'angle' came out up to 20 deg (the robot then drove diagonally into the wrong cells)
        // (8 Dec: also trusting up to 25 deg when both side walls agree was tried with the faster gyro re-track: 0/8)
        const bool hok = w.heading_ok && std::fabs(w.heading_err) < 0.14f;
        th = grid_th() + (hok ? w.heading_err : (th - grid_th()));
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[maze] t %.2f sense (%d,%d) h %d: front %.0f left %.0f right %.0f back %.0f -> edges N%d E%d S%d W%d, fix along %.0f across %.0f"
                     " | raw L %.0f FL70 %.0f R %.0f FR70 %.0f angL %d angR %d\n",
                     t, r, c, static_cast<int>(h), fwd, w.left.dist, w.right.dist, back, m.edge[r][c][0], m.edge[r][c][1], m.edge[r][c][2],
                     m.edge[r][c][3], along, across, in.tof->mm[sensing::L], in.tof->mm[sensing::FL70], in.tof->mm[sensing::R],
                     in.tof->mm[sensing::FR70], w.left.angle_ok ? 1 : 0, w.right.angle_ok ? 1 : 0);
#endif
    }

    void decide(motion::Controller &C, const Inputs &in) {
        (void)in;
        // square up to the grid by the gyro before any leg or turn: a leg holds whatever heading the robot has, and
        // after a bump or a part-done spin that was 20-24 deg off (the wall angle can't fix that: it is only
        // trusted below 8 deg) - the leg then drove diagonally into a wall corner and stalled, again and again
        {
            float e = th - grid_th();
            while (e > 3.14159265f) e -= 6.2831853f;
            while (e < -3.14159265f) e += 6.2831853f;
            if (std::fabs(e) > 0.06f && grid_fixes_ < 3) {
                ++grid_fixes_;
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[maze] t %.2f at (%d,%d) %.0f deg off the grid: turn back square\n", t, r, c, e * 57.3f);
#endif
                C.turn(-e * 57.2958f);
                st = Align; t_state = t;
                return;
            }
        }
        // done exploring: every cell seen, or (PeraBots_UC) the majority can no longer change AND the shortest path
        // is settled (Trial 3 needs its turn counts): unknown walls as closed or as open give the same path
        int r1, l1, r2, l2;
        const int len_known = shortest_path_turns(m, r1, l1, false), len_open = shortest_path_turns(m, r2, l2, true);
        const bool decided = m.majority_decided() && len_known > 0 && len_known == len_open && r1 == r2 && l1 == l2;
        if (decided && !decided_logged_) {
            decided_logged_ = true;
#ifdef PB_T1_TRACE
            std::fprintf(stderr, "[maze] t %.2f majority decided early: blue %d green %d, %d dead ends open, %d cells visited\n",
                         t, m.count(Blue), m.count(Green), m.open_questions(), m.visited_count());
#endif
        }
        const bool explored = m.visited_count() == kRows * kCols || decided;
        int run = 1;
        int d = plan(m, r, c, h, explored, tr_, tc_, &run);
        if (d < 0 && !explored) d = plan(m, r, c, h, false, tr_, tc_, &run, /*allow_unknown=*/true);  // probe Unknown doorway!
        if (d < 0 && !explored) d = plan(m, r, c, h, true, tr_, tc_, &run);   // nothing reachable left: go home
        if (d < 0 && !explored) d = plan(m, r, c, h, true, tr_, tc_, &run, /*allow_unknown=*/true);   // exit through Unknown doorway!
        if (d < 0) {
            if (r == kExitR && c == kExitC) {          // leave north (turn first if needed)
                if (h == E || h == W) {
                    // the exit cell is a corner: centre before this spin like any other (it was skipped here, and a
                    // robot 33 mm off spun into the corner, jammed and retried for 40 s)
                    const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
                    const float along  =  (x - c * kPitch) * ux + (y - r * kPitch) * uy;
                    const float across = -(x - c * kPitch) * uy + (y - r * kPitch) * ux;
                    if (std::fabs(along) > kSpinTol && centers_ < 2) {
                        const float step = -along;
                        const bool ok_dir = step > 0.0f ? (!in.walls.front || in.walls.front_mm > 105.0f + step)
                                                        : (!in.tof->ok[sensing::B] || (in.tof->mm[sensing::B] + 70.1f) > 95.0f - step);
                        if (ok_dir) { ++centers_; C.move(step); st = Align; t_state = t; return; }
                    }
                    if (std::fabs(across) > kSpinTol && doglegs_ < 1) {
                        const bool fwd_ok  = !in.walls.front || in.walls.front_mm > 175.0f;
                        const bool back_ok = !in.tof->ok[sensing::B] || (in.tof->mm[sensing::B] + 70.1f) > 155.0f;
                        if (fwd_ok || back_ok) {
                            ++doglegs_;
                            center_sign_ = fwd_ok ? 1.0f : -1.0f;
                            center_phi_ = (across > 0.0f ? -25.0f : 25.0f) * center_sign_;
                            center_d_ = std::fabs(across) / std::sin(25.0f * 0.0174533f);
                            if (center_d_ > 80.0f) center_d_ = 80.0f;
#ifdef PB_T1_TRACE
                            std::fprintf(stderr, "[maze] t %.2f exit cell: %.0f mm off the centre before the spin: dog-leg %s\n",
                                         t, across, center_sign_ > 0.0f ? "fwd" : "rev");
#endif
                            C.turn(center_phi_); center_phase_ = 0; st = Center; t_state = t;
                            return;
                        }
                    }
                    C.turn(h == E ? 90.0f : -90.0f); h = N; st = Turn; t_state = t; return;
                }
                // centre on the 238 mm exit gap first (a robot 30-70 mm east caught the exit post with its right jaw,
                // stalled, and Trial 3 started from the wrong place): one forward dog-leg, the gap ahead is open
                if (h == N && doglegs_ < 1) {
                    const float across = -(x - c * kPitch);        // facing north: + = left (west) of the centre line
                    if (std::fabs(across) > 15.0f) {
                        ++doglegs_;
                        center_sign_ = 1.0f;
                        center_phi_ = across > 0.0f ? -25.0f : 25.0f;
                        center_d_ = std::fabs(across) / std::sin(25.0f * 0.0174533f);
                        if (center_d_ > 120.0f) center_d_ = 120.0f;
#ifdef PB_T1_TRACE
                        std::fprintf(stderr, "[maze] t %.2f exit: %.0f mm off the gap centre: dog-leg fwd\n", t, across);
#endif
                        C.turn(center_phi_); center_phase_ = 0; st = Center; t_state = t;
                        return;
                    }
                }
                C.move(h == N ? 200.0f : -200.0f);    // onto the exit tile (backwards if facing south: no 180 spin)
                st = Exit; t_state = t;
                return;
            }
#ifdef PB_T1_TRACE
            std::fprintf(stderr, "[maze] t %.2f no route (explored %d): FAILED at (%d,%d)\n", t, explored ? 1 : 0, r, c);
            m.dump();
#endif
            st = Failed; return;
        }
        int rel = (d - h + 4) & 3;
        // a reversing leg already stalled from this cell (it reversed into the same snag 7 times and gave up the
        // maze): turn round in two 90s and drive forwards instead
        if (rel == 2 && r == norev_r_ && c == norev_c_) rel = 1;
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[maze] t %.2f at (%d,%d) h %d pos (%.0f,%.0f) th %.1f -> dir %d rel %d run %d target (%d,%d)%s\n", t, r, c,
                     static_cast<int>(h), x, y, th * 57.3f, d, rel, run, tr_, tc_, explored ? " [to exit]" : "");
#endif
        if (rel == 1 || rel == 3) {                     // 90 deg turn on the spot, then the leg (next pass)
            // First: if we stopped > 25 mm short of or past the cell centre along the corridor (e.g. -90 mm short
            // before a doorway), pull straight to the cell centre BEFORE spinning 90 deg — unless we are already
            // badly off-center laterally (> 35 mm), in which case dog-leg laterally first so we don't graze a post!
            {
                const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
                const float along  =  (x - c * kPitch) * ux + (y - r * kPitch) * uy;
                const float across = -(x - c * kPitch) * uy + (y - r * kPitch) * ux;
                if (std::fabs(along) > kSpinTol && std::fabs(across) < 35.0f && centers_ < 2) {
                    const float step = -along;
                    const bool ok_dir = step > 0.0f
                        ? (!in.walls.front || in.walls.front_mm > 105.0f + step)
                        : (!in.tof->ok[sensing::B] || (in.tof->mm[sensing::B] + 70.1f) > 95.0f - step);
                    if (ok_dir) {
                        ++centers_;
#ifdef PB_T1_TRACE
                        std::fprintf(stderr, "[maze] t %.2f at (%d,%d) %.0f mm off along corridor before spin: pull %.0f mm to centre\n",
                                     t, r, c, along, step);
#endif
                        C.move(step); st = Align; t_state = t;
                        return;
                    }
                }
            }
            // Only dog-leg back to the corridor centre when genuinely far off (> 20 mm) AND we have safe
            // forward OR reverse clearance so the dog-leg itself never drives into a front wall!
            {
                const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
                const float across = -(x - c * kPitch) * uy + (y - r * kPitch) * ux;   // + = left of the centre line
                bool cok = false;
                (void)centre_err(in.walls, cok);
                const bool fwd_ok  = !in.walls.front || in.walls.front_mm > 175.0f;
                const bool back_ok = !in.tof->ok[sensing::B] || (in.tof->mm[sensing::B] + 70.1f) > 155.0f;
                if (((cok && std::fabs(across) > kSpinTol) || std::fabs(across) > kSpinTol + 8.0f) && doglegs_ < 1 && (fwd_ok || back_ok)) {
                    ++doglegs_;   // own count: an along-pull first used to block it (spun 39 mm off, into a wall)
                    center_sign_ = fwd_ok ? 1.0f : -1.0f;
                    // Moving forward: turn toward centre; reversing: turn the other way so reversing pulls the axle
                    // toward centre. (8 Dec: an angle from the body geometry, 8-25 deg with long legs, was tried and
                    //  touched more - 0/4 full runs vs 2/4 - so the 25 deg dog-leg stays)
                    center_phi_ = (across > 0.0f ? -25.0f : 25.0f) * center_sign_;
                    center_d_ = std::fabs(across) / std::sin(25.0f * 0.0174533f);
                    if (center_d_ > 80.0f) center_d_ = 80.0f;
#ifdef PB_T1_TRACE
                    std::fprintf(stderr, "[maze] t %.2f at (%d,%d) %.0f mm off the centre before a spin: dog-leg %s\n",
                                 t, r, c, across, center_sign_ > 0.0f ? "fwd" : "rev");
#endif
                    C.turn(center_phi_); center_phase_ = 0; st = Center; t_state = t;
                    return;
                }
            }
            if (turned) { turned = false; }
            C.turn(rel == 1 ? -90.0f : 90.0f);
            h = static_cast<Dir>(d);
            st = Turn; t_state = t;
            return;
        }
        turned = false;
        reverse = rel == 2;
        // Doorpost guard before a straight forward leg: if we are > 35 mm off-center laterally AND the front ToF
        // is staring at a doorpost (< 180 mm) in an Open doorway, dog-leg back to the corridor centre first so we
        // don't brake at 3 mm in an infinite loop!
        if (!reverse && in.walls.front && in.walls.front_mm < 180.0f && centers_ < 2) {
            const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
            const float across = -(x - c * kPitch) * uy + (y - r * kPitch) * ux;
            const bool back_ok = !in.tof->ok[sensing::B] || (in.tof->mm[sensing::B] + 70.1f) > 140.0f;
            if (std::fabs(across) > 30.0f && back_ok) {
                ++centers_;
                center_sign_ = -1.0f;   // reverse away from the doorpost while shifting laterally to centre!
                center_phi_ = (across > 0.0f ? -25.0f : 25.0f) * center_sign_;
                center_d_ = std::fabs(across) / std::sin(25.0f * 0.0174533f);
                if (center_d_ > 85.0f) center_d_ = 85.0f;
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[maze] t %.2f at (%d,%d) %.0f mm off-center facing doorpost (front %.0f): dog-leg rev\n",
                             t, r, c, across, in.walls.front_mm);
#endif
                C.turn(center_phi_); center_phase_ = 0; st = Center; t_state = t;
                return;
            }
        }
        // the leg: from where the axle is to the next cell centre along the heading
        // through cells already visited the leg goes on without stopping (one move over several cells)
        // Never reverse more than 1 cell without re-sensing & squaring up (multi-cell reversing jackknifes!)
        if (reverse && run > 1) run = 1;
        if (run < 1) run = 1;
        tr_ = r + kDr[d] * run; tc_ = c + kDc[d] * run;
        leg_cells_ = run; leg_dir_ = d;
        const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
        const float along_now = (x - c * kPitch) * ux + (y - r * kPitch) * uy;
        const float dist = (reverse ? -kPitch : kPitch) * static_cast<float>(run) - along_now;
        C.move(dist);
        braked_ = false; leg_x0_ = c * kPitch; leg_y0_ = r * kPitch;   // the leg counts from the cell centre
        st = Leg; t_state = t;
    }

    // centre between the side walls and square up to them while driving (forwards or backwards)
    void steer_leg(motion::Controller &C, const Inputs &in, bool forwards) {
        const auto &w = in.walls;
        float target = C.move_heading();
        // Only square to wall angle while driving forwards (wall-angle feedback while reversing can jackknife!)
        // (8 Dec: limiting this to < 3.5 deg was tried and made the maze much worse - 0/4 full runs - keep 8 deg)
        if (forwards && w.heading_ok && std::fabs(w.heading_err) < 0.14f) target = C.heading_rad() - w.heading_err;
        bool ok = false;
        float e = centre_err(w, ok);
        if (ok) {
            e = e > 30.0f ? 30.0f : (e < -30.0f ? -30.0f : e);
            target += (forwards ? -0.004f : 0.002f) * e;
        }
        const float dlt = target - C.move_heading();
        // at most ~5 deg from the leg's start heading (squared to the grid by the gyro before every leg): the wall angle
        // at a new cell's wall END is bogus, and steering on it in a closed loop turned the robot 15-22 deg into walls
        C.steer(dlt > 0.25f ? 0.25f : (dlt < -0.25f ? -0.25f : dlt));
    }

    Map m;
    State st = Idle;
    int r = 0, c = 0, tr_ = 0, tc_ = 0, legs = 0, right_ = 0, left_ = 0, path_len_ = -1;
    Dir h = N;
    bool reverse = false, turned = false, decided_logged_ = false, braked_ = false;
    int leg_cells_ = 1, leg_dir_ = 0, aborts_ = 0, aligns_ = 0;
    float leg_x0_ = 0.0f, leg_y0_ = 0.0f, turn_rest_deg_ = 0.0f, center_phi_ = 0.0f, center_d_ = 0.0f, center_sign_ = 1.0f;
    int norev_r_ = -1, norev_c_ = -1;   // cell where a reversing leg stalled
    int turn_retries_ = 0, centers_ = 0, doglegs_ = 0, center_phase_ = 0, weak_r_ = -1, weak_c_ = -1, weak_d_ = -1, grid_fixes_ = 0;
    bool turn_backing_ = false;
    uint8_t peek_mask_ = 0;
    float cam_pan_ = 0.0f, cam_tilt_ = 40.0f;
    float x = 0, y = 0, th = kPi2, h_ref = 0, d_ref = 0, t = 0, t_state = 0;
};

}  // namespace maze
