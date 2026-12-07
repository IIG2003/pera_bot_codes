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
inline int plan(const Map &m, int r0, int c0, int h0, bool goal_exit, int &tr, int &tc, int *run = nullptr) {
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
            if (m.edge[r][c][d] != Open) continue;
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
inline int shortest_path_turns(const Map &m, int &right, int &left) {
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
            if (m.edge[r][c][d] != Open) continue;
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

class Runner {
public:
    enum State : uint8_t { Idle, Enter, Settle, Align, Turn, Leg, Exit, Done, Failed, Peek };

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
                cam_tilt_ = (in.walls.front && in.walls.front_mm < 220.0f) ? 54.0f : 40.0f;
                // stand still ~0.15 s so the ToF median holds 3 fresh readings, then read the walls
                if (t - t_state < 0.15f) return;
                sense(in);
                if (in.walls.heading_ok && std::fabs(in.walls.heading_err) > 0.026f) {   // > 1.5 deg off the grid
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
                if (C.done()) { st = Settle; t_state = t - 0.1f; turned = true; }
                return;
            case Leg:
                cam_pan_ = 0.0f;
                cam_tilt_ = (!reverse && in.walls.front && in.walls.front_mm < 220.0f) ? 54.0f : 40.0f;
                steer_leg(C, in, !reverse);
                // brake early for a wall ahead (forwards: the jaws stop 8 mm short of it)
                // (Design 3's front reaches 91 mm ahead of the axle: it can stop with the axle at the cell centre)
                if (!reverse && in.walls.front && in.walls.front_mm < kHalf + 2.0f + brake_mm(C)) C.stop();
                if (reverse && in.tof->ok[sensing::B] && in.tof->mm[sensing::B] + 70.1f < 92.0f + brake_mm(C)) C.stop();
                if (C.done()) { ++legs; r = tr_; c = tc_; arrive(); return; }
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
                    m.edge[r][c][leg_dir_] = Wall;
                    const int r2 = r + kDr[leg_dir_], c2 = c + kDc[leg_dir_];
                    if (Map::inside(r2, c2)) m.edge[r2][c2][(leg_dir_ + 2) & 3] = Wall;
                    const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
                    C.move(-((x - c * kPitch) * ux + (y - r * kPitch) * uy));   // back to where the leg started
                    st = Align; t_state = t;                                       // (Align: wait, then Settle)
                }
                return;
            case Exit:
                cam_pan_ = 0.0f; cam_tilt_ = 44.0f;
                if (C.done()) { path_len_ = shortest_path_turns(m, right_, left_); st = Done; }
                return;
        }
    }

private:
    static constexpr float kPi2 = 1.5707963f;
    float start_back_mm = 180.0f;   // Red B tile centre (axle) to cell (0,0) centre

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
        if (look_mm > 320.0f) look_mm = 320.0f;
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

    void arrive() { st = Settle; t_state = t; }

    // read the four sides in maze directions, fix the position from the walls
    void sense(const Inputs &in) {
        m.visited[r][c] = true;
        const auto &w = in.walls;
        const float fwd = in.walls.front ? w.front_mm : sensing::kFar;
        const float back = in.tof->ok[sensing::B] ? in.tof->mm[sensing::B] + 70.1f : sensing::kFar;
        auto edge_of = [](float d) { return d < 180.0f ? Wall : (d > 260.0f ? Open : Unknown); };
        m.set(r, c, h, edge_of(fwd));
        m.set(r, c, (h + 1) & 3, edge_of(w.right.dist));
        m.set(r, c, (h + 3) & 3, edge_of(w.left.dist));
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
        if (fwd < 180.0f) along = kHalf - fwd;
        else if (back < 180.0f) along = back - kHalf;
        if (w.both) across = w.centre_err;
        x = cx + along * ux - across * uy;
        y = cy + along * uy + across * ux;
        th = grid_th() + (w.heading_ok ? w.heading_err : (th - grid_th()));
    }

    void decide(motion::Controller &C, const Inputs &in) {
        (void)in;
        // done exploring: every cell seen, or (PeraBots_UC) the majority can no longer change
        const bool decided = m.majority_decided();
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
        if (d < 0 && !explored) d = plan(m, r, c, h, true, tr_, tc_, &run);   // nothing reachable left: go home
        if (d < 0) {
            if (r == kExitR && c == kExitC) {          // leave north (turn first if needed)
                if (h == E || h == W) { C.turn(h == E ? 90.0f : -90.0f); h = N; st = Turn; t_state = t; return; }
                C.move(h == N ? 200.0f : -200.0f);    // onto the exit tile (backwards if facing south: no 180 spin)
                st = Exit; t_state = t;
                return;
            }
            st = Failed; return;
        }
        const int rel = (d - h + 4) & 3;
        if (rel == 1 || rel == 3) {                     // 90 deg turn on the spot, then the leg (next pass)
            if (turned) { turned = false; }
            C.turn(rel == 1 ? -90.0f : 90.0f);
            h = static_cast<Dir>(d);
            st = Turn; t_state = t;
            return;
        }
        turned = false;
        reverse = rel == 2;
        // the leg: from where the axle is to the next cell centre along the heading
        // through cells already visited the leg goes on without stopping (one move over several cells)
        if (run < 1) run = 1;
        tr_ = r + kDr[d] * run; tc_ = c + kDc[d] * run;
        leg_cells_ = run; leg_dir_ = d;
        const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
        const float along_now = (x - c * kPitch) * ux + (y - r * kPitch) * uy;
        const float dist = (reverse ? -kPitch : kPitch) * static_cast<float>(run) - along_now;
        C.move(dist);
        st = Leg; t_state = t;
    }

    // centre between the side walls and square up to them while driving (forwards or backwards)
    void steer_leg(motion::Controller &C, const Inputs &in, bool forwards) {
        const auto &w = in.walls;
        float target = C.heading_rad();                                    // keep what we have, unless...
        if (w.heading_ok) target = C.heading_rad() - w.heading_err;        // ...square to the walls
        else target = C.move_heading();
        if (w.both) {
            float e = w.centre_err;
            e = e > 30.0f ? 30.0f : (e < -30.0f ? -30.0f : e);
            target += (forwards ? -1.0f : 1.0f) * 0.004f * e;
        }
        const float dlt = target - C.move_heading();
        C.steer(dlt > 0.25f ? 0.25f : (dlt < -0.25f ? -0.25f : dlt));
    }

    Map m;
    State st = Idle;
    int r = 0, c = 0, tr_ = 0, tc_ = 0, legs = 0, right_ = 0, left_ = 0, path_len_ = -1;
    Dir h = N;
    bool reverse = false, turned = false, decided_logged_ = false;
    int leg_cells_ = 1, leg_dir_ = 0, aborts_ = 0;
    uint8_t peek_mask_ = 0;
    float cam_pan_ = 0.0f, cam_tilt_ = 40.0f;
    float x = 0, y = 0, th = kPi2, h_ref = 0, d_ref = 0, t = 0, t_state = 0;
};

}  // namespace maze
