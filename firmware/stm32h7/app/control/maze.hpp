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
#include <string>
#ifdef PB_T1_TRACE
#include <cstdio>
#endif

#include <cstdlib>
#include "adas_guard.hpp"
#include "adas_mlp.hpp"
#include "motion_ctrl.hpp"
#include "sensing.hpp"
#include "sweep_guard.hpp"
#include "maze_grid.hpp"
#ifdef PB_SIM
namespace phys { void pose_arena(double &x_mm, double &y_mm, double &hd_deg); }   // simulator truth (diagnostics only)
#endif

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
    uint8_t ban[kRows][kCols][4]{};         // recovery: times leaving (r,c) in direction d got the robot stuck

    void init() {
        for (int r = 0; r < kRows; ++r)
            for (int c = 0; c < kCols; ++c) {
                for (int d = 0; d < 4; ++d) edge[r][c][d] = Unknown;
                visited[r][c] = false;
                seen[r][c][0] = seen[r][c][1] = seen[r][c][2] = 0;
                for (int d = 0; d < 4; ++d) ban[r][c][d] = 0;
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
// exit bias: OFF by default - 8 Dec 16-run test with it (+ no reversing into unseen cells): 12/16, 369 touches, 274 s
// vs 15/16, 319, 255 s without. Offline it saved 2-4 % of driving, but the new order changed how tiles were seen.
inline float exit_bias();
#define kExitBias (exit_bias())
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
        if (u < 0 || cu >= best_cost + kExitBias * static_cast<float>(kRows + kCols)) break;
        done[u] = true;
        const int h = u & 3, cell = u >> 2, r = cell / kCols, c = cell % kCols;
        const bool goal = goal_exit ? (r == kExitR && c == kExitC) : !m.visited[r][c];
        // exploring: among the unvisited cells, the ones FAR from the exit count as nearer (kExitBias per cell of
        // distance). Pure nearest-first left side pockets near the start behind and came back for them at the end
        // (8 Dec run: 127-190 s of a 230 s maze was that walk back). The robot ends exploring near the exit instead.
        // Offline, nearest-first vs this on the arena maze and 60 random ones: 109.5 -> 107.5 and 71.5 -> 68.3 legs.
        const float score = goal_exit ? cu : cu - kExitBias * static_cast<float>(std::abs(r - kExitR) + std::abs(c - kExitC));
        if (goal && score < best_cost) {
            best = u; best_cost = score;
            continue;
        }
        if (goal) continue;
        for (int d = 0; d < 4; ++d) {
            if (m.edge[r][c][d] != Open && !(allow_unknown && m.edge[r][c][d] == Unknown)) continue;
            const int r2 = r + kDr[d], c2 = c + kDc[d];
            if (!Map::inside(r2, c2)) continue;
            // driving in direction d: forwards if d == h, backwards if opposite, else turn 90 first
            const int rel = (d - h + 4) & 3;
            const int h2 = rel == 2 ? h : d;          // reversing keeps the heading
            const float step = 1.0f + (rel == 1 || rel == 3 ? 0.5f : 0.0f) + (rel == 2 ? 0.2f : 0.0f)
                             + 6.0f * static_cast<float>(m.ban[r][c][d]);   // a move that got the robot stuck: avoid it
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
    // camera wall finder, left / centre / right of the view: 0 unknown, 1 wall at cam_wall_mm (from the axle), 2 clear
    float   cam_wall_mm[3] = {0.0f, 0.0f, 0.0f};
    uint8_t cam_wall_st[3] = {0, 0, 0};
};

// How far off the cell centre the robot may spin: the half-cell (119 mm to a wall face) minus the spin radius, less
// 8 mm for the wall-reading noise. Design 4: 119 - 94.9 - 8 = 16 mm (the fixed 25 / 20-30 mm suited Design 3 less
// badly and let Design 4 brush walls in spins). Never below 10 mm (the ToF can't centre finer than that).
// Rear ToF to the axle (the back reading + this = axle to the wall behind). Was a literal 70.1 (Design 2's sensor):
// on Design 4 the sensor is 85.6 mm behind the axle, so every back distance read 15.5 mm short (8 Dec review).
// TinyML ADAS assist (tools/tinyml/train_adas_mlp.py -> adas_mlp.hpp). Bounded: the collision risk only LOWERS the leg
// speed (to 65 % at most), the residual steer (+-4 deg) only acts in open cells with no wall / doorway reference.
// PB_ADAS_MLP=0 turns it off (simulator: SIM_ADAS_MLP=0 for A/B tests).
#ifndef PB_ADAS_MLP
#define PB_ADAS_MLP 1
#endif
inline constexpr float kBackAxle = robot::kAxleX - robot::kTof[sensing::B].x;
// Safety checks behind the robot (reverse braking, room for pulls / dog-legs / backing out) keep the margin they were
// tuned with: 15.5 mm less room than the true geometry. Using the true offset there too made the maze worse in a
// 16-run test (11/16 correct vs 13/16, 4 give-ups) - the old value had worked as a built-in safety margin.
inline constexpr float kBackSafe = kBackAxle - 15.5f;
// Tunable maze parameters (8 Dec grid search, sim/train/tune_maze.py). The defaults are the firmware's values; the
// simulator can override them with SIM_MAZE_PARAMS="key=value,key=value" (never on the robot).
// Defaults = the hand-tuned set. The 8 Dec search winner (leg_steer_max 0.35, centre_gain 0.003, guard_gain 0, mlp 0) lost the
// 9 Dec Modal A/B, 32 maze runs each: 22/32 correct, 1040 touches vs 27/32, 666 with these.
struct Tune {
    float leg_steer_max = 0.25f;    // rad: leg heading target at most this far from the leg's heading (0.105 tested 8 Dec: worse)
    float spin_margin   = 8.0f;     // mm: kept clear of the walls when deciding "centred enough to spin"
    float square_big    = 3.2f;     // rad: square-ups at least this big are stepped when off-centre (3.2 = off; 0.175 tested: no gain)
    float square_step   = 0.26f;    // rad: the step size of an off-centre square-up
    float watch_s       = 6.0f;     // s: no progress this long -> recovery ladder
    float centre_gain   = 0.004f;   // rad/mm: steering toward the corridor centre on a leg
    float centre_cap    = 30.0f;    // mm: centre error used at most
    float guard_gain    = 0.0045f; // rad/mm: ADAS lane-keep repulsion from close posts
    float mlp           = 1.0f;     // 1 = TinyML assist on
    float sweep         = 0.0f;     // 1 = predictive swept-outline guard on maze motions (sweep_guard.hpp); OFF: 8 Dec 16-run A/B guard on 11/16 654 touches vs off 15/16 319
    float sweep_margin  = 5.0f;     // mm: predicted gap kept to every known wall, on top of the pose uncertainty
    float arm_margin    = 0.0f;     // mm: gap kept between the arm / jaws and what the 3 front ToF see (0 = off)
    float exit_bias     = 0.0f;     // legs per cell: explore cells far from the exit first (0 = nearest first)
    float no_rev_unseen = 0.0f;     // 1 = never reverse into a cell not yet seen (turn to face it)
    float reloc         = 0.0f;     // 1 = map-vs-sensor check (re-localize / avoid the move). OFF: 8 Dec 16 runs with it
                                    //     (+ camera vote): 11/16, 1215 touches, 335 triggers vs 15/16, 319 without
    float sq_flip       = 1.0f;     // guard rail 1: a square-up that stalled (< 1/3 done) is not repeated: square to the
                                    //     neighbouring grid heading the other way instead (9 Dec: 72 % of touches were
                                    //     the same stalled square-up re-sent 10-30 times against a wall post).
                                    //     KEPT: 9 Dec Modal 32+32 same seeds: loop touches 170 -> 5, all touches
                                    //     857 -> 459, correct 25/32 both
    float grid_reloc    = 0.0f;     // guard rail 2d: stopped twice where the map says open -> match the 8 ToF against the
                                    //     robot's own occupancy grid over +-500 mm / +-6 deg, move the pose if one fit is
                                    //     clearly best (the old check tried whole cells only; the viewer showed the robot
                                    //     250-500 mm off at those moments)
    float snap_gain     = 0.5f;     // guard rail W: share of the wall-angle correction applied per sense (1 = replace, the
                                    //     old behaviour). 9 Dec Modal, maze 40+40 (seeds 1-40 / fresh 41-80): correct
                                    //     35 -> 38 / 35 -> 39, touches 1136 -> 141 / 601 -> 117, lost runs 9 -> 1 / 5 -> 1;
                                    //     full missions (41-80): clean 10 -> 20, placed 24 -> 32, touches 1250 -> 322
    float snap_gate     = 0.0f;     // guard rail H: deg a wall-angle snap may move the heading away from the gyro (0 = no
                                    //     limit, the old behaviour). OFF: 9 Dec Modal 64 runs it never fired - the
                                    //     exit heading error is not one big snap
    float kept_ban      = 0.0f;     // guard rail 2: a leg stopped at once by a wall where the map says "proven open",
                                    //     twice at the same cell + direction -> the planner avoids that move (ban; map
                                    //     kept). OFF: 9 Dec Modal 32+32: fired 720x but restarts only 1001 -> 870 - the
                                    //     edges are truly open: the robot is a cell off, the ban only moves the loop
    float kept_recentre = 0.0f;     // guard rail 2c (OFF until its A/B: pose fix alone 9 Dec 26/32 805 vs 26/32 664; + side-step untested): same trigger; if the map has a wall on one side and that side's 90 + 70
                                    //     deg sensors agree on 110-240 mm, take the sideways position from them (centring
                                    //     drops side readings > 70 mm off as 'a post'). 9 Dec offline, 71 such stops in 8
                                    //     Mac batches: ~20 were the robot 90-124 mm sideways, believing it was centred
};
inline Tune load_tune() {
    Tune p;
#ifdef PB_SIM
    if (const char *e = std::getenv("SIM_MAZE_PARAMS")) {
        char key[24]; float v; const char *q = e; int n = 0;
        while (std::sscanf(q, " %23[^=]=%f%n", key, &v, &n) == 2) {
            const std::string k(key);
            if (k == "leg_steer_max") p.leg_steer_max = v; else if (k == "spin_margin") p.spin_margin = v;
            else if (k == "square_big") p.square_big = v; else if (k == "square_step") p.square_step = v;
            else if (k == "watch_s") p.watch_s = v; else if (k == "centre_gain") p.centre_gain = v;
            else if (k == "centre_cap") p.centre_cap = v; else if (k == "guard_gain") p.guard_gain = v;
            else if (k == "mlp") p.mlp = v; else if (k == "sweep") p.sweep = v;
            else if (k == "sweep_margin") p.sweep_margin = v; else if (k == "arm_margin") p.arm_margin = v;
            else if (k == "exit_bias") p.exit_bias = v; else if (k == "no_rev_unseen") p.no_rev_unseen = v;
            else if (k == "reloc") p.reloc = v; else if (k == "sq_flip") p.sq_flip = v;
            else if (k == "kept_ban") p.kept_ban = v; else if (k == "kept_recentre") p.kept_recentre = v;
            else if (k == "snap_gate") p.snap_gate = v; else if (k == "snap_gain") p.snap_gain = v;
            else if (k == "grid_reloc") p.grid_reloc = v;
            q += n; if (*q == ',') ++q; else break;
        }
        std::fprintf(stderr, "[tune] leg_steer_max %.3f spin_margin %.1f square_big %.3f square_step %.3f watch_s %.1f centre_gain %.4f centre_cap %.0f guard_gain %.4f mlp %.0f sweep %.0f sweep_margin %.1f\n",
                     p.leg_steer_max, p.spin_margin, p.square_big, p.square_step, p.watch_s, p.centre_gain, p.centre_cap, p.guard_gain, p.mlp,
                     p.sweep, p.sweep_margin);
    }
#endif
    return p;
}
inline const Tune &tune() { static const Tune p = load_tune(); return p; }
inline float exit_bias() { return tune().exit_bias; }
inline float spin_tol() { const float v = 119.0f - robot::kSpinRadiusMm - tune().spin_margin; return v < 10.0f ? 10.0f : v; }
#define kSpinTol (spin_tol())
inline bool adas_mlp_on() {
#if PB_ADAS_MLP
#ifdef PB_SIM
    static const bool on = !(std::getenv("SIM_ADAS_MLP") && std::getenv("SIM_ADAS_MLP")[0] == '0');
    return on && tune().mlp > 0.5f;
#else
    return tune().mlp > 0.5f;   // the robot follows the same default as the simulator (was always on)
#endif
#else
    return false;
#endif
}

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
        grid_.clear(); grid_t_ = -1.0f; rv_t_ = -1.0f; conflicts_ = 0; cf_r_ = cf_c_ = -1;
        decided_logged_ = false; aborts_ = 0; leg_cells_ = 1;
        weak_r_ = weak_c_ = weak_d_ = -1; norev_r_ = norev_c_ = -1; turn_backing_ = false; turn_rest_deg_ = 0.0f;   // per run
        pw_t_ = 0.0f; pw_r_ = pw_c_ = -1; blk_level_ = 0; last_d_ = -1;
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
    // a saved map from an earlier attempt (app_main kati_mem): call right after start(). Explored cells, walls, tile
    // sightings and banned moves carry over, so a restarted maze goes on from what it knew (or straight to the exit)
    void preload(const Map &saved) { m = saved; }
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
        const float th_before = th;
        odometry(C);
        // the occupancy grid: every fresh ToF frame (~30 Hz), not while spinning fast (the beams would smear)
        if (in.tof && st != Idle && st != Done && st != Failed && t - grid_t_ >= 0.033f &&
            std::fabs(th - th_before) < 0.5f * motion::kDt) {   // < 0.5 rad/s: a heading error smears walls into fans
            grid_t_ = t;
            grid_.insert_all(*in.tof, x, y, th);
        }
#ifdef PB_T1_TRACE
        // the robot's view, for the 3D viewer: its own pose and its 8 readings, 10 times a second (sim ms clock)
        if (in.tof && st != Idle && t - rv_t_ >= 0.1f) {
            rv_t_ = t;
            std::fprintf(stderr, "[rv] %lu %d %d %.3f %d %d", static_cast<unsigned long>(ms), static_cast<int>(x), static_cast<int>(y), th, r, c);
            for (int i = 0; i < 8; ++i) std::fprintf(stderr, " %d", in.tof->ok[i] ? static_cast<int>(in.tof->mm[i]) : -1);
            std::fprintf(stderr, "\n");
        }
#endif
#ifdef PB_SIM
        // SIM_MAZE_SLIP=<s>: at <s> s into the maze, in Settle, the robot's idea of its cell jumps one cell east (or west
        // at the east edge) - the 8 Dec failure (a leg miscounted), made on purpose to test the re-localization
        {
            static const float slip_t = std::getenv("SIM_MAZE_SLIP") ? static_cast<float>(std::atof(std::getenv("SIM_MAZE_SLIP"))) : -1.0f;
            if (slip_t > 0.0f && !slipped_ && t >= slip_t && st == Settle) {
                slipped_ = true;
                const int dc = c + 1 < kCols ? 1 : -1;
                std::fprintf(stderr, "[maze] t %.2f SIM SLIP: believed cell (%d,%d) -> (%d,%d) (the robot does not move)\n", t, r, c, r, c + dc);
                c += dc; x += dc * kPitch;
            }
        }
        if (t - grid_dump_t_ >= 5.0f || ((st == Done || st == Failed) && grid_dump_t_ < t - 0.5f)) { grid_dump_t_ = t; grid_.dump("maze_grid.bin"); }
#endif
        file_tile(in);
        if (progress_watch(C, in)) return;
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
                // square up to the walls: > 2.5 deg off, at most twice per cell (side walls, or flat front wall in open cells)
                {
                    bool h_ok = in.walls.heading_ok && std::fabs(in.walls.heading_err) < 0.14f;
                    float h_err = in.walls.heading_err;
                    if (!h_ok && in.tof) h_err = adas::front_wall_heading(*in.tof, h_ok);
                    bool safe = true;
                    if (h_ok && std::fabs(h_err) > 0.044f && aligns_ < 2 && sweep_on()) {
                        // would this small spin swing a corner into a wall? then skip it: the leg steers it out
                        sweep::Seg S[sweep::kMaxSegs];
                        const int n = walls_now(S);
                        const float now = sweep::clearance(S, n, x, y, th);
                        const sweep::Pred p = sweep::predict_turn(S, n, x, y, th, -h_err);
                        if (!sweep_ok(p, now)) { sweep_log("wall square-up", p, now, "skipped"); aligns_ = 2; safe = false; }
                    }
                    if (safe && h_ok && std::fabs(h_err) > 0.044f && aligns_ < 2) {
                        ++aligns_;
                        C.turn(-h_err * 57.2958f);
                        st = Align; t_state = t;
                        return;
                    }
                }
                // Before moving: peek +-90 deg into any open left/right side corridor whose tile color is still unseen!
                if (enable_side_peek && start_side_peek()) return;
                decide(C, in);
                return;
            case Peek: {
                // Hold panned +-90 deg at tilt=38 deg (~220 mm reach = center of adjacent 250 mm cell!) until the pan has
                // been on target for 0.15 s (+90 -> -90 takes ~0.5 s: a fixed 0.28 s left the right peek at -11 deg and
                // filed nothing - 8 Dec review); at most 1.2 s
                if (!in.cam_settled) peek_settle_t_ = t;
                if (t - t_state < 1.2f && (t - t_state < 0.28f || !in.cam_settled || t - peek_settle_t_ < 0.15f)) return;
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
                if (!C.done() && tune().arm_margin > 0.0f && !turn_backing_) {
                    int side = 0;
                    const float g = arm_gap(in, side);
                    if (g < 0.4f * tune().arm_margin) {
#ifdef PB_T1_TRACE
                        std::fprintf(stderr, "[arm] t %.2f turn: %s %.0f mm from the jaws: stop the turn\n", t, side > 0 ? "left" : "right", g);
#endif
                        C.stop();
                    }
                }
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
                        float bo = -30.0f;
                        if (sweep_on()) {   // back off where the outline has room (rear corner vs jaws), checked with the rest turn
                            sweep::Seg S[sweep::kMaxSegs];
                            const int n = walls_now(S);
                            const float now = sweep::clearance(S, n, x, y, th);
                            float best = -1e9f;
                            for (float cand : {-30.0f, 30.0f, -15.0f, 15.0f, 0.0f}) {
                                sweep::Pred q = sweep::predict_move(S, n, x, y, th, cand);
                                q = sweep::worse(q, sweep::predict_turn(S, n, x + cand * std::cos(th), y + cand * std::sin(th), th, -e));
                                if (sweep_ok(q, now)) { bo = cand; best = q.min_clear; break; }
                                if (q.min_clear > best) { best = q.min_clear; bo = cand; }
                            }
                            char buf[40]; std::snprintf(buf, sizeof buf, "turn-rest back-off %.0f mm", bo);
                            sweep::Pred q; q.min_clear = best; sweep_log("turn short", q, now, buf);
                        }
                        if (std::fabs(bo) > 1.0f) C.move(bo); else C.turn(0.0f);
                        turn_backing_ = true; turn_rest_deg_ = -e * 57.2958f; t_state = t;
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
                if (!braked_ && reverse && in.tof->ok[sensing::B] && in.tof->mm[sensing::B] + kBackSafe < 92.0f + brake_mm(C)) { C.stop(); braked_ = true; }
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
                        // guard rail 2: the map says this way is open (crossed before) but the robot is stopped by
                        // something right ahead, again: don't restart the same leg - make the planner try another way
                        if (already_crossed && n == 0 && std::fabs(moved) < 40.0f) {
                            if (kept_r_ == rw && kept_c_ == cw && kept_d_ == sd) {
                                if (tune().kept_ban > 0.5f && m.ban[rw][cw][sd] < 3) {
                                    ++m.ban[rw][cw][sd];
#ifdef PB_T1_TRACE
                                    std::fprintf(stderr, "[maze] t %.2f (%d,%d) dir %d: stopped again where the map says open - avoid that move (ban %d)\n",
                                                 t, rw, cw, sd, m.ban[rw][cw][sd]);
#endif
                                }
                                if (tune().grid_reloc > 0.5f && in.tof && grid_reloc(*in.tof)) { /* pose moved: re-plan */ }
                                else if (tune().kept_recentre > 0.5f && !reverse && in.tof) kept_recentre(in);
                            }
                            kept_r_ = rw; kept_c_ = cw; kept_d_ = sd;
                        }
#ifdef PB_T1_TRACE
                        std::fprintf(stderr, "[maze] t %.2f leg stopped after %d of %d cells (moved %.0f mm): %s\n",
                                     t, n, leg_cells_, moved, already_crossed ? "proven open (kept)" : "wall filed");
#endif
                    }
                    r += kDr[sd] * n; c += kDc[sd] * n;
                    if (n > 0) { aborts_ = 0; norev_r_ = norev_c_ = -1; }   // progress: the give-up count is per stuck stretch, not per run (it gave up
                                              // a whole maze after 7 aborts spread over 4 minutes)
                    ++legs;
                    if (sidestep_) {                        // guard rail 2c: side-step back to the corridor centre
                        sidestep_ = false;
#ifdef PB_T1_TRACE
                        std::fprintf(stderr, "[maze] t %.2f at (%d,%d) side-step %.0f mm (turn %.0f, drive, turn back)\n", t, r, c, center_d_, center_phi_);
#endif
                        C.turn(center_phi_); center_phase_ = 0; st = Center; t_state = t;
                        return;
                    }
                    if (n > 0) arrive(); else { st = Settle; t_state = t; }   // no new cell: keep the per-cell retry caps
                    return;                                                  // (resetting them let a jammed robot retry for 90 s)
                }
                // stuck (wheels driven, not turning) or far too long: back to the cell it left, call that way blocked
                // and plan again (PeraBots_UC recover_from_aborted_leg + loop guard; it used to give up: Failed)
                if (C.stall.stuck || t - t_state > 4.0f + 2.0f * static_cast<float>(leg_cells_)) {
                    const bool was_stall = C.stall.stuck;
                    C.stall.t = 0.0f; C.stall.stuck = false;
                    (void)was_stall;
                    // a stalled leg: avoid that move from here on (planner penalty), and never give up while the planner
                    // still has a route - stopping ends the attempt anyway (15 s rule). It used to stop after 7 aborts.
                    if (leg_dir_ >= 0 && m.ban[r][c][leg_dir_] < 3) ++m.ban[r][c][leg_dir_];
                    if (++aborts_ > 6) aborts_ = 0;
#ifdef PB_T1_TRACE
                    std::fprintf(stderr, "[maze] t %.2f leg (%d,%d)->(%d,%d) aborted (%s): back to the cell, way marked blocked\n",
                                 t, r, c, tr_, tc_, was_stall ? "stall" : "timeout");
#endif
                    // Only stamp Wall if a sensor actually sees a wall ahead (or the neighbor was never visited).
                    // If the corridor ahead is proven open (> 240 mm) and/or already visited, this was a corner clip
                    // from lateral drift — back up and re-align WITHOUT corrupting the map with a phantom wall!
                    const int r2 = r + kDr[leg_dir_], c2 = c + kDc[leg_dir_];
                    const float way_mm = reverse
                        ? (in.tof->ok[sensing::B] ? in.tof->mm[sensing::B] + kBackSafe : sensing::kFar)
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
    // guard rail 2c: stopped twice by something right ahead where the map says open. Most often (offline, 9 Dec) the robot
    // was 90-124 mm sideways - half into the side opening - while it believed it was centred: the one side wall it saw
    // read 160-200 mm instead of ~66, and centring drops readings that far off as 'a post'. Here, with the map saying
    // that side IS a wall and the side + 70 deg sensors agreeing, the reading is believed: the pose moves sideways and
    // the usual off-centre handling (doorpost dog-leg, re-centring) takes it from there.
    void kept_recentre(const Inputs &in) {
        const auto &tf = *in.tof;
        const float off = std::fabs(robot::kTof[sensing::R].y);       // side sensor to the centre line, ~53 mm
        float best = 0.0f; bool found = false;
        for (int side = 0; side < 2; ++side) {                      // 0 right, 1 left
            const int d = side == 0 ? (h + 1) & 3 : (h + 3) & 3;
            const int s90 = side == 0 ? sensing::R : sensing::L, s70 = side == 0 ? sensing::FR70 : sensing::FL70;
            const int o90 = side == 0 ? sensing::L : sensing::R;
            if (m.edge[r][c][d] != Wall || !tf.ok[s90] || !tf.ok[s70]) continue;
            const float a = tf.mm[s90], b = tf.mm[s70];
            if (a < 110.0f || a > 240.0f || std::fabs(a - b) > 40.0f) continue;
            if (tf.ok[o90] && tf.mm[o90] < 150.0f) continue;             // a wall close on the other side too: not this case
            const float e = a + off - kHalf;                              // how far from the centre, away from that wall
            const float across_new = side == 0 ? e : -e;                  // + = left of the heading
            if (found) return;                                            // both sides qualify: ambiguous, leave it
            best = across_new; found = true;
        }
        if (!found) return;
        const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
        const float along  =  (x - c * kPitch) * ux + (y - r * kPitch) * uy;
        const float across = -(x - c * kPitch) * uy + (y - r * kPitch) * ux;
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[maze] t %.2f (%d,%d) stopped again where the map says open: side wall says %.0f mm off-centre (thought %.0f) - re-centre\n",
                     t, r, c, best, across);
#endif
        x = c * kPitch + along * ux - best * uy;
        y = r * kPitch + along * uy + best * ux;
        ++recentres_;
        // and step back into the corridor: the usual doorpost dog-leg is capped at 2 per cell and ~36 mm sideways
        // (9 Dec Modal: the pose fix alone fired 76x and the restarts went on) - turn 90 toward the centre, drive the
        // offset (the jaws end ~35 mm off that wall), turn back
        if (std::fabs(best) > 40.0f) {
            center_phi_ = best > 0.0f ? -90.0f : 90.0f;
            center_sign_ = 1.0f;
            center_d_ = std::fmin(140.0f, std::fabs(best));
            sidestep_ = true;
        }
    }
    int recentres_ = 0;
    bool sidestep_ = false;
    // guard rail 2d: re-localize against the grid (coarse 50 mm / 3 deg over +-500 mm, +-6 deg; then 5 mm around the best)
    bool grid_reloc(const sensing::TofFilter &tof) {
        int used = 0;
        const float now = grid_.mismatch(tof, x, y, th, used);
        if (used < 5) return false;
        float best = 1e9f, bx = x, by = y, bth = th;
        float second = 1e9f;   // best score at least 100 mm from the best
        struct C { float e, x, y; };
        C top[6]; int nt = 0;
        for (int k = -2; k <= 2; ++k) {
            const float tt = th + static_cast<float>(k) * 0.0524f;
            for (float dx = -500.0f; dx <= 500.0f; dx += 50.0f)
                for (float dy = -500.0f; dy <= 500.0f; dy += 50.0f) {
                    int u = 0;
                    const float e = grid_.mismatch(tof, x + dx, y + dy, tt, u);
                    if (u < 5) continue;
                    if (e < best) {
                        if (std::hypot(x + dx - bx, y + dy - by) > 100.0f) second = std::fmin(second, best);
                        best = e; bx = x + dx; by = y + dy; bth = tt;
                    } else if (std::hypot(x + dx - bx, y + dy - by) > 100.0f && e < second) second = e;
                }
        }
        (void)top; (void)nt;
        // fine search around the best
        const float cx0 = bx, cy0 = by, ct0 = bth;
        for (float dt = -0.035f; dt <= 0.036f; dt += 0.0175f)
            for (float dx = -25.0f; dx <= 25.0f; dx += 5.0f)
                for (float dy = -25.0f; dy <= 25.0f; dy += 5.0f) {
                    int u = 0;
                    const float e = grid_.mismatch(tof, cx0 + dx, cy0 + dy, ct0 + dt, u);
                    if (u >= 5 && e < best) { best = e; bx = cx0 + dx; by = cy0 + dy; bth = ct0 + dt; }
                }
        const bool ok = best < 20.0f && best < 0.6f * now && second > 1.3f * best;
#if defined(PB_SIM) && defined(PB_T1_TRACE)
        double tx, ty, thd; phys::pose_arena(tx, ty, thd);
        std::fprintf(stderr, "[maze] t %.2f grid re-localize at (%d,%d): now %.0f mm best %.0f second %.0f -> %s (%.0f,%.0f,%.0f) from (%.0f,%.0f,%.0f) | true body (%.0f,%.0f,%.0f)\n",
                     t, r, c, now, best, second, ok ? "MOVED to" : "kept, best", bx, by, bth * 57.3f, x, y, th * 57.3f, tx - 220.0, ty - 1455.0, thd);
#elif defined(PB_T1_TRACE)
        std::fprintf(stderr, "[maze] t %.2f grid re-localize at (%d,%d): now %.0f mm best %.0f second %.0f -> %s\n", t, r, c, now, best, second, ok ? "MOVED" : "kept");
#endif
        if (!ok) return false;
        x = bx; y = by; th = bth;
        const int nr = static_cast<int>(std::lround(y / kPitch)), nc = static_cast<int>(std::lround(x / kPitch));
        if (Map::inside(nr, nc)) { r = nr; c = nc; }
        return true;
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
        sigma_ = std::fmin(25.0f, sigma_ + 0.03f * std::fabs(dd) + 2.5f * std::fabs(dh));   // dead reckoning drifts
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
            st = Peek; t_state = t; peek_settle_t_ = t;
            return true;
        }
        if (peek_mask_ & 2U) {
            peek_mask_ &= ~2U;
            cam_pan_ = -90.0f; cam_tilt_ = 38.0f;
            st = Peek; t_state = t; peek_settle_t_ = t;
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

    // Driver-like progress watch (rulebook 5.6: 15 s without meaningful progress ends the attempt). Progress = a new
    // cell, or a real turn (gyro heading changed > 55 deg). Without progress for 6 s: a recovery ladder, each step a few
    // seconds - 1) back out up to 100 mm the way it came and re-sense; 2) reverse a whole cell into the open cell
    // behind and ban the move that failed; 3+) ban again and back out. One run sat 90 s jammed at a cell before this.
    bool progress_watch(motion::Controller &C, const Inputs &in) {
        if (st == Idle || st == Done || st == Failed || st == Enter || st == Exit) { pw_t_ = t; pw_r_ = r; pw_c_ = c; pw_th_ = th; return false; }
        if (r != pw_r_ || c != pw_c_ || std::fabs(th - pw_th_) > 0.96f) {
            if (r != pw_r_ || c != pw_c_) blk_level_ = 0;
            pw_r_ = r; pw_c_ = c; pw_th_ = th; pw_t_ = t;
            return false;
        }
        if (t - pw_t_ < tune().watch_s) return false;
        ++blk_level_;
        pw_t_ = t; pw_th_ = th;
        if (last_d_ >= 0 && blk_level_ >= 2 && m.ban[r][c][last_d_] < 3) ++m.ban[r][c][last_d_];
        C.stop();
        const int back_d = (h + 2) & 3;
        const float back_room = in.tof && in.tof->ok[sensing::B] ? in.tof->mm[sensing::B] + kBackSafe - 92.0f : 200.0f;
        const float front_room = in.walls.front ? in.walls.front_mm - 110.0f : 200.0f;
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[maze] t %.2f no progress for 6 s at (%d,%d): recovery level %d (back room %.0f, front room %.0f)\n",
                     t, r, c, blk_level_, back_room, front_room);
#endif
        if (blk_level_ == 2 && m.edge[r][c][back_d] == Open && Map::inside(r + kDr[back_d], c + kDc[back_d]) && back_room > kPitch - 40.0f) {
            // reverse into the open cell behind (known free) as a normal 1-cell reverse leg
            const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
            const float along_now = (x - c * kPitch) * ux + (y - r * kPitch) * uy;
            reverse = true; leg_cells_ = 1; leg_dir_ = back_d;
            tr_ = r + kDr[back_d]; tc_ = c + kDc[back_d];
            C.move(-kPitch - along_now);
            braked_ = false; leg_x0_ = c * kPitch; leg_y0_ = r * kPitch;
            st = Leg; t_state = t;
            return true;
        }
        // back out (or forward if the back is blocked), at most 100 mm, then re-sense / square up / re-centre
        float mv = back_room > 25.0f ? -std::fmin(100.0f, back_room) : (front_room > 25.0f ? std::fmin(100.0f, front_room) : 0.0f);
        aligns_ = 0; centers_ = 0; doglegs_ = 0; grid_fixes_ = 0; turn_retries_ = 0;
        if (std::fabs(mv) > 1.0f) C.move(mv);
        st = Align; t_state = t;
        return true;
    }
    float pw_t_ = 0.0f, pw_th_ = 0.0f;
    int pw_r_ = -1, pw_c_ = -1, blk_level_ = 0, last_d_ = -1;

    void arrive() { st = Settle; t_state = t; aligns_ = 0; centers_ = 0; doglegs_ = 0; turn_retries_ = 0; grid_fixes_ = 0; squared_backed_ = false; shifts_ = 0; sq_flips_ = 0; sq_cmd_ = 0.0f; }

    // ---- predictive swept-outline guard (sweep_guard.hpp) --------------------------------------------------------
    // "If I make this motion from where I am, which part of me comes how close to which wall I know?" The whole outline
    // (body, rear corners, wheels, jaws) is swept through the motion against the walls of the 3x3 cells around (r, c);
    // Unknown edges count as walls. Margin = sweep_margin + sigma_ (how sure the pose is: 3 mm right after a sense
    // with front/back AND side fixes, growing with distance and turning since).
    bool sweep_on() const { return tune().sweep > 0.5f; }
    float sweep_margin() const { return tune().sweep_margin + sigma_; }
    int walls_now(sweep::Seg *s, int skip_dir = -1) const {
        return sweep::local_walls<Map, kRows, kCols>(m, r, c, skip_dir, kPitch, x, y, sweep::reach() + 60.0f, s);
    }
    // a motion is acceptable if it keeps the margin, or (already closer than that) never gets closer than now
    bool sweep_ok(const sweep::Pred &p, float now) const { return p.min_clear >= std::fmin(sweep_margin(), now - 1.0f); }
    void sweep_log(const char *kind, const sweep::Pred &p, float now, const char *action) const {
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[sweep] t %.2f at (%d,%d) %s: now %.1f pred %.1f mm (%s, at %.0f) margin %.1f -> %s\n", t, r, c, kind, now,
                     p.min_clear, sweep::part_name(p.part), p.part >= 0 ? p.at : 0.0f, sweep_margin(), action);
#else
        (void)kind; (void)p; (void)now; (void)action;
#endif
    }
    // dog-leg (turn phi, move sgn*d, turn back, undo the along shift) then `then_dth` (a spin after it, 0 = none)
    sweep::Pred predict_dogleg_full(const sweep::Seg *S, int n, float phi_deg, float sgn, float d, float then_dth) const {
        const float phi = phi_deg * 0.0174533f;
        sweep::Pred p = sweep::predict_turn(S, n, x, y, th, phi);
        p = sweep::worse(p, sweep::predict_move(S, n, x, y, th + phi, sgn * d));
        float qx = x + sgn * d * std::cos(th + phi), qy = y + sgn * d * std::sin(th + phi);
        p = sweep::worse(p, sweep::predict_turn(S, n, qx, qy, th + phi, -phi));
        const float back = -sgn * d * std::cos(phi);
        p = sweep::worse(p, sweep::predict_move(S, n, qx, qy, th, back));
        qx += back * std::cos(th); qy += back * std::sin(th);
        if (then_dth != 0.0f) p = sweep::worse(p, sweep::predict_turn(S, n, qx, qy, th, then_dth));
        return p;
    }
    // Make a spin / square-up of dth (rad) from here safe. Returns: 0 = safe as it is, 1 = a straight along-shift was
    // started (re-sense, then decide again), 2 = a dog-leg was started, -1 = nothing found (caller decides).
    // room_f / room_b: free travel ahead / behind (mm) by the ToF.
    int make_spin_safe(motion::Controller &C, float dth, float room_f, float room_b, bool allow_dogleg, const char *kind) {
        if (!sweep_on()) return 0;
        sweep::Seg S[sweep::kMaxSegs];
        const int n = walls_now(S);
        const float now = sweep::clearance(S, n, x, y, th);
        const sweep::Pred p0 = sweep::predict_turn(S, n, x, y, th, dth);
        if (sweep_ok(p0, now)) return 0;
        // the least bad plan seen, used when nothing keeps the margin but something is clearly better than the bare spin
        float lb_clear = p0.min_clear + 3.0f; int lb_kind = 0; float lb_a = 0, lb_phi = 0, lb_d = 0; int lb_sg = 1;
        // 1) a straight shift along the heading first (smallest that works), then the spin
        if (shifts_ < 2) {
            for (int k = 1; k <= 12; ++k)
                for (int sg = -1; sg <= 1; sg += 2) {
                    const float a = sg * 5.0f * k;
                    if ((a > 0.0f && a > room_f) || (a < 0.0f && -a > room_b)) continue;
                    sweep::Pred p = sweep::predict_move(S, n, x, y, th, a);
                    p = sweep::worse(p, sweep::predict_turn(S, n, x + a * std::cos(th), y + a * std::sin(th), th, dth));
                    if (!sweep_ok(p, now)) { if (p.min_clear > lb_clear) { lb_clear = p.min_clear; lb_kind = 1; lb_a = a; } continue; }
                    ++shifts_;
                    char buf[48]; std::snprintf(buf, sizeof buf, "shift %.0f mm first (pred %.1f)", a, p.min_clear);
                    sweep_log(kind, p0, now, buf);
                    C.move(a); st = Align; t_state = t;
                    return 1;
                }
        }
        // 2) a dog-leg (forward or reverse, 15-35 deg) that moves the axle across, then the spin
        if (allow_dogleg && doglegs_ < 2) {
            const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
            const float across = -(x - c * kPitch) * uy + (y - r * kPitch) * ux;
            static constexpr float kPhis[3] = {25.0f, 15.0f, 35.0f};
            for (float want : {std::fabs(across), std::fabs(across) * 0.6f})
                for (float phm : kPhis)
                    for (int sg = 1; sg >= -1; sg -= 2) {
                        const float d = std::fmin(90.0f, want / std::sin(phm * 0.0174533f));
                        if (d < 8.0f) continue;
                        if ((sg > 0 && d > room_f) || (sg < 0 && d > room_b)) continue;
                        const float phi = (across > 0.0f ? -phm : phm) * static_cast<float>(sg);
                        const sweep::Pred p = predict_dogleg_full(S, n, phi, static_cast<float>(sg), d, dth);
                        if (!sweep_ok(p, now)) {
                            if (p.min_clear > lb_clear) { lb_clear = p.min_clear; lb_kind = 2; lb_phi = phi; lb_d = d; lb_sg = sg; }
                            continue;
                        }
                        ++doglegs_;
                        center_sign_ = static_cast<float>(sg); center_phi_ = phi; center_d_ = d;
                        char buf[64]; std::snprintf(buf, sizeof buf, "dog-leg %s %.0f deg %.0f mm first (pred %.1f)", sg > 0 ? "fwd" : "rev", phi, d, p.min_clear);
                        sweep_log(kind, p0, now, buf);
                        C.turn(center_phi_); center_phase_ = 0; st = Center; t_state = t;
                        return 2;
                    }
        }
        if (lb_kind == 1) {
            ++shifts_;
            char buf[48]; std::snprintf(buf, sizeof buf, "least bad: shift %.0f mm (pred %.1f)", lb_a, lb_clear);
            sweep_log(kind, p0, now, buf);
            C.move(lb_a); st = Align; t_state = t;
            return 1;
        }
        if (lb_kind == 2) {
            ++doglegs_;
            center_sign_ = static_cast<float>(lb_sg); center_phi_ = lb_phi; center_d_ = lb_d;
            char buf[64]; std::snprintf(buf, sizeof buf, "least bad: dog-leg %.0f deg %.0f mm (pred %.1f)", lb_phi, lb_d, lb_clear);
            sweep_log(kind, p0, now, buf);
            C.turn(center_phi_); center_phase_ = 0; st = Center; t_state = t;
            return 2;
        }
        sweep_log(kind, p0, now, "no safe plan");
        return -1;
    }
    // start the dog-leg set up in center_*: only if its swept outline (and the spin after it, then_dth != 0) is safe
    bool start_dogleg(motion::Controller &C, const char *kind, float then_dth) {
        if (sweep_on()) {
            sweep::Seg S[sweep::kMaxSegs];
            const int n = walls_now(S);
            const float now = sweep::clearance(S, n, x, y, th);
            sweep::Pred p = predict_dogleg_full(S, n, center_phi_, center_sign_, center_d_, then_dth);
            if (then_dth != 0.0f && !sweep_ok(p, now))   // the spin after it may still be fixed later: judge the leg alone
                p = predict_dogleg_full(S, n, center_phi_, center_sign_, center_d_, 0.0f);
            // the dog-leg IS the way off a wall: any turn near one brings a corner closer for a moment, so it is only
            // vetoed for a predicted real overlap (16-run A/B 8 Dec: vetoing at the margin skipped 89 re-centrings,
            // the robot stayed off-centre and touched twice as much on the legs)
            if (p.min_clear < -2.0f && p.min_clear < now - 1.0f) { sweep_log(kind, p, now, "skipped"); return false; }
        }
        C.turn(center_phi_); center_phase_ = 0; st = Center; t_state = t;
        return true;
    }
    // Arm safety envelope: the 3 front ToF (front, 45 left, 45 right) sit ~55 mm BEHIND the jaw tips, so a raw
    // reading says little about the arm. Each hit is put in the robot frame and measured against the arm / jaw box
    // (robot::kOutline[2], axle frame): the gap between what is seen and the arm itself. side: +1 = left, -1 = right.
    float arm_gap(const Inputs &in, int &side) const {
        float best = 1e9f;
        side = 0;
        if (!in.tof) return best;
        const float x0 = robot::kOutline[2][0], x1 = robot::kOutline[2][1], y0 = robot::kOutline[2][2], y1 = robot::kOutline[2][3];
        for (int i : {sensing::F, sensing::FL45, sensing::FR45}) {
            if (!in.tof->ok[i] || in.tof->mm[i] > 400.0f) continue;
            float wx, wy;
            sensing::hit(i, in.tof->mm[i], wx, wy);
            const float xr = wx - robot::kAxleX;
            const float dx = xr < x0 ? x0 - xr : (xr > x1 ? xr - x1 : 0.0f);
            const float dy = wy < y0 ? y0 - wy : (wy > y1 ? wy - y1 : 0.0f);
            if (xr < x0) continue;                       // beside / behind the arm: the body's business, not the arm's
            const float g = std::hypot(dx, dy);
            if (g < best) { best = g; side = wy >= 0.5f * (y0 + y1) ? 1 : -1; }
        }
        return best;
    }
    // The sensors versus the map. A wall seen close ahead (front + a 45 deg sensor agree) where the map says "open", or
    // a long clear view where it says "wall", 3 senses in a row in the same cell: the map or the robot's idea of WHERE it
    // is must be wrong. (8 Dec full run: one slipped leg left the robot a cell off; the map said north was open, the
    // front ToF saw a wall at 106 mm, and it braked and retried 905 times for 470 s, rubbing its jaws on a wall end.)
    //  1) re-localize: the visited cell within 2 cells whose known walls match all four sides seen now (only one)
    //  2) else believe the sensors: that side becomes a wall / open and the planner routes around it
    void check_map_vs_sensors(const Inputs &in, float fwd, const uint8_t obs[4]) {
        if (tune().reloc < 0.5f) return;
        // three independent votes for "a wall right ahead": the front ToF, a 45 deg ToF lined up with it, the camera
        // (looking straight ahead, settled: where the floor ends). Two make a wall; all three settle it at once.
        const bool cam_ahead = in.cam_settled && std::fabs(in.cam_pan_deg) < 8.0f;
        const bool cam_wall = cam_ahead && in.cam_wall_st[1] == 1 && in.cam_wall_mm[1] < 190.0f;
        const bool cam_clear = cam_ahead && (in.cam_wall_st[1] == 2 || (in.cam_wall_st[1] == 1 && in.cam_wall_mm[1] > 330.0f));
        const int votes = (fwd < 160.0f ? 1 : 0) + (fwd < 180.0f && front_confirmed(in, fwd) ? 1 : 0) + (cam_wall ? 1 : 0);
        const bool wall_ahead = votes >= 2;
        const bool clear_ahead = in.walls.front && fwd > 420.0f && !cam_wall;   // a real long reading, not a dropout
        const int needed = (votes == 3 || (clear_ahead && cam_clear)) ? 1 : 3;
        const bool conflict = (wall_ahead && m.edge[r][c][h] == Open) || (clear_ahead && m.edge[r][c][h] == Wall);
        if (!conflict) { if (r != cf_r_ || c != cf_c_) conflicts_ = 0; return; }
        if (r != cf_r_ || c != cf_c_) { conflicts_ = 0; cf_r_ = r; cf_c_ = c; }
        if (++conflicts_ < needed) return;
        conflicts_ = 0;
        // 1) the occupancy grid: would the readings fit the walls seen so far better one cell over? (scan matching)
        grid_now_ = -1.0f;
        if (in.tof && grid_.updates > 300) {
            int u0 = 0;
            const float now = grid_.mismatch(*in.tof, x, y, th, u0);
            float best = now; int bdr = 0, bdc = 0; float bfx = 0, bfy = 0;
            for (int dr = -1; dr <= 1; ++dr)
                for (int dc = -1; dc <= 1; ++dc) {
                    if ((!dr && !dc) || !Map::inside(r + dr, c + dc)) continue;
                    for (float fx = -15.0f; fx <= 15.0f; fx += 15.0f)
                        for (float fy = -15.0f; fy <= 15.0f; fy += 15.0f) {
                            int u = 0;
                            const float e = grid_.mismatch(*in.tof, x + dc * kPitch + fx, y + dr * kPitch + fy, th, u);
                            if (u >= 4 && e < best) { best = e; bdr = dr; bdc = dc; bfx = fx; bfy = fy; }
                        }
                }
#ifdef PB_T1_TRACE
            std::fprintf(stderr, "[grid] t %.2f at (%d,%d): readings vs grid here %.1f mm (%d sensors), best one cell over (%+d,%+d) %.1f mm, grid updates %lu\n",
                         t, r, c, now, u0, bdr, bdc, best, static_cast<unsigned long>(grid_.updates));
#endif
            grid_now_ = now;
            if ((bdr || bdc) && best < 0.75f * now && best < 25.0f) {
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[maze] t %.2f map vs sensors at (%d,%d): the grid fits %.0f mm better one cell over -> re-localized to (%d,%d) (mismatch %.0f -> %.0f mm)\n",
                             t, r, c, now - best, r + bdr, c + bdc, now, best);
#endif
                x += bdc * kPitch + bfx; y += bdr * kPitch + bfy;
                r += bdr; c += bdc;
                m.visited[r][c] = true;
                pw_r_ = r; pw_c_ = c;
                return;
            }
        }
        int best_r = -1, best_c = -1, n_best = 0, best_score = -1;
        for (int rr = r - 2; rr <= r + 2; ++rr)
            for (int cc = c - 2; cc <= c + 2; ++cc) {
                if (!Map::inside(rr, cc) || (rr == r && cc == c) || !m.visited[rr][cc]) continue;
                int match = 0, bad = 0;
                for (int d = 0; d < 4; ++d) {
                    if (obs[d] == Unknown || m.edge[rr][cc][d] == Unknown) continue;
                    if (obs[d] == m.edge[rr][cc][d]) ++match; else ++bad;
                }
                if (bad || match < 3) continue;
                if (grid_now_ > 0.0f && in.tof) {   // the grid must not say the readings fit worse there than here
                    int u = 0;
                    if (grid_.mismatch(*in.tof, x + (cc - c) * kPitch, y + (rr - r) * kPitch, th, u) > grid_now_) continue;
                }
                if (match > best_score) { best_score = match; best_r = rr; best_c = cc; n_best = 1; }
                else if (match == best_score) ++n_best;
            }
        if (n_best == 1) {
#ifdef PB_T1_TRACE
            std::fprintf(stderr, "[maze] t %.2f map vs sensors at (%d,%d): a %s ahead the map denies, 3 times -> re-localized to (%d,%d) (%d sides match)\n",
                         t, r, c, wall_ahead ? "wall" : "clear way", best_r, best_c, best_score);
#endif
            x += (best_c - c) * kPitch; y += (best_r - r) * kPitch;
            r = best_r; c = best_c;
            m.visited[r][c] = true;
            pw_r_ = r; pw_c_ = c;
            return;
        }
        // 2) neither: do NOT rewrite the map (8 Dec 16-run test: when the robot was really in another cell, believing
        //    the sensors filed a false wall and the maze answer came out wrong in 2 runs). Only steer the planner away
        //    from that move, like the recovery ladder does; the map, and so the answer, stays as observed.
        if (wall_ahead && m.ban[r][c][h] < 3) ++m.ban[r][c][h];
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[maze] t %.2f map vs sensors at (%d,%d): a %s ahead the map denies, %d times, no other cell fits (%d candidates) -> avoid that move (map kept)\n",
                     t, r, c, wall_ahead ? "wall" : "clear way", needed, n_best);
#endif
    }
    int conflicts_ = 0, cf_r_ = -1, cf_c_ = -1;
public:
    maze_grid::Grid grid_;          // the dense map of every ToF reading (maze_grid.hpp); KATIGRID.BIN on the SD card
    uint32_t ms = 0;                // HAL tick, set by the caller each step (logs)
    const maze_grid::Grid &grid() const { return grid_; }
private:
    float grid_t_ = -1.0f, rv_t_ = -1.0f, grid_dump_t_ = -10.0f;
    bool slipped_ = false;
    float grid_now_ = -1.0f;   // readings-vs-grid mismatch at the believed pose in the last check (-1 = no grid yet)
    float sigma_ = 10.0f;   // mm: pose uncertainty (see sweep_margin)
    int shifts_ = 0;        // sweep along-shifts in this cell

    // read the four sides in maze directions, fix the position from the walls
    void sense(const Inputs &in) {
        m.visited[r][c] = true;
        const auto &w = in.walls;
        const float fwd = in.walls.front ? w.front_mm : sensing::kFar;
        const float back = in.tof->ok[sensing::B] ? in.tof->mm[sensing::B] + kBackAxle : sensing::kFar;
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
        uint8_t obs[4];   // what the sensors say right now, in maze directions (the map keeps its first answer)
        {
            uint8_t ef = edge_of(fwd);
            if (ef == Wall && !front_confirmed(in, fwd)) ef = Unknown;
            obs[h] = ef;
            m.set(r, c, h, ef);
        }
        obs[(h + 1) & 3] = side_of(sensing::R, sensing::FR70);
        obs[(h + 3) & 3] = side_of(sensing::L, sensing::FL70);
        obs[(h + 2) & 3] = edge_of(back);
        m.set(r, c, (h + 1) & 3, obs[(h + 1) & 3]);
        m.set(r, c, (h + 3) & 3, obs[(h + 3) & 3]);
        m.set(r, c, (h + 2) & 3, obs[(h + 2) & 3]);
        check_map_vs_sensors(in, fwd, obs);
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
        {   // how sure the pose is now (sweep guard margin): both axes fixed / one / none
            const int fixes = ((fwd_wall || back_wall) ? 1 : 0) + (cok ? 1 : 0);
            const float s_new = fixes == 2 ? 3.0f : (fixes == 1 ? 6.0f : 10.0f);
            sigma_ = s_new;
        }
        x = cx + along * ux - across * uy;
        y = cy + along * uy + across * ux;
        // the wall angle only when plausible: at a corner / wall end the 70 and 90 deg sensors hit different walls
        // and the 'angle' came out up to 20 deg (the robot then drove diagonally into the wrong cells)
        // (8 Dec: also trusting up to 25 deg when both side walls agree was tried with the faster gyro re-track: 0/8)
        bool hok = w.heading_ok && std::fabs(w.heading_err) < 0.14f;
        float herr = w.heading_err;
        if (!hok && in.tof) herr = adas::front_wall_heading(*in.tof, hok);
#ifdef PB_SIM
        const float th_before = th;
#endif
        if (hok) {
            float th_new = grid_th() + herr;
            // guard rail H: a wall angle may correct the gyro by at most snap_gate deg. The gyro drifts < 1 deg between
            // senses; a bigger jump is the wall reading being wrong (90 + 70 deg sensors on two different surfaces, e.g.
            // the exit doorpost: 9 Dec, a +16 deg snap over a correct gyro sent the robot out of the maze 27 deg off and
            // Trial 3 drove into the exit walls). Then: keep the gyro, step 1 deg toward the walls.
            const float gate = tune().snap_gate * 0.0174533f;
            if (gate > 0.0f) {
                float d = th_new - th;
                while (d > 3.14159265f) d -= 6.2831853f;
                while (d < -3.14159265f) d += 6.2831853f;
                if (std::fabs(d) > gate) {
#ifdef PB_T1_TRACE
                    std::fprintf(stderr, "[maze] t %.2f (%d,%d) wall angle says %.0f deg, gyro %.0f: snap refused (%.0f deg jump)\n",
                                 t, r, c, th_new * 57.3f, th * 57.3f, d * 57.3f);
#endif
                    th_new = th + (d > 0.0f ? 0.0174533f : -0.0174533f);
                }
            }
            // guard rail W: blend, don't replace - the wall angle comes from two ToF whose hits are only 30-60 mm apart,
            // so a few mm of range noise is several degrees; snapping fully put that noise straight into the heading
            // (9 Dec cloud truth: median 5 deg, > 10 deg at 24 % of senses; blocking big snaps instead (H) did not help)
            {
                float d = th_new - th;
                while (d > 3.14159265f) d -= 6.2831853f;
                while (d < -3.14159265f) d += 6.2831853f;
                th = th + tune().snap_gain * d;
            }
        }
#if defined(PB_SIM) && defined(PB_T1_TRACE)
        {   // simulator only: the believed heading before / after this sense vs the truth (sim/cloud heading diagnosis)
            double tx, ty, thd; phys::pose_arena(tx, ty, thd);
            std::fprintf(stderr, "[maze] t %.2f truth (%d,%d): heading before %.1f after %.1f true %.1f (snap %s) pos (%.0f,%.0f) true (%.0f,%.0f)\n", t, r, c,
                         th_before * 57.2958f, th * 57.2958f, thd, hok ? "yes" : "no", x, y,
                         tx - 220.0 + 8.0 * std::cos(thd * 0.0174533), ty - 1455.0 + 8.0 * std::sin(thd * 0.0174533));
        }
#endif
#ifdef PB_T1_TRACE
        std::fprintf(stderr, "[maze] t %.2f sense (%d,%d) h %d: front %.0f left %.0f right %.0f back %.0f -> edges N%d E%d S%d W%d, fix along %.0f across %.0f"
                     " | raw L %.0f FL70 %.0f R %.0f FR70 %.0f angL %d angR %d\n",
                     t, r, c, static_cast<int>(h), fwd, w.left.dist, w.right.dist, back, m.edge[r][c][0], m.edge[r][c][1], m.edge[r][c][2],
                     m.edge[r][c][3], along, across, in.tof->mm[sensing::L], in.tof->mm[sensing::FL70], in.tof->mm[sensing::R],
                     in.tof->mm[sensing::FR70], w.left.angle_ok ? 1 : 0, w.right.angle_ok ? 1 : 0);
#endif
    }

    void decide(motion::Controller &C, const Inputs &in) {
        // square up to the grid by the gyro before any leg or turn: a leg holds whatever heading the robot has, and
        // after a bump or a part-done spin that was 20-24 deg off (the wall angle can't fix that: it is only
        // trusted below 8 deg) - the leg then drove diagonally into a wall corner and stalled, again and again
        {
            float e = th - grid_th();
            while (e > 3.14159265f) e -= 6.2831853f;
            while (e < -3.14159265f) e += 6.2831853f;
            // guard rail 1: was the last square-up in this cell stalled (the robot turned < 1/3 of it)? Then the same
            // turn would only press the same corner into the same wall again: square to the grid heading on the
            // OTHER side (< 60 deg away), the planner spins to the wanted one from there, square and re-centred.
            if (tune().sq_flip > 0.5f && sq_cmd_ != 0.0f && sq_r_ == r && sq_c_ == c && std::fabs(e) > 0.52f) {
                float done = th - sq_th0_;
                while (done > 3.14159265f) done -= 6.2831853f;
                while (done < -3.14159265f) done += 6.2831853f;
                const bool stalled = done * sq_cmd_ < std::fabs(sq_cmd_) * std::fabs(sq_cmd_) / 3.0f;
                if (stalled && sq_flips_ < 2) {
                    const int h_new = e < 0.0f ? (h + 1) & 3 : (h + 3) & 3;
                    const float e_new = e < 0.0f ? e + kPi2 : e - kPi2;
                    if (std::fabs(e_new) < 1.05f) {
                        ++sq_flips_;
#ifdef PB_T1_TRACE
                        std::fprintf(stderr, "[maze] t %.2f at (%d,%d) square-up stalled (%.0f of %.0f deg): square to h %d the other way (%.0f deg)\n",
                                     t, r, c, done * 57.3f, sq_cmd_ * 57.3f, h_new, -e_new * 57.3f);
#endif
                        h = static_cast<decltype(h)>(h_new);
                        sq_cmd_ = -e_new; sq_th0_ = th;
                        C.turn(-e_new * 57.2958f);
                        st = Align; t_state = t;
                        return;
                    }
                }
            }
            if (std::fabs(e) > 0.06f && grid_fixes_ < 3) {
                ++grid_fixes_;
                // Am I centred? A big spin off-centre swings the body corners (83.5 mm behind the axle) into the walls:
                // 42 % of all wall touches in the 8 Dec 16-run test were these square-up spins, mostly at one corner.
                //  - small (< 10 deg) or centred: spin the whole correction (the corners barely move)
                //  - off-centre: back out straight first (once per cell, if there is room behind), then turn in steps
                //    of at most 15 deg (8 deg with no room at all), re-reading the walls after each step
                const float ux = std::cos(grid_th()), uy = std::sin(grid_th());
                const float along  =  (x - c * kPitch) * ux + (y - r * kPitch) * uy;
                const float across = -(x - c * kPitch) * uy + (y - r * kPitch) * ux;
                const bool centred = std::fabs(across) <= kSpinTol + 4.0f && std::fabs(along) <= kSpinTol + 4.0f;
                const float back_room = in.tof && in.tof->ok[sensing::B] ? in.tof->mm[sensing::B] + kBackSafe - 92.0f : 200.0f;
                const float front_room = in.walls.front ? in.walls.front_mm - 110.0f : 200.0f;
                float turn = e;
                const char *how = "full";
                if (std::fabs(e) >= tune().square_big && !centred) {
                    if (!squared_backed_ && back_room > 30.0f && (in.walls.front && in.walls.front_mm < 200.0f)) {
                        squared_backed_ = true; --grid_fixes_;
#ifdef PB_T1_TRACE
                        std::fprintf(stderr, "[maze] t %.2f at (%d,%d) %.0f deg off, %.0f/%.0f mm off-centre: back out %.0f mm before squaring\n",
                                     t, r, c, e * 57.3f, along, across, std::fmin(40.0f, back_room));
#endif
                        C.move(-std::fmin(40.0f, back_room)); st = Align; t_state = t;
                        return;
                    }
                    const float step = (back_room > 25.0f || front_room > 25.0f) ? tune().square_step : 0.55f * tune().square_step;
                    turn = e > step ? step : (e < -step ? -step : e);
                    how = "stepped";
                }
#ifdef PB_T1_TRACE
                std::fprintf(stderr, "[maze] t %.2f at (%d,%d) %.0f deg off the grid: turn back square (%s %.0f deg, off-centre %.0f/%.0f)\n",
                             t, r, c, e * 57.3f, how, turn * 57.3f, along, across);
#endif
                if (sweep_on()) {
                    // the swept outline: the whole turn, else the biggest safe part of it, else a shift / dog-leg first
                    sweep::Seg S[sweep::kMaxSegs];
                    const int n = walls_now(S);
                    const float now = sweep::clearance(S, n, x, y, th);
                    const sweep::Pred p = sweep::predict_turn(S, n, x, y, th, -turn);
                    if (!sweep_ok(p, now)) {
                        float part = 0.0f;
                        for (float f : {0.66f, 0.4f, 0.2f})
                            if (sweep_ok(sweep::predict_turn(S, n, x, y, th, -turn * f), now)) { part = f; break; }
                        if (part > 0.0f) {
                            sweep_log("grid square-up", p, now, part > 0.5f ? "2/3 of it" : (part > 0.3f ? "2/5 of it" : "1/5 of it"));
                            turn *= part;
                        } else {
                            const int k = make_spin_safe(C, -turn, front_room, back_room, false, "grid square-up");
                            if (k > 0) return;
                            grid_fixes_ = 3;     // nothing safe: leave it to the leg's steering
                            goto square_done;
                        }
                    }
                }
                C.turn(-turn * 57.2958f);
                sq_cmd_ = -turn; sq_th0_ = th; sq_r_ = r; sq_c_ = c;
                st = Align; t_state = t;
                return;
            }
        }
    square_done:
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
                    if (std::fabs(along) > kSpinTol && centers_ < 2 && shifts_ == 0) {
                        const float step = -along;
                        const bool ok_dir = step > 0.0f ? (!in.walls.front || in.walls.front_mm > 105.0f + step)
                                                        : (!in.tof->ok[sensing::B] || (in.tof->mm[sensing::B] + kBackSafe) > 95.0f - step);
                        if (ok_dir) { ++centers_; C.move(step); st = Align; t_state = t; return; }
                    }
                    if (std::fabs(across) > kSpinTol && doglegs_ < 1) {
                        const bool fwd_ok  = !in.walls.front || in.walls.front_mm > 175.0f;
                        const bool back_ok = !in.tof->ok[sensing::B] || (in.tof->mm[sensing::B] + kBackSafe) > 155.0f;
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
                            if (start_dogleg(C, "exit dog-leg", h == E ? 1.5708f : -1.5708f)) return;
                        }
                    }
                    {
                        const float rf = in.walls.front ? in.walls.front_mm - 110.0f : 150.0f;
                        const float rb = in.tof->ok[sensing::B] ? in.tof->mm[sensing::B] + kBackSafe - 92.0f : 150.0f;
                        if (make_spin_safe(C, h == E ? 1.5708f : -1.5708f, rf, rb, true, "exit spin") > 0) return;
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
                        if (start_dogleg(C, "exit gap dog-leg", 0.0f)) return;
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
        last_d_ = d;
        int rel = (d - h + 4) & 3;
        // a reversing leg already stalled from this cell (it reversed into the same snag 7 times and gave up the
        // maze): turn round in two 90s and drive forwards instead
        if (rel == 2 && r == norev_r_ && c == norev_c_) { rel = 1; d = (h + 1) & 3; }   // a real 90: h stays true
        // never back INTO a cell not yet seen: the camera looks forward, so a tile under a reversing robot is never
        // seen (8 Dec: with the exit-biased order the robot reversed into the blue dead end (0,3) and every run
        // counted 2 blue instead of 3). Turn to face it instead (two 90s, re-planned in between).
        if (tune().no_rev_unseen > 0.5f && rel == 2 && Map::inside(r + kDr[d], c + kDc[d]) && !m.visited[r + kDr[d]][c + kDc[d]]) { rel = 1; d = (h + 1) & 3; }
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
                if (std::fabs(along) > kSpinTol && std::fabs(across) < 35.0f && centers_ < 2 && shifts_ == 0) {
                    const float step = -along;
                    const bool ok_dir = step > 0.0f
                        ? (!in.walls.front || in.walls.front_mm > 105.0f + step)
                        : (!in.tof->ok[sensing::B] || (in.tof->mm[sensing::B] + kBackSafe) > 95.0f - step);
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
                const bool back_ok = !in.tof->ok[sensing::B] || (in.tof->mm[sensing::B] + kBackSafe) > 155.0f;
                if (((cok && std::fabs(across) > kSpinTol) || std::fabs(across) > kSpinTol + 8.0f) && doglegs_ < 1 && (fwd_ok || back_ok) &&
                    shifts_ == 0) {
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
                    if (start_dogleg(C, "spin dog-leg", rel == 1 ? -1.5708f : 1.5708f)) return;
                }
            }
            if (turned) { turned = false; }
            {   // the spin itself: would the outline (rear corners, jaws) sweep into a known wall? shift / dog-leg first
                const float rf = in.walls.front ? in.walls.front_mm - 110.0f : 150.0f;
                const float rb = in.tof->ok[sensing::B] ? in.tof->mm[sensing::B] + kBackSafe - 92.0f : 150.0f;
                if (make_spin_safe(C, rel == 1 ? -1.5708f : 1.5708f, rf, rb, true, "90 spin") > 0) return;
            }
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
            const bool back_ok = !in.tof->ok[sensing::B] || (in.tof->mm[sensing::B] + kBackSafe) > 140.0f;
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
                if (start_dogleg(C, "doorpost dog-leg", 0.0f)) return;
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
        if (adas_mlp_on() && in.tof) {
            const auto o = adas_ml::infer(*in.tof, 0.0f, 0.0f, 0.0f, 150.0f);   // standing still at the cell
            ml_risk_ = o.collision_risk;
            const float f = o.collision_risk > 0.5f ? 1.0f - 0.7f * (o.collision_risk - 0.5f) : 1.0f;   // 1 .. 0.65
            const float keep = C.P.v_max;
            C.P.v_max = keep * f;
            C.move(dist);                       // the speed profile reads v_max now
            C.P.v_max = keep;
        } else {
            C.move(dist);
        }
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
        // ADAS doorway funnel: in open cells (no side walls), align to upcoming doorway posts via FL45/FR45!
        if (!ok && forwards && in.tof) e = adas::doorway_funnel(*in.tof, kHalf, ok);
        // TinyML residual steer (+-4 deg): only with no wall / doorway reference (it must not fight the centring)
        if (!ok && forwards && in.tof && adas_mlp_on()) {
            const float v = 0.5f * (C.v_est[0] + C.v_est[1]);
            target += adas_ml::infer(*in.tof, 0.0f, v, 0.0f, 150.0f).steer_rad;
        }
        if (ok) {
            const float cap = tune().centre_cap;
            e = e > cap ? cap : (e < -cap ? -cap : e);
            target += (forwards ? -tune().centre_gain : 0.5f * tune().centre_gain) * e;
        }
        // ADAS swept-corridor lateral repulsion: bias smoothly away from encroaching FL45/FR45/FL70/FR70 posts
        if (forwards && in.tof) target += adas::corridor_guard(*in.tof).steer_bias_rad * (tune().guard_gain / 0.0045f);
        // arm safety envelope: something closer than 2x the margin to the jaws -> half speed and steer away from it
        if (forwards && tune().arm_margin > 0.0f) {
            int side = 0;
            const float g = arm_gap(in, side), M = tune().arm_margin;
            if (g < 2.0f * M) {
                float push = 0.004f * (2.0f * M - g);
                if (push > 0.12f) push = 0.12f;
                target -= static_cast<float>(side) * push;      // seen on the left -> steer right
                if (C.move_scale > 0.5f) {
                    C.move_scale = 0.5f;
#ifdef PB_T1_TRACE
                    std::fprintf(stderr, "[arm] t %.2f leg: %s %.0f mm from the jaws (margin %.0f): half speed, steer away\n", t,
                                 side > 0 ? "left" : "right", g, M);
#endif
                }
            } else if (C.move_scale < 1.0f && g > 3.0f * M) C.move_scale = 1.0f;
        }
        const float dlt = target - C.move_heading();
        // at most ~5 deg from the leg's start heading (squared to the grid by the gyro before every leg): the wall angle
        // at a new cell's wall END is bogus, and steering on it in a closed loop turned the robot 15-22 deg into walls
        // +-6 deg from the leg's heading (was +-14): a bad wall-end angle swung one leg ~20 deg into the corner of cell
        // (1,5) and wedged the robot there in several runs (8 Dec)
        const float kLegSteerMax = tune().leg_steer_max;
        C.steer(dlt > kLegSteerMax ? kLegSteerMax : (dlt < -kLegSteerMax ? -kLegSteerMax : dlt));
    }

    Map m;
    State st = Idle;
    int r = 0, c = 0, tr_ = 0, tc_ = 0, legs = 0, right_ = 0, left_ = 0, path_len_ = -1;
    Dir h = N;
    bool reverse = false, turned = false, decided_logged_ = false, braked_ = false;
    int leg_cells_ = 1, leg_dir_ = 0, aborts_ = 0, aligns_ = 0;
    bool squared_backed_ = false;   // backed out once in this cell before a big square-up
    float sq_cmd_ = 0.0f, sq_th0_ = 0.0f;   // guard rail 1: the last square-up turn (rad, + = CCW) and the heading before it
    int sq_r_ = -1, sq_c_ = -1, sq_flips_ = 0;
    int kept_r_ = -1, kept_c_ = -1, kept_d_ = -1;   // guard rail 2: the last "stopped where the map says open"
    float ml_risk_ = 0.0f;         // TinyML collision risk at the last leg start
    float peek_settle_t_ = 0.0f;   // last time the pan was NOT on target during a peek
    float leg_x0_ = 0.0f, leg_y0_ = 0.0f, turn_rest_deg_ = 0.0f, center_phi_ = 0.0f, center_d_ = 0.0f, center_sign_ = 1.0f;
    int norev_r_ = -1, norev_c_ = -1;   // cell where a reversing leg stalled
    int turn_retries_ = 0, centers_ = 0, doglegs_ = 0, center_phase_ = 0, weak_r_ = -1, weak_c_ = -1, weak_d_ = -1, grid_fixes_ = 0;
    bool turn_backing_ = false;
    uint8_t peek_mask_ = 0;
    float cam_pan_ = 0.0f, cam_tilt_ = 40.0f;
    float x = 0, y = 0, th = kPi2, h_ref = 0, d_ref = 0, t = 0, t_state = 0;
};

}  // namespace maze
