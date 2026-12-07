// MuJoCo physics for stm32_sim (see phys.h). Built in when the MuJoCo framework is installed
// (brew install --cask mujoco); otherwise everything here is a stub and the kinematic model is used.
#include "phys.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>

#ifdef PB_MUJOCO
#include <mujoco/mujoco.h>
#include <random>
#endif

namespace phys {

#ifndef PB_MUJOCO
bool init() { return false; }
bool active() { return false; }
void reset() {}
void step_to(double, const DriveCmd &) {}
double wheel_angle(int) { return 0; }
double wheel_omega(int) { return 0; }
double yaw_rate_dps() { return 0; }
double pitch_deg() { return 0; }
void pose_fw(double &x, double &y, double &h) { x = y = 0; h = 90; }
void pose_arena(double &x, double &y, double &h) { x = y = h = 0; }
int tof_mm(int) { return 2600; }
double qtr_reflect(int) { return 1.0; }
int floor_color_ahead(double) { return 0; }
int floor_color_cam(double, double) { return 0; }
double cam_scan_ray(double, double, double max_m) { return max_m; }
const char *scene() { return "off"; }
void set_servo_us(int, uint32_t) {}
double servo_deg(int) { return 0; }
#else

namespace {
std::mutex mu;
mjModel *m = nullptr;
mjData *d = nullptr;
bool on = false;
std::string scene_name = "start";
int robot_body = -1, joint_l = -1, joint_r = -1, qadr[2] = {0, 0}, dadr[2] = {0, 0};
int site_tof[8], site_qtr[8];
double K_drive = 0, K_coast = 0, omega0 = 0;   // DC motor model
double x0 = 0, y0 = 0, psi0 = 0;               // start pose (arena, m / rad)
int tof_cache[8] = {2600, 2600, 2600, 2600, 2600, 2600, 2600, 2600};
double qtr_cache[8] = {1, 1, 1, 1, 1, 1, 1, 1};
double last_sense_t = -1;
double hd_prev = 0, hd_total = 0;               // continuous heading for pose_fw
double start_x = 0, start_y = 0, start_hd = 0;
double last_tof_t = -1;                         // ToF readings refresh at 30 Hz

double yaw_of(const mjtNum *q);

// ---- the arm, jaws and camera mast follow the servo pulses (joints are stiff springs: their targets move)
// pulse -> angle: the firmware's servo calibration (drivers/servo.cppm kDefaultCal: deg_min, deg_max, us_min, us_max)
constexpr double kServoCal[4][4] = {{-48, 62, 919, 2081}, {10, 60, 1060, 1940}, {0, 75, 1104, 1896}, {-90, 90, 550, 2450}};   // = servo.cppm kDefaultCal
double servo_deg_[4] = {62, 10, 34, 0};            // boot pose (the exported model's pose)
int jnt_arm[9] = {-1, -1, -1, -1, -1, -1, -1, -1, -1};   // arm_lift, arm_lift2, hand_x, hand_z, jaw_l_x/y, jaw_r_x/y, -
int jnt_pan = -1, jnt_tilt = -1;
// Grasp assist: a two-finger pinch on a round piece is not something MuJoCo's point contacts hold reliably (the
// piece squeezed out forward or twisted). When the jaws close (grip < 47 deg) with a piece centred between them,
// the piece is welded to the hand where it is; opening (> 50 deg) releases it. Approach, placing, release and all
// collisions stay physical; whether the REAL gripper holds is a bench test (plans: H4).
int eq_grasp[2] = {-1, -1}, body_piece[2] = {-1, -1}, body_hand = -1, body_jaw[2] = {-1, -1};
bool seat_d4 = false;   // Design 4 model (jaw seat 60 mm instead of 67)
void grasp_assist() {
    // Off by default since 8 Dec: the jaws + friction alone held and placed both pieces (cube and cylinder, 8/8 runs,
    // placed 13-25 mm from the board point). SIM_GRASP_ASSIST=1 turns the weld back on.
    static const bool on = [] { const char *e = std::getenv("SIM_GRASP_ASSIST"); return e && e[0] == '1'; }();
    if (!on) return;
    if (body_hand < 0 || eq_grasp[0] < 0 || d->time < 1.0) return;   // body positions valid, physics settled
    const bool closed = servo_deg_[1] < 47.0, open = servo_deg_[1] > 50.0;
    const bool holding = d->eq_active[eq_grasp[0]] || (eq_grasp[1] >= 0 && d->eq_active[eq_grasp[1]]);
    for (int k = 0; k < 2; ++k) {
        if (eq_grasp[k] < 0 || body_piece[k] < 0) continue;
        if (open && d->eq_active[eq_grasp[k]]) { d->eq_active[eq_grasp[k]] = 0; std::fprintf(stderr, "[phys] grasp: piece %d released\n", k); }
        if (!closed || d->eq_active[eq_grasp[k]] || holding) continue;   // one piece at a time
        // between the jaws: the jaws' midpoint vs the piece centre
        // the fingers' collision shapes (their centres are where the fingers are; the jaw BODY origins sit at the
        // robot's origin, the finger meshes are posed in the robot frame)
        const mjtNum *p = d->xpos + 3 * body_piece[k];
        // between the jaws = near the jaw seat (CAD: 60 / 67 mm ahead of the axle), where closing jaws centre it
        const mjtNum *R0 = d->xmat + 9 * robot_body, *o0 = d->xpos + 3 * robot_body;
        const double seat0 = seat_d4 ? 0.060 : 0.067;
        const double mx = o0[0] + R0[0] * (0.008 + seat0), my = o0[1] + R0[3] * (0.008 + seat0);
        if (std::hypot(p[0] - mx, p[1] - my) > 0.035 || p[2] > 0.06) continue;
        // closing jaws centre the piece between the pads: weld it at the jaw seat (CAD: piece centre 60 mm ahead of the
        // axle on Design 4, 67 mm on Design 3, arm -48 deg), at the height it has now. (The jaw parts' convex hulls
        // include their linkage and pushed the piece ~40 mm ahead during the approach: not what the real fingers do.)
        const mjtNum *R = d->xmat + 9 * robot_body, *o = d->xpos + 3 * robot_body;
        const double seat = seat_d4 ? 0.060 : 0.067;
        const double sx = o[0] + R[0] * (0.008 + seat), sy = o[1] + R[3] * (0.008 + seat);
        const mjtNum *ph = d->xpos + 3 * body_hand, *qh = d->xquat + 4 * body_hand, *qp = d->xquat + 4 * body_piece[k];
        mjtNum dp[3] = {sx - ph[0], sy - ph[1], p[2] - ph[2]}, rel[3], qinv[4], rq[4];
        mju_negQuat(qinv, qh);
        mju_rotVecQuat(rel, dp, qinv);
        mju_mulQuat(rq, qinv, qp);
        mjtNum *ed = m->eq_data + mjNEQDATA * eq_grasp[k];
        ed[0] = ed[1] = ed[2] = 0;                       // anchor on the piece's centre
        ed[3] = rel[0]; ed[4] = rel[1]; ed[5] = rel[2];
        ed[6] = rq[0]; ed[7] = rq[1]; ed[8] = rq[2]; ed[9] = rq[3];
        ed[10] = 1;                                      // torquescale
        d->eq_active[eq_grasp[k]] = 1;
        std::fprintf(stderr, "[phys] grasp: piece %d held (%.0f mm from the jaws' middle)\n", k, 1000 * std::hypot(p[0] - mx, p[1] - my));
    }
}

void apply_servos() {
    if (jnt_arm[0] < 0) return;                        // a model without moving parts
    grasp_assist();
    // Design 3 4-bar (cad/chassis_optimized/make_option3_slim.py bar_pos3, make_optimus_gripper.py jaws), mm
    const double th = servo_deg_[0] * kPi / 180.0, al = servo_deg_[1] * kPi / 180.0;
    const double bx = 20.5 + 29.0 * std::cos(th) + 6.5, bz = 82.0 + 29.0 * std::sin(th) - 36.0;
    const double jx = 14.0 + 26.0 * std::cos(al), jy = 10.0 + 26.0 * std::sin(al);
    const double tgt[8] = {th, th, bx / 1000, bz / 1000, jx / 1000, jy / 1000, jx / 1000, -jy / 1000};
    for (int i = 0; i < 8; ++i) m->qpos_spring[m->jnt_qposadr[jnt_arm[i]]] = tgt[i];
    m->qpos_spring[m->jnt_qposadr[jnt_pan]] = servo_deg_[3] * kPi / 180.0;
    m->qpos_spring[m->jnt_qposadr[jnt_tilt]] = servo_deg_[2] * kPi / 180.0;
}
void snap_servos() {   // at a reset: put the joints where their targets are (no spring transient)
    if (jnt_arm[0] < 0) return;
    apply_servos();
    for (int i = 0; i < 8; ++i) d->qpos[m->jnt_qposadr[jnt_arm[i]]] = m->qpos_spring[m->jnt_qposadr[jnt_arm[i]]];
    d->qpos[m->jnt_qposadr[jnt_pan]] = m->qpos_spring[m->jnt_qposadr[jnt_pan]];
    d->qpos[m->jnt_qposadr[jnt_tilt]] = m->qpos_spring[m->jnt_qposadr[jnt_tilt]];
}

// SIM_PHYS_TRACE=<file>: every qpos at 60 Hz (sim time), one text line each, for sim/physics/preview_3d.py --firmware
FILE *trace_fp = nullptr;
double trace_next = 0.0;
void trace_frame() {
    if (!trace_fp || d->time < trace_next) return;
    trace_next = d->time + 1.0 / 60.0;
    std::fprintf(trace_fp, "%.4f", d->time);
    for (int i = 0; i < m->nq; ++i) std::fprintf(trace_fp, " %.5g", d->qpos[i]);
    std::fputc('\n', trace_fp);
    std::fflush(trace_fp);
}

void place_robot() {
    const int q0 = m->jnt_qposadr[m->body_jntadr[robot_body]];
    d->qpos[q0 + 0] = start_x; d->qpos[q0 + 1] = start_y; d->qpos[q0 + 2] = 0.0005;
    d->qpos[q0 + 3] = std::cos(psi0 / 2); d->qpos[q0 + 4] = 0; d->qpos[q0 + 5] = 0; d->qpos[q0 + 6] = std::sin(psi0 / 2);
    hd_prev = hd_total = 0;
    last_sense_t = -1;
    last_tof_t = -1;
    snap_servos();
    mj_forward(m, d);
    // settle onto the wheels and caster (0.3 s, motors off), then restart the clock at 0
    for (int i = 0; i < 600; ++i) {
        for (int w = 0; w < 2; ++w) d->ctrl[w] = 0;
        mj_step(m, d);
    }
    for (int w = 0; w < 2; ++w) { d->qpos[qadr[w]] = 0; d->qvel[dadr[w]] = 0; }   // encoders start at 0
    d->time = 0;
    mj_forward(m, d);
    const int q1 = m->jnt_qposadr[m->body_jntadr[robot_body]];
    hd_prev = yaw_of(d->qpos + q1 + 3) - psi0;
    hd_total = hd_prev;
}

double yaw_of(const mjtNum *q) {   // quaternion w x y z -> heading (rad)
    return std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
}

bool scene_pose(const std::string &dir, const std::string &name, double &x, double &y, double &hd) {
    std::ifstream f(dir + "/scenes.json");
    if (!f) return false;
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string s = ss.str();
    const auto k = s.find("\"" + name + "\"");
    if (k == std::string::npos) return false;
    auto num = [&](const char *key) {
        const auto p = s.find(std::string("\"") + key + "\"", k);
        return std::atof(s.c_str() + s.find(':', p) + 1);
    };
    x = num("x"); y = num("y"); hd = num("heading");
    return true;
}

// Cast one ray against the arena (geom group 0 only, the robot's own geoms are group 1)
double ray(const mjtNum p[3], const mjtNum v[3], int *geom) {
    const mjtByte groups[mjNGROUP] = {1, 0, 0, 0, 0, 0};
    int g = -1;
    const mjtNum dist = mj_ray(m, d, p, v, groups, 1, robot_body, &g, nullptr);
    if (geom) *geom = g;
    return dist;
}

// Does the robot's own arm / jaws / camera mast / wheels block this ray within max_m? (their visual meshes, group 1;
// the base itself is excluded with the robot body, the camera head is group 2: the ray starts inside it)
bool self_blocked(const mjtNum p[3], const mjtNum v[3], double max_m) {
    const mjtByte groups[mjNGROUP] = {0, 1, 0, 0, 0, 0};
    int g = -1;
    const mjtNum dist = mj_ray(m, d, p, v, groups, 1, robot_body, &g, nullptr);
    return g >= 0 && dist >= 0 && dist < max_m;
}

uint64_t noise_state = 0x9E3779B97F4A7C15ULL;
double gauss() {   // Box-Muller on a small LCG: reproducible sensor noise
    auto u = [] { noise_state = noise_state * 6364136223846793005ULL + 1442695040888963407ULL; return ((noise_state >> 11) + 0.5) / 9007199254740992.0; };
    return std::sqrt(-2.0 * std::log(u())) * std::cos(6.283185307 * u());
}

void sense() {
    // ToF like the real VL53L0X: a new reading every 33 ms (its timing budget), 5 rays (centre + 4 at 8 deg) for
    // the 25 deg field of view, nearest hit counts, +-4 mm noise, and matte-black surfaces (arena walls and Trial 1
    // obstacles) only seen out to 0.42 m (too little light comes back from further away)
    const bool tof_due = last_tof_t < 0 || d->time - last_tof_t >= 0.033;
    if (tof_due) last_tof_t = d->time;
    for (int i = 0; i < 8 && tof_due; ++i) {
        const mjtNum *p = d->site_xpos + 3 * site_tof[i], *R = d->site_xmat + 9 * site_tof[i];
        const mjtNum fx[3] = {R[0], R[3], R[6]}, fy[3] = {R[1], R[4], R[7]}, fz[3] = {R[2], R[5], R[8]};
        double best = 1e9;
        // the real VL53L0X sees a ~25 deg cone: rays at 0, +-6, +-12 deg across and +-6, +-12 deg up/down
        const double a6 = std::tan(6.0 * kPi / 180.0), a12 = std::tan(12.0 * kPi / 180.0);
        const double offs[9][2] = {{0, 0}, {a6, 0}, {-a6, 0}, {a12, 0}, {-a12, 0}, {0, a6}, {0, -a6}, {0, a12}, {0, -a12}};
        for (const auto &o : offs) {
            mjtNum v[3] = {fx[0] + o[0] * fy[0] + o[1] * fz[0], fx[1] + o[0] * fy[1] + o[1] * fz[1], fx[2] + o[0] * fy[2] + o[1] * fz[2]};
            mju_normalize3(v);
            int g = -1;
            const double r = ray(p, v, &g);
            if (r < 0 || g < 0) continue;
            // a cone ray tilted down meets the floor ~320 mm out: floor-level hits (floor, tiles, tape) are too weak
            // and too grazing for the VL53L0X to report, so they don't count (verify on the robot: mounted at 45 mm)
            if (p[2] + r * v[2] < 0.012) continue;
            const float *c = m->geom_rgba + 4 * g;
            const bool dark = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2] < 0.15;
            if (dark && r > 0.42) continue;
            if (r < best) best = r;
        }
        tof_cache[i] = (best < 2.0) ? static_cast<int>(std::lround(best * 1000.0 + 4.0 * gauss())) : 2600;
    }
    // QTR: look straight down; reflectance = brightness of what is under the sensor (black ~0, white 1)
    for (int i = 0; i < 8; ++i) {
        const mjtNum *p = d->site_xpos + 3 * site_qtr[i];
        const mjtNum v[3] = {0, 0, -1};
        int g = -1;
        const double r = ray(p, v, &g);
        if (r < 0 || r > 0.03 || g < 0) { qtr_cache[i] = 0.0; continue; }   // nothing within 3 cm: no reflection
        const float *c = m->geom_rgba + 4 * g;
        qtr_cache[i] = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2];
    }
}
}  // namespace

bool init() {
    const char *e = std::getenv("SIM_PHYS");
    if (!e || !*e || std::strcmp(e, "0") == 0) return false;
    const char *path = std::getenv("SIM_PHYS_MODEL");
    std::string model = path ? path : "sim/physics/perabots_d3.xml";   // Design 3 in the arena
    char err[1000] = "";
    m = mj_loadXML(model.c_str(), nullptr, err, sizeof err);
    if (!m) { std::fprintf(stderr, "[phys] cannot load %s: %s\n", model.c_str(), err); return false; }
    d = mj_makeData(m);
    robot_body = mj_name2id(m, mjOBJ_BODY, "robot");
    joint_l = mj_name2id(m, mjOBJ_JOINT, "wheel_left");
    joint_r = mj_name2id(m, mjOBJ_JOINT, "wheel_right");
    qadr[0] = m->jnt_qposadr[joint_l]; qadr[1] = m->jnt_qposadr[joint_r];
    dadr[0] = m->jnt_dofadr[joint_l];  dadr[1] = m->jnt_dofadr[joint_r];
    {
        const char *arm[8] = {"arm_lift", "arm_lift2", "hand_x", "hand_z", "jaw_l_x", "jaw_l_y", "jaw_r_x", "jaw_r_y"};
        bool all = true;
        for (int i = 0; i < 8; ++i) { jnt_arm[i] = mj_name2id(m, mjOBJ_JOINT, arm[i]); all = all && jnt_arm[i] >= 0; }
        jnt_pan = mj_name2id(m, mjOBJ_JOINT, "cam_pan"); jnt_tilt = mj_name2id(m, mjOBJ_JOINT, "cam_tilt");
        if (!all || jnt_pan < 0 || jnt_tilt < 0) jnt_arm[0] = -1;   // older model: fixed arm
        eq_grasp[0] = mj_name2id(m, mjOBJ_EQUALITY, "grasp_piece_blue"); eq_grasp[1] = mj_name2id(m, mjOBJ_EQUALITY, "grasp_piece_green");
        body_piece[0] = mj_name2id(m, mjOBJ_BODY, "piece_blue"); body_piece[1] = mj_name2id(m, mjOBJ_BODY, "piece_green");
        body_hand = mj_name2id(m, mjOBJ_BODY, "hand");
        seat_d4 = model.find("_d4") != std::string::npos;
        body_jaw[0] = mj_name2id(m, mjOBJ_GEOM, "col_jaw_l"); body_jaw[1] = mj_name2id(m, mjOBJ_GEOM, "col_jaw_r");   // geom ids
        if (body_jaw[0] < 0 || body_jaw[1] < 0) eq_grasp[0] = eq_grasp[1] = -1;
    }
    char nm[16];
    for (int i = 0; i < 8; ++i) {
        std::snprintf(nm, sizeof nm, "tof%d", i + 1); site_tof[i] = mj_name2id(m, mjOBJ_SITE, nm);
        std::snprintf(nm, sizeof nm, "qtr%d", i + 1); site_qtr[i] = mj_name2id(m, mjOBJ_SITE, nm);
    }
    // start pose: SIM_PHYS_POSE "x_m,y_m,heading_deg" or a scene from scenes.json (default "start")
    double sx = 2.315, sy = 0.125, shd = 180.0;
    if (const char *sc = std::getenv("SIM_PHYS_SCENE")) scene_name = sc;
    const std::string dir = model.substr(0, model.find_last_of('/') == std::string::npos ? 0 : model.find_last_of('/'));
    scene_pose(dir.empty() ? "." : dir, scene_name, sx, sy, shd);
    if (const char *ps = std::getenv("SIM_PHYS_POSE")) { std::sscanf(ps, "%lf,%lf,%lf", &sx, &sy, &shd); scene_name = "pose"; }
    // SIM_PHYS_SEED=<n>: a different, repeatable world per run (regress.py, training): every Trial 1 cube moved
    // +-10 mm and turned +-3 deg, the start pose placed +-10 mm / +-3 deg off, its own ToF noise
    if (const char *se = std::getenv("SIM_PHYS_SEED")) {
        std::mt19937 rng(static_cast<uint32_t>(std::strtoul(se, nullptr, 10)) * 2654435761U + 12345U);
        std::uniform_real_distribution<double> u(-1.0, 1.0);
        int moved = 0;
        for (int g = 0; g < m->ngeom; ++g) {
            const char *gn = mj_id2name(m, mjOBJ_GEOM, g);
            if (!gn || std::strncmp(gn, "obstacle_", 9) != 0) continue;
            m->geom_pos[3 * g + 0] += 0.010 * u(rng);
            m->geom_pos[3 * g + 1] += 0.010 * u(rng);
            const double a = 3.0 * kPi / 180.0 * u(rng);
            mjtNum dq[4] = {std::cos(a / 2), 0, 0, std::sin(a / 2)}, q[4];
            mju_mulQuat(q, dq, m->geom_quat + 4 * g);
            mju_copy4(m->geom_quat + 4 * g, q);
            ++moved;
        }
        sx += 0.010 * u(rng); sy += 0.010 * u(rng); shd += 3.0 * u(rng);
        noise_state ^= static_cast<uint64_t>(rng()) << 32 | rng();
        std::fprintf(stderr, "[phys] seed %s: %d cubes jittered, start (%.4f, %.4f) %.1f deg\n", se, moved, sx, sy, shd);
    }
    x0 = start_x = sx; y0 = start_y = sy; psi0 = shd * kPi / 180.0;
    place_robot();
    // DC motor model tuned so a straight run reproduces the kinematic model: wheel speed u * omega0 with a
    // first-order lag of 80 ms (driven) / 150 ms (coasting) for the robot's real mass on each wheel
    double mass = 0;
    for (int b = 1; b < m->nbody; ++b) {
        int r = b;
        while (r > 0 && r != robot_body) r = m->body_parentid[r];
        if (r == robot_body) mass += m->body_mass[b];
    }
    const double rw = m->geom_size[3 * m->body_geomadr[m->jnt_bodyid[joint_l]]];
    const double J = 0.5 * mass * rw * rw + m->body_inertia[3 * m->jnt_bodyid[joint_l] + 1];
    omega0 = kMaxTicksPerS / kTicksPerRev * 2.0 * kPi;
    K_drive = J / kTauDrive;
    K_coast = J / kTauCoast;
    on = true;
    if (const char *tp = std::getenv("SIM_PHYS_TRACE")) {
        trace_fp = std::fopen(tp, "w");
        if (trace_fp) std::fprintf(trace_fp, "# %s nq %d\n", model.c_str(), m->nq);
    }
    sense();
    std::fprintf(stderr, "[phys] MuJoCo %s: %s, scene %s at (%.3f, %.3f) m %.0f deg, robot %.0f g, wheel r %.1f mm\n",
                 mj_versionString(), model.c_str(), scene_name.c_str(), sx, sy, shd, mass * 1000, rw * 1000);
    return true;
}

bool active() { return on; }

void reset() {
    if (!on) return;
    std::lock_guard<std::mutex> lk(mu);
    mj_resetData(m, d);
    place_robot();
    sense();
}
const char *scene() { return on ? scene_name.c_str() : "off"; }

void step_to(double t_s, const DriveCmd &c) {
    if (!on) return;
    std::lock_guard<std::mutex> lk(mu);
    int n = 0;
    while (d->time < t_s && n++ < 4000) {        // at most 2 s of catch-up per call
        for (int w = 0; w < 2; ++w) {
            const double om = d->qvel[dadr[w]];
            d->ctrl[w] = c.coast[w] ? -K_coast * om : K_drive * (c.u[w] * omega0 - om);
        }
        apply_servos();
        mj_step(m, d);
        if (d->time - last_sense_t >= 0.001) { sense(); last_sense_t = d->time; }   // sensors at 1 kHz
        trace_frame();
        if (std::getenv("SIM_PHYS_CONTACTS")) {   // report the robot touching the arena (not the floor), 2x per second
            static double last_report = -1;
            for (int i = 0; i < d->ncon && d->time - last_report > 0.5; ++i) {
                const int g1 = d->contact[i].geom[0], g2 = d->contact[i].geom[1];
                const bool r1 = m->body_rootid[m->geom_bodyid[g1]] == m->body_rootid[robot_body];
                const bool r2 = m->body_rootid[m->geom_bodyid[g2]] == m->body_rootid[robot_body];
                if (r1 == r2) continue;
                const char *on = mj_id2name(m, mjOBJ_GEOM, r1 ? g2 : g1), *rn = mj_id2name(m, mjOBJ_GEOM, r1 ? g1 : g2);
                if (!on || std::strstr(on, "floor") || std::strstr(on, "tile") || std::strstr(on, "line") || std::strstr(on, "marker")) continue;
                std::fprintf(stderr, "[contact] t %.2f robot %s touches %s (%.1f mm deep)\n", d->time, rn ? rn : "?", on, -d->contact[i].dist * 1000);
                last_report = d->time;
            }
        }
    }
}

double wheel_angle(int w) { return on ? d->qpos[qadr[w]] : 0.0; }
double wheel_omega(int w) { return on ? d->qvel[dadr[w]] : 0.0; }

double yaw_rate_dps() {
    if (!on) return 0;
    mjtNum v[6];
    mj_objectVelocity(m, d, mjOBJ_XBODY, robot_body, v, 1);   // body frame (mjOBJ_BODY = inertia frame, tilted 45 deg): v[2] = yaw rate
    return v[2] * 180.0 / kPi;
}

double pitch_deg() {
    if (!on) return 0;
    const mjtNum *R = d->xmat + 9 * robot_body;            // body x axis in world: (R0, R3, R6)
    return std::atan2(-R[6], R[8]) * 180.0 / kPi;
}

void pose_arena(double &x, double &y, double &hd) {
    const int q0 = m->jnt_qposadr[m->body_jntadr[robot_body]];
    x = d->qpos[q0] * 1000.0; y = d->qpos[q0 + 1] * 1000.0; hd = yaw_of(d->qpos + q0 + 3) * 180.0 / kPi;
}

void pose_fw(double &x, double &y, double &hd) {
    if (!on) { x = y = 0; hd = 90; return; }
    const int q0 = m->jnt_qposadr[m->body_jntadr[robot_body]];
    const double dx = d->qpos[q0] - x0, dy = d->qpos[q0 + 1] - y0, a = kPi / 2 - psi0;
    x = (std::cos(a) * dx - std::sin(a) * dy) * 1000.0;
    y = (std::sin(a) * dx + std::cos(a) * dy) * 1000.0;
    // continuous heading (keeps counting past +-180 deg on full turns, like the kinematic model)
    const double now = yaw_of(d->qpos + q0 + 3) - psi0;
    double step = now - hd_prev;
    while (step > kPi) step -= 2 * kPi;
    while (step < -kPi) step += 2 * kPi;
    hd_total += step;
    hd_prev = now;
    hd = 90.0 + hd_total * 180.0 / kPi;
}

int tof_mm(int i) { return (on && i >= 0 && i < 8) ? tof_cache[i] : 2600; }
int floor_color_ahead(double fwd_m) {
    if (!on) return 0;
    std::lock_guard<std::mutex> lk(mu);
    const mjtNum *R = d->xmat + 9 * robot_body, *o = d->xpos + 3 * robot_body;
    const mjtNum p[3] = {o[0] + R[0] * fwd_m, o[1] + R[3] * fwd_m, 0.03};
    const mjtNum v[3] = {0, 0, -1};
    int g = -1;
    const double r = ray(p, v, &g);
    if (r < 0 || g < 0) return 0;
    const float *c = m->geom_rgba + 4 * g;
    if (c[2] > 0.3f && c[2] > c[0] + 0.15f && c[2] > c[1] + 0.15f) return 1;
    if (c[1] > 0.3f && c[1] > c[0] + 0.15f && c[1] > c[2] + 0.15f) return 2;
    if (c[0] > 0.5f && c[0] > c[1] + 0.3f && c[0] > c[2] + 0.3f) return 3;
    return 0;
}
int floor_color_cam(double pan_deg, double tilt_deg) {
    if (!on) return 0;
    std::lock_guard<std::mutex> lk(mu);
    const mjtNum *R = d->xmat + 9 * robot_body, *o = d->xpos + 3 * robot_body;
    const double pr = pan_deg * kPi / 180.0;
    const double tr = (tilt_deg < 15.0 ? 15.0 : (tilt_deg > 75.0 ? 75.0 : tilt_deg)) * kPi / 180.0;
    // Design 3 Mars Rover Mast lens origin in robot frame: (0.0155 + 0.0185*cos(pan), 0.0185*sin(pan), 0.1585)
    const double lx = 0.0155 + 0.0185 * std::cos(pr), ly = 0.0185 * std::sin(pr), lz = 0.1585;
    const double vx = std::cos(tr) * std::cos(pr), vy = std::cos(tr) * std::sin(pr), vz = -std::sin(tr);
    const mjtNum p[3] = {
        o[0] + R[0] * lx + R[1] * ly + R[2] * lz,
        o[1] + R[3] * lx + R[4] * ly + R[5] * lz,
        o[2] + R[6] * lx + R[7] * ly + R[8] * lz,
    };
    const mjtNum v[3] = {
        R[0] * vx + R[1] * vy + R[2] * vz,
        R[3] * vx + R[4] * vy + R[5] * vz,
        R[6] * vx + R[7] * vy + R[8] * vz,
    };
    int g = -1;
    const double dist = ray(p, v, &g);
    if (dist < 0 || g < 0 || dist > 0.90) return 0;
    const double hz = p[2] + v[2] * dist;
    if (hz > 0.015) return 0;   // blocked by a wall or cube before reaching the floor!
    if (self_blocked(p, v, dist)) return 0;   // the robot's own arm / jaws in front of the lens
    const float *c = m->geom_rgba + 4 * g;
    if (c[2] > 0.3f && c[2] > c[0] + 0.15f && c[2] > c[1] + 0.15f) return 1;
    if (c[1] > 0.3f && c[1] > c[0] + 0.15f && c[1] > c[2] + 0.15f) return 2;
    if (c[0] > 0.5f && c[0] > c[1] + 0.3f && c[0] > c[2] + 0.3f) return 3;
    return 0;
}
double cam_scan_ray(double pan_deg, double rel_deg, double max_m) {
    if (!on) return max_m;
    std::lock_guard<std::mutex> lk(mu);
    const mjtNum *R = d->xmat + 9 * robot_body, *o = d->xpos + 3 * robot_body;
    const double pr = pan_deg * kPi / 180.0;
    const double ar = (pan_deg + rel_deg) * kPi / 180.0;
    const double lx = 0.0155 + 0.0185 * std::cos(pr), ly = 0.0185 * std::sin(pr);
    const double vx = std::cos(ar), vy = std::sin(ar);
    const mjtNum p[3] = {
        o[0] + R[0] * lx + R[1] * ly,
        o[1] + R[3] * lx + R[4] * ly,
        0.045,
    };
    const mjtNum v[3] = {
        R[0] * vx + R[1] * vy,
        R[3] * vx + R[4] * vy,
        0.0,
    };
    // the lens (at its height, current tilt) must see past the robot's own arm / jaws in that direction
    {
        const double tr = servo_deg_[2] * kPi / 180.0;
        const double lx2 = std::cos(tr) * std::cos(ar), ly2 = std::cos(tr) * std::sin(ar), lz2 = -std::sin(tr);
        const mjtNum lp[3] = {p[0], p[1], o[2] + R[6] * lx + R[7] * ly + R[8] * 0.1585};   // lens height 158.5 mm
        const mjtNum lv[3] = {R[0] * lx2 + R[1] * ly2 + R[2] * lz2, R[3] * lx2 + R[4] * ly2 + R[5] * lz2, R[6] * lx2 + R[7] * ly2 + R[8] * lz2};
        if (self_blocked(lp, lv, 0.30)) return 0.0;   // 0 = too close to use: the firmware ignores it
    }
    int g = -1;
    const double dist = ray(p, v, &g);
    if (dist < 0 || dist > max_m) return max_m;
    return dist;
}
double qtr_reflect(int i) { return (on && i >= 0 && i < 8) ? qtr_cache[i] : 1.0; }
void set_servo_us(int ch, uint32_t us) {
    if (ch < 0 || ch > 3 || us == 0) return;                  // 0 = PWM off: the servo stays where it is
    const double *c = kServoCal[ch];
    double u = (static_cast<double>(us) - c[2]) / (c[3] - c[2]);
    u = u < 0 ? 0 : (u > 1 ? 1 : u);
    servo_deg_[ch] = c[0] + u * (c[1] - c[0]);
}
double servo_deg(int ch) { return (ch >= 0 && ch < 4) ? servo_deg_[ch] : 0.0; }
#endif

}  // namespace phys
