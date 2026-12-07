// motion_bench: runs the robot's motion controller (stm32h7/app/control/motion_ctrl.hpp, the same file the
// firmware uses) in MuJoCo on many randomised scenarios and scores it. Used by tune.py (CMA-ES) and to
// record runs for the 3D preview (sim/physics/preview_3d.py --replay).
//
// Every scenario randomises the robot and the world, so the tuned numbers have to work on all of them:
//   mass / payload, centre of gravity, tyre grip, each motor's strength, battery, motor lag, motor dead
//   zone, control delay, gyro bias / scale / noise, each line sensor's gain and noise, line width
// and the encoder is quantised to real ticks, the gyro is sampled, the QTR sees a real line edge.
//
// Tasks:  0 drive  move / turn / reverse / turn, judged on where it really ends up (ground truth)
//         1 curve  follow a random curvy line (arcs 120..600 mm radius), judged on offset, time, losses
//         2 grid   follow a line with 90 deg corners (like the arena): stop at the corner, turn, carry on
//
//   motion_bench serve                       read "eval <seed> <n> key=value ..." lines, answer one JSON line each
//   motion_bench eval <params> <seed> <n> [rows.csv]
//   motion_bench record <params> <kind> <seed> <out.json>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "motion_ctrl.hpp"

namespace {

std::string g_model_path = "sim/physics/perabots_d3_flat.xml";   // the robot (Design 3) on a plain floor
constexpr double kPi = 3.14159265358979;
constexpr double kTicksPerRev = 1400.0, kOmega0 = 2840.0 / 1400.0 * 2 * kPi;   // wheel rad/s at 100 % duty
constexpr double kTauNominal = 0.08;

struct Pt { double x, y; };

// ------------------------------------------------------------------ scenario
struct Scenario {
    int kind = 0;
    uint64_t seed = 0;
    double mass_k = 1, cog_dx = 0, cog_dz = 0, mu = 1, torsion_k = 1;
    double gain[2] = {1, 1}, batt = 1, tau = kTauNominal, deadzone = 0.04;
    int delay_sub = 0;   // actuation delay in 0.5 ms physics steps
    double gyro_delay = 0.006;   // s: the firmware reads the MPU-6050 through its FIFO, a few ms late
    double gyro_bias = 0, gyro_scale = 1, gyro_noise = 0.1;
    double qtr_gain[8] = {1, 1, 1, 1, 1, 1, 1, 1}, qtr_noise = 30, line_w = 0.020;
    // tasks
    double moves[4] = {0, 0, 0, 0};          // drive: mm, deg, mm, deg
    std::vector<Pt> track;                   // line: polyline (m)
    std::vector<int> corner_turn;            // grid: +1 left / -1 right at each corner
    double start_dy = 0, start_dpsi = 0;
    double ideal_len = 0;
    bool carry = false;                      // a 40 g block held in the jaws (moves the CoG forward)
    // maze turn (kind 3): cell type 0 L-left, 1 L-right, 2 T, 3 dead end; robot near the cell centre facing +x
    int cell = 0;
    double turn_deg = 0, cell_x = 0, start_dx = 0;
};

Scenario make_scenario(int kind, uint64_t seed) {
    std::mt19937_64 r(seed * 0x9E3779B97F4A7C15ULL + 12345);
    auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(r); };
    auto N = [&](double s) { return std::normal_distribution<double>(0, s)(r); };
    Scenario s;
    s.kind = kind; s.seed = seed;
    s.mass_k = U(0.94, 1.08);          // build spread (wiring, glue, battery brand)
    s.carry = U(0, 1) < 0.35;          // a 40 g block held in the jaws
    s.cog_dx = U(-0.008, 0.002);       // m, CoG shift fore/aft (it sits 5 mm behind the axle: further forward = on its nose)
    s.cog_dz = U(-0.006, 0.010);
    s.mu = U(0.5, 1.2);                // tyre grip: dusty board .. clean rubber
    s.torsion_k = U(0.6, 1.5);
    s.gain[0] = U(0.88, 1.05); s.gain[1] = U(0.88, 1.05) * 0.96;   // the right motor is weaker on average
    s.batt = U(0.90, 1.04);
    s.tau = U(0.06, 0.11);
    s.deadzone = U(0.02, 0.08);
    s.delay_sub = static_cast<int>(U(0, 5));
    s.gyro_bias = N(1.0); s.gyro_scale = U(0.98, 1.02); s.gyro_noise = U(0.05, 0.2);
    s.gyro_delay = U(0.003, 0.012);
    for (double &g : s.qtr_gain) g = U(0.75, 1.1);
    s.qtr_noise = U(10, 60);
    s.line_w = U(0.018, 0.025);
    s.start_dy = U(-0.008, 0.008); s.start_dpsi = U(-8, 8) * kPi / 180;

    if (kind == 3) {
        s.cell = static_cast<int>(U(0, 4));
        s.cell_x = 20.0 + s.cell;                       // the test cells (tune.py adds them to the model)
        s.turn_deg = s.cell == 0 ? 90 : s.cell == 1 ? -90 : s.cell == 2 ? (U(0, 1) < 0.5 ? 90 : -90) : (U(0, 1) < 0.5 ? 180 : -180);
        s.start_dx = 0.119 - 0.091 - U(0.005, 0.060);   // drove up until the front (91 mm ahead of the origin) is 5..60 mm from the wall s.start_dy = U(-0.008, 0.008); s.start_dpsi = U(-4, 4) * kPi / 180;
    } else if (kind == 0) {
        s.moves[0] = U(200, 700) * (U(0, 1) < 0.2 ? -1 : 1);
        s.moves[1] = U(45, 180) * (U(0, 1) < 0.5 ? -1 : 1);
        s.moves[2] = U(150, 500) * (U(0, 1) < 0.4 ? -1 : 1);
        s.moves[3] = U(30, 120) * (U(0, 1) < 0.5 ? -1 : 1);
    } else {
        // track starts 6 cm behind the robot's sensor bar, heading +x
        double x = -0.03, y = 0, h = 0, len = 0;
        s.track.push_back({x, y});
        auto straight = [&](double L) {
            const int n = std::max(1, static_cast<int>(L / 0.005));
            for (int i = 0; i < n; ++i) { x += std::cos(h) * L / n; y += std::sin(h) * L / n; s.track.push_back({x, y}); }
            len += L;
        };
        if (kind == 1) {
            straight(0.15);
            while (len < 2.2) {
                if (U(0, 1) < 0.35) { straight(U(0.1, 0.35)); continue; }
                const double R = U(0.12, 0.6), ang = U(30, 120) * kPi / 180 * (U(0, 1) < 0.5 ? -1 : 1);
                const int n = std::max(2, static_cast<int>(R * std::fabs(ang) / 0.005));
                for (int i = 0; i < n; ++i) {
                    h += ang / n;
                    x += std::cos(h) * R * std::fabs(ang) / n; y += std::sin(h) * R * std::fabs(ang) / n;
                    s.track.push_back({x, y});
                }
                len += R * std::fabs(ang);
            }
            straight(0.15);
        } else {
            straight(U(0.25, 0.5));
            for (int c = 0; c < 3; ++c) {
                const int t = U(0, 1) < 0.5 ? 1 : -1;
                s.corner_turn.push_back(t);
                h += t * kPi / 2;
                straight(U(0.25, 0.5));
            }
        }
        s.ideal_len = len;
    }
    return s;
}

// distance (m) from p to the track polyline, searching segments hint-back .. hint+fwd; hint = nearest segment
double track_dist(const std::vector<Pt> &tr, double px, double py, int &hint, int win_back, int win_fwd) {
    double best = 1e9;
    int bi = hint;
    const int lo = std::max(0, hint - win_back), hi = std::min(static_cast<int>(tr.size()) - 2, hint + win_fwd);
    for (int i = lo; i <= hi; ++i) {
        const double ax = tr[i].x, ay = tr[i].y, bx = tr[i + 1].x, by = tr[i + 1].y;
        const double vx = bx - ax, vy = by - ay, L2 = vx * vx + vy * vy;
        double t = L2 > 0 ? ((px - ax) * vx + (py - ay) * vy) / L2 : 0;
        t = t < 0 ? 0 : (t > 1 ? 1 : t);
        const double dx = px - (ax + t * vx), dy = py - (ay + t * vy), d = dx * dx + dy * dy;
        if (d < best) { best = d; bi = i; }
    }
    hint = bi;
    return std::sqrt(best);
}

// ------------------------------------------------------------------ one physics world per thread
struct World {
    mjModel *m = nullptr;
    mjData *d = nullptr;
    int robot = -1, qadr[2], dadr[2], site_qtr[8], site_tof[8], wheel_geom[2], q0 = 0;
    std::vector<char> is_wall;   // per geom: a maze test-cell wall (name tc_...)
    double mass0 = 0, ipos0[3], inertia0[3], fric0[2][3], J_nom = 0;

    explicit World(const mjModel *src) {
        m = mj_copyModel(nullptr, src);
        d = mj_makeData(m);
        robot = mj_name2id(m, mjOBJ_BODY, "robot");
        q0 = m->jnt_qposadr[m->body_jntadr[robot]];
        const char *jn[2] = {"wheel_left", "wheel_right"};
        double mass = 0;
        for (int b = 1; b < m->nbody; ++b) {
            int r = b;
            while (r > 0 && r != robot) r = m->body_parentid[r];
            if (r == robot) mass += m->body_mass[b];
        }
        for (int w = 0; w < 2; ++w) {
            const int j = mj_name2id(m, mjOBJ_JOINT, jn[w]);
            qadr[w] = m->jnt_qposadr[j]; dadr[w] = m->jnt_dofadr[j];
            wheel_geom[w] = m->body_geomadr[m->jnt_bodyid[j]];
            for (int k = 0; k < 3; ++k) fric0[w][k] = m->geom_friction[3 * wheel_geom[w] + k];
        }
        const int jl = mj_name2id(m, mjOBJ_JOINT, "wheel_left");
        const double rw = m->geom_size[3 * wheel_geom[0]];
        J_nom = 0.5 * mass * rw * rw + m->body_inertia[3 * m->jnt_bodyid[jl] + 1];
        char nm[16];
        for (int i = 0; i < 8; ++i) { std::snprintf(nm, sizeof nm, "qtr%d", i + 1); site_qtr[i] = mj_name2id(m, mjOBJ_SITE, nm); }
        for (int i = 0; i < 8; ++i) { std::snprintf(nm, sizeof nm, "tof%d", i + 1); site_tof[i] = mj_name2id(m, mjOBJ_SITE, nm); }
        is_wall.assign(m->ngeom, 0);
        for (int g = 0; g < m->ngeom; ++g) { const char *n = mj_id2name(m, mjOBJ_GEOM, g); if (n && std::strncmp(n, "tc_", 3) == 0) is_wall[g] = 1; }
        mass0 = m->body_mass[robot];
        for (int k = 0; k < 3; ++k) { ipos0[k] = m->body_ipos[3 * robot + k]; inertia0[k] = m->body_inertia[3 * robot + k]; }
    }
    ~World() { mj_deleteData(d); mj_deleteModel(m); }

    void apply(const Scenario &s) {
        // robot (+ the block in the jaws: 40 g at x 110 mm, z 50 mm) -> one mass, CoG, inertia (parallel axis)
        const double mr = mass0 * s.mass_k, cx = ipos0[0] + s.cog_dx, cz = ipos0[2] + s.cog_dz;
        const double mb = s.carry ? 0.040 : 0.0, bx = 0.085, bz = 0.050;   // block between Design 3's jaws
        const double M = mr + mb, gx = (mr * cx + mb * bx) / M, gz = (mr * cz + mb * bz) / M;
        const double ax = cx - gx, az = cz - gz, ex = bx - gx, ez = bz - gz;
        m->body_mass[robot] = M;
        m->body_ipos[3 * robot + 0] = gx;
        m->body_ipos[3 * robot + 2] = gz;
        // (inertia kept in its principal frame: add the shift terms to the matching diagonal, a close approximation)
        m->body_inertia[3 * robot + 0] = inertia0[0] * s.mass_k + mr * az * az + mb * ez * ez;
        m->body_inertia[3 * robot + 1] = inertia0[1] * s.mass_k + mr * (ax * ax + az * az) + mb * (ex * ex + ez * ez);
        m->body_inertia[3 * robot + 2] = inertia0[2] * s.mass_k + mr * ax * ax + mb * ex * ex;
        for (int w = 0; w < 2; ++w) {
            m->geom_friction[3 * wheel_geom[w] + 0] = s.mu;
            m->geom_friction[3 * wheel_geom[w] + 1] = fric0[w][1] * s.torsion_k;
        }
        mj_setConst(m, d);
    }
};

// ------------------------------------------------------------------ run one scenario
struct Result {
    int kind = 0;
    uint64_t seed = 0;
    bool finished = false, tipped = false;
    double time = 0, pos_err = 0, head_err = 0, rms = 0, max_off = 0, lost = 0, max_pitch = 0, progress = 0;
    double cost = 0;
    int hits = 0;                 // maze turn: control steps with the robot touching a wall
    double hit_mm = 0;            // deepest touch
    bool planned_ok = true, reversed = false;
};

bool g_naive_turns = false;       // maze turn test: spin where you stand (the old way) instead of plan_spin

struct Frame { double t, q[9]; };

Result run(World &W, const Scenario &s, const motion::Params &P, std::vector<Frame> *rec = nullptr) {
    mjModel *m = W.m;
    mjData *d = W.d;
    W.apply(s);
    mj_resetData(m, d);
    // start pose: line tasks put the sensor bar over the line with a small offset / angle error
    const double psi0 = s.kind == 0 ? 0 : s.start_dpsi;
    double x0 = s.kind == 0 ? 0 : -0.041 * std::cos(psi0), y0 = s.kind == 0 ? 0 : s.start_dy - 0.041 * std::sin(psi0);
    if (s.kind == 3) { x0 = s.cell_x + s.start_dx; y0 = s.start_dy; }   // maze turn: near the test cell's centre
    d->qpos[W.q0 + 0] = x0; d->qpos[W.q0 + 1] = y0; d->qpos[W.q0 + 2] = 0.0005;
    d->qpos[W.q0 + 3] = std::cos(psi0 / 2); d->qpos[W.q0 + 6] = std::sin(psi0 / 2);
    mj_forward(m, d);
    for (int i = 0; i < 600; ++i) { d->ctrl[0] = d->ctrl[1] = 0; mj_step(m, d); }
    for (int w = 0; w < 2; ++w) { d->qpos[W.qadr[w]] = 0; d->qvel[W.dadr[w]] = 0; }
    d->time = 0;
    mj_forward(m, d);

    std::mt19937_64 rng(s.seed ^ 0xA5A5A5A5ULL);
    std::normal_distribution<double> nrm(0, 1);
    const double K_drive = W.J_nom / s.tau, K_coast = W.J_nom / 0.15;

    auto yaw_of = [&]() {
        const mjtNum *q = d->qpos + W.q0 + 3;
        return std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
    };
    auto pitch_of = [&]() {
        const mjtNum *R = d->xmat + 9 * W.robot;
        return std::atan2(-R[6], R[8]) * 180.0 / kPi;
    };
    std::deque<double> yaw_hist;   // body yaw rate per physics step (newest last), for the gyro delay
    auto record_yaw = [&]() {
        mjtNum v[6];
        mj_objectVelocity(m, d, mjOBJ_XBODY, W.robot, v, 1);   // XBODY = body frame (BODY would be the tilted inertia frame)
        yaw_hist.push_back(v[2]);
        if (yaw_hist.size() > 64) yaw_hist.pop_front();
    };
    auto sense = [&](motion::Sensors &S) {
        for (int w = 0; w < 2; ++w) S.ticks[w] = static_cast<int32_t>(std::floor(d->qpos[W.qadr[w]] / (2 * kPi) * kTicksPerRev));
        // the gyro as the firmware sees it: the rate from gyro_delay ago (yaw_hist is filled every physics step)
        const int lag = std::min<int>(static_cast<int>(yaw_hist.size()) - 1, static_cast<int>(s.gyro_delay / m->opt.timestep));
        const double rate = yaw_hist.empty() ? 0.0 : yaw_hist[yaw_hist.size() - 1 - lag];
        S.gyro_dps = static_cast<float>(rate * 180.0 / kPi * s.gyro_scale + s.gyro_bias + s.gyro_noise * nrm(rng));
        for (int i = 0; i < 8; ++i) {
            double dark = 0;
            if (!s.track.empty()) {
                const mjtNum *p = d->site_xpos + 3 * W.site_qtr[i];
                int hint = 0;   // whole track (crossings and corners must be seen too)
                const double best = track_dist(s.track, p[0], p[1], hint, 0, static_cast<int>(s.track.size()));
                dark = std::clamp(0.5 + (0.5 * s.line_w - best) / 0.003, 0.0, 1.0);
            }
            const double n = 1000.0 * dark * s.qtr_gain[i] + s.qtr_noise * nrm(rng);
            S.qtr[i] = static_cast<uint16_t>(std::clamp(n, 0.0, 1000.0));
        }
    };

    motion::Controller C;
    C.configure(P);
    motion::Sensors S;
    sense(S);
    // gyro calibration like the firmware: average 100 samples standing still
    double gb = 0;
    for (int i = 0; i < 100; ++i) gb += s.gyro_bias + s.gyro_noise * nrm(rng);
    C.set_gyro_bias(static_cast<float>(gb / 100));
    C.reset(S);

    Result res;
    res.kind = s.kind; res.seed = s.seed;
    const int sub = static_cast<int>(std::lround(motion::kDt / m->opt.timestep));
    struct Cmd { double t, u[2]; };
    std::deque<Cmd> q;
    double applied[2] = {0, 0};
    // one control period of physics: the duty takes effect after the actuation delay, the motor model per 0.5 ms
    auto advance = [&](const float du[2]) {
        q.push_back({d->time + s.delay_sub * m->opt.timestep, {du[0], du[1]}});
        for (int k = 0; k < sub; ++k) {
            while (!q.empty() && q.front().t <= d->time + 1e-9) { applied[0] = q.front().u[0]; applied[1] = q.front().u[1]; q.pop_front(); }
            for (int w = 0; w < 2; ++w) {
                const double u = applied[w], om = d->qvel[W.dadr[w]];
                if (u == 0.0) { d->ctrl[w] = -K_coast * om; continue; }   // both driver inputs low: coast
                const double mag = std::max(0.0, (std::fabs(u) - s.deadzone) / (1.0 - s.deadzone));
                d->ctrl[w] = K_drive * ((u > 0 ? mag : -mag) * s.gain[w] * s.batt * kOmega0 - om);
            }
            mj_step(m, d);
            record_yaw();
        }
    };

    // task state
    int phase = 0, corner = 0, track_hint = 0;
    double sum_sq = 0;
    long n_samp = 0;
    double t_limit = 0, junction_cool = 0;
    // maze turn: ToF (one ray per sensor, like the VL53L0X's centre) -> clearances -> plan_spin
    auto tof_mm = [&](int i) {
        const mjtNum *p = d->site_xpos + 3 * W.site_tof[i], *R = d->site_xmat + 9 * W.site_tof[i];
        const mjtNum v[3] = {R[0], R[3], R[6]};
        const mjtByte groups[mjNGROUP] = {1, 0, 0, 0, 0, 0};
        int g = -1;
        const mjtNum r = mj_ray(m, d, p, v, groups, 1, W.robot, &g, nullptr);
        return (r >= 0 && r < 2.0) ? static_cast<float>(r * 1000) : 2000.0f;
    };
    int tstate = 0, replans = 0;
    double open_at = 0;    // reversing out: distance when both side ToFs first saw open space
    bool opened = false;
    double t_wait = 0.15;
    const int root = m->body_rootid[W.robot];
    if (s.kind == 3) {
        t_limit = 12.0;
    } else if (s.kind == 0) {
        double total = 0;
        for (int i = 0; i < 4; ++i) total += (i % 2 == 0) ? std::fabs(s.moves[i]) / std::max(50.0f, P.v_max) : std::fabs(s.moves[i]) * kPi / 180 / std::max(0.5f, P.w_max);
        t_limit = 3.0 * total + 6.0;
        C.move(static_cast<float>(s.moves[0]));
    } else {
        t_limit = 3.0 * s.ideal_len / 0.2 + 8.0;
        C.follow_line();
    }
    // grid mission: at a junction -> creep forward to put the axle over the corner, turn 90, follow again
    enum { kFollow, kCreep, kTurn, kAfter } gstate = kFollow;

    double frame_t = 0;
    float duty[2] = {0, 0};
    while (d->time < t_limit) {
        sense(S);
        C.step(S, duty);
        advance(duty);
        if (rec && std::getenv("MB_DEBUG") && static_cast<long>(std::lround(d->time / motion::kDt)) % 10 == 0)
            std::printf("t %5.2f mode %d hd %7.1f true %7.1f v %6.1f %6.1f duty %5.2f %5.2f line %5.1f seen %d\n", d->time,
                        static_cast<int>(C.mode_now()), C.heading_rad() * 180 / kPi, yaw_of() * 180 / kPi, C.v_est[0], C.v_est[1],
                        duty[0], duty[1], C.line_mm(), C.line_seen());
        const double pitch = pitch_of();
        res.max_pitch = std::max(res.max_pitch, std::fabs(pitch));
        if (std::fabs(pitch) > 20) { res.tipped = true; break; }
        if (rec && d->time >= frame_t) {
            Frame f;
            f.t = d->time;
            for (int k = 0; k < 7; ++k) f.q[k] = d->qpos[W.q0 + k];
            f.q[7] = d->qpos[W.qadr[0]]; f.q[8] = d->qpos[W.qadr[1]];
            rec->push_back(f);
            frame_t += 1.0 / 60.0;
        }

        if (s.kind == 3) {
            for (int i = 0; i < d->ncon; ++i) {
                const int g1 = d->contact[i].geom[0], g2 = d->contact[i].geom[1];
                const bool hit = (W.is_wall[g1] && m->body_rootid[m->geom_bodyid[g2]] == root) ||
                                 (W.is_wall[g2] && m->body_rootid[m->geom_bodyid[g1]] == root);
                if (hit) {
                    if (!res.hits && std::getenv("MB_DEBUG"))
                        std::printf("first touch t %.2f: %s - %s (%.1f mm) state %d\n", d->time, mj_id2name(m, mjOBJ_GEOM, g1) ? mj_id2name(m, mjOBJ_GEOM, g1) : "?",
                                    mj_id2name(m, mjOBJ_GEOM, g2) ? mj_id2name(m, mjOBJ_GEOM, g2) : "?", -d->contact[i].dist * 1000, tstate);
                    ++res.hits; res.hit_mm = std::max(res.hit_mm, -d->contact[i].dist * 1000);
                }
            }
            if (tstate == 0 && d->time >= t_wait) {             // standing still: measure and plan
                if (g_naive_turns) { C.turn(static_cast<float>(s.turn_deg)); tstate = 2; }
                else {
                    const motion::Clearance c = motion::clearance_from_tof(tof_mm(0), tof_mm(5), tof_mm(6), tof_mm(7), tof_mm(1), tof_mm(2));
                    const motion::SpinPlan pl = motion::plan_spin(static_cast<float>(s.turn_deg), c);
                    if (std::getenv("MB_DEBUG")) std::printf("plan t %.2f: clear F %.0f L %.0f R %.0f B %.0f -> ok %d shift %.0f\n", d->time, c.front, c.left, c.right, c.back, pl.ok, pl.shift_mm);
                    if (pl.ok) {
                        if (std::fabs(pl.shift_mm) > 1) { C.move(pl.shift_mm); tstate = 1; }
                        else { C.turn(static_cast<float>(s.turn_deg)); tstate = 2; }
                    } else if (replans++ < 2) {                // no room (dead end): reverse out, look again
                        res.planned_ok = false; res.reversed = true;
                        C.move(-800); tstate = 3; opened = false;
                    } else break;
                }
            } else if (tstate == 1 && C.done()) { C.turn(static_cast<float>(s.turn_deg)); tstate = 2; }
            else if (tstate == 3) {
                // the side ToFs sit 38 mm behind the axle: once both see open space, back up 100 mm more so the
                // jaws clear the corridor's wall ends, then stop and plan again
                const float l = tof_mm(5), r = tof_mm(6);
                if (l < 250 && r < 250) C.steer(-0.012f * std::clamp(0.5f * (l - r), -25.0f, 25.0f));   // centre between the walls (up to 17 deg)
                else C.steer(0);
                if (!opened && l > 300 && r > 300) { opened = true; open_at = C.distance_mm(); }
                if (std::getenv("MB_DEBUG") && static_cast<long>(std::lround(d->time / motion::kDt)) % 20 == 0)
                    std::printf("rev t %.2f l %.0f r %.0f dist %.0f open_at %.0f x %.3f\n", d->time, l, r, C.distance_mm(), open_at, d->qpos[W.q0]);
                if ((opened && open_at - C.distance_mm() > 100) || C.done()) {
                    C.stop(); tstate = 4;
                }
            } else if (tstate == 4 && C.done()) { tstate = 0; t_wait = d->time + 0.1; }
            else if (tstate == 2 && C.done()) {
                const double t_end = d->time + 0.3;
                while (d->time < t_end) { sense(S); C.step(S, duty); advance(duty); }
                res.finished = true;
                break;
            }
        } else if (s.kind == 0) {
            if (C.done()) {
                ++phase;
                if (phase >= 4) {
                    // settle 0.3 s, then judge against the ideal end pose
                    double t_end = d->time + 0.3;
                    while (d->time < t_end) { sense(S); C.step(S, duty); advance(duty); }
                    res.finished = true;
                    break;
                }
                if (phase % 2 == 0) C.move(static_cast<float>(s.moves[phase]));
                else C.turn(static_cast<float>(s.moves[phase]));
            }
        } else {
            const double ax = d->qpos[W.q0], ay = d->qpos[W.q0 + 1];
            const double off = track_dist(s.track, ax, ay, track_hint, 30, 120);
            res.progress = static_cast<double>(track_hint) / (s.track.size() - 1);
            const bool following = s.kind == 1 || gstate == kFollow || gstate == kAfter;
            if (following) { sum_sq += off * off; ++n_samp; res.max_off = std::max(res.max_off, off); }
            if (C.line_lost_s() > 0 && following) res.lost += motion::kDt;
            if (off > 0.12 || C.line_lost_s() > 1.5) break;    // left the line for good
            if (track_hint >= static_cast<int>(s.track.size()) - 12) { res.finished = true; break; }
            if (s.kind == 2) {
                junction_cool -= motion::kDt;
                if (gstate == kAfter && junction_cool <= 0) gstate = kFollow;
                if (gstate == kFollow && C.junction() && corner < static_cast<int>(s.corner_turn.size()) && C.distance_mm() > 60) {
                    C.move(P.sensor_ahead_mm); gstate = kCreep;
                } else if (gstate == kCreep && C.done()) {
                    C.turn(90.0f * s.corner_turn[corner]); gstate = kTurn;
                } else if (gstate == kTurn && C.done()) {
                    ++corner; C.follow_line(); gstate = kAfter; junction_cool = 0.4;
                }
            }
        }
    }
    res.time = d->time;

    if (s.kind == 3) {
        double dh = yaw_of() - (psi0 + s.turn_deg * kPi / 180);
        while (dh > kPi) dh -= 2 * kPi;
        while (dh < -kPi) dh += 2 * kPi;
        res.head_err = std::fabs(dh) * 180 / kPi;
        res.cost = 500.0 * (res.hits > 0) + 20.0 * res.hit_mm + 3.0 * res.head_err + 5.0 * res.time;
        if (!res.finished) res.cost += 300;
    } else if (s.kind == 0) {
        // ideal end pose from the commanded moves (true geometry)
        double x = 0, y = 0, h = 0;
        for (int i = 0; i < 4; ++i) {
            if (i % 2 == 0) { x += std::cos(h) * s.moves[i] / 1000; y += std::sin(h) * s.moves[i] / 1000; }
            else h += s.moves[i] * kPi / 180;
        }
        res.pos_err = std::hypot(d->qpos[W.q0] - x, d->qpos[W.q0 + 1] - y) * 1000;
        double dh = yaw_of() - h;
        while (dh > kPi) dh -= 2 * kPi;
        while (dh < -kPi) dh += 2 * kPi;
        res.head_err = std::fabs(dh) * 180 / kPi;
        double ideal_t = 0;
        for (int i = 0; i < 4; ++i) ideal_t += (i % 2 == 0) ? std::fabs(s.moves[i]) / 250.0 : std::fabs(s.moves[i]) * kPi / 180 / 3.0;
        res.cost = res.pos_err + 3.0 * res.head_err + 12.0 * std::max(0.0, res.time - ideal_t);
        if (!res.finished) res.cost += 300;
    } else {
        res.rms = n_samp ? std::sqrt(sum_sq / n_samp) * 1000 : 0;
        res.max_off *= 1000;
        const double ideal_t = s.ideal_len / 0.25;
        res.cost = 3.0 * res.rms + 0.5 * res.max_off + 15.0 * std::max(0.0, res.time - ideal_t) + 100.0 * res.lost;
        if (!res.finished) res.cost += 300 + 700 * (1 - res.progress);
    }
    if (res.max_pitch > 4) res.cost += 4.0 * (res.max_pitch - 4) * (res.max_pitch - 4);
    if (res.tipped) res.cost += 1000;
    return res;
}

// ------------------------------------------------------------------ batch
const mjModel *g_model = nullptr;

std::vector<Result> run_batch(const motion::Params &P, uint64_t seed0, int n, int kinds_mask = 7) {
    std::vector<int> kinds;
    for (int k = 0; k < 4; ++k) if (kinds_mask & (1 << k)) kinds.push_back(k);
    std::vector<Result> out(n);
    std::atomic<int> next{0};
    const int nt = std::max(1u, std::thread::hardware_concurrency());
    std::vector<std::thread> th;
    for (int t = 0; t < nt; ++t)
        th.emplace_back([&] {
            World W(g_model);
            for (int i; (i = next++) < n;) {
                const Scenario s = make_scenario(kinds[i % kinds.size()], seed0 + i);
                out[i] = run(W, s, P);
            }
        });
    for (auto &t : th) t.join();
    return out;
}

double aggregate(std::vector<Result> rs) {   // mean + mean of the worst 10 % (robustness)
    double sum = 0;
    for (auto &r : rs) sum += r.cost;
    std::sort(rs.begin(), rs.end(), [](const Result &a, const Result &b) { return a.cost > b.cost; });
    const int k = std::max<int>(1, static_cast<int>(rs.size()) / 10);
    double worst = 0;
    for (int i = 0; i < k; ++i) worst += rs[i].cost;
    return sum / rs.size() + 0.5 * worst / k;
}

std::string summary_json(const std::vector<Result> &rs) {
    struct Acc { int n = 0, fin = 0, tip = 0, hit = 0, rev = 0; double cost = 0, pos = 0, head = 0, rms = 0, maxo = 0, time = 0, pitch = 0, lost = 0; std::vector<double> pos_v, rms_v; };
    Acc a[4];
    for (const auto &r : rs) {
        Acc &x = a[r.kind];
        ++x.n; x.fin += r.finished; x.tip += r.tipped; x.hit += r.hits > 0; x.rev += r.reversed; x.cost += r.cost; x.pos += r.pos_err; x.head += r.head_err;
        x.rms += r.rms; x.maxo += r.max_off; x.time += r.time; x.pitch += r.max_pitch; x.lost += r.lost;
        x.pos_v.push_back(r.pos_err); x.rms_v.push_back(r.rms);
    }
    auto p95 = [](std::vector<double> v) { if (v.empty()) return 0.0; std::sort(v.begin(), v.end()); return v[static_cast<size_t>(0.95 * (v.size() - 1))]; };
    std::ostringstream o;
    o << "{\"score\":" << aggregate(rs) << ",\"n\":" << rs.size();
    const char *names[4] = {"drive", "curve", "grid", "turn"};
    for (int k = 0; k < 4; ++k) {
        const Acc &x = a[k];
        if (!x.n) continue;
        o << ",\"" << names[k] << "\":{\"n\":" << x.n << ",\"finished\":" << x.fin << ",\"tipped\":" << x.tip
          << ",\"cost\":" << x.cost / x.n << ",\"pos_err_mm\":" << x.pos / x.n << ",\"pos_err_p95\":" << p95(x.pos_v)
          << ",\"head_err_deg\":" << x.head / x.n << ",\"rms_mm\":" << x.rms / x.n << ",\"rms_p95\":" << p95(x.rms_v)
          << ",\"max_off_mm\":" << x.maxo / x.n << ",\"time_s\":" << x.time / x.n << ",\"max_pitch\":" << x.pitch / x.n
          << ",\"lost_s\":" << x.lost / x.n << ",\"wall_hits\":" << x.hit << ",\"reversed_out\":" << x.rev << "}";
    }
    o << "}";
    return o.str();
}

bool set_param(motion::Params &P, const std::string &key, float val) {
    bool ok = false;
    motion::visit(P, [&](const char *n, float &v) { if (key == n) { v = val; ok = true; } });
    return ok;
}

motion::Params load_params(const std::string &path) {
    motion::Params P;
    std::ifstream f(path);
    if (!f) { std::fprintf(stderr, "cannot read %s\n", path.c_str()); std::exit(2); }
    std::string line;
    while (std::getline(f, line)) {
        if (const auto h = line.find('#'); h != std::string::npos) line.resize(h);
        const auto e = line.find('=');
        if (e == std::string::npos) continue;
        std::string k = line.substr(0, e);
        k.erase(std::remove_if(k.begin(), k.end(), ::isspace), k.end());
        if (!set_param(P, k, std::stof(line.substr(e + 1)))) std::fprintf(stderr, "unknown parameter %s\n", k.c_str());
    }
    return P;
}
}  // namespace

int main(int argc, char **argv) {
    if (const char *e = std::getenv("MOTION_MODEL")) g_model_path = e;
    char err[1000] = "";
    mjModel *m = mj_loadXML(g_model_path.c_str(), nullptr, err, sizeof err);
    if (!m) { std::fprintf(stderr, "cannot load %s: %s (run from the repo root)\n", g_model_path.c_str(), err); return 2; }
    if (const char *e = std::getenv("MB_DT")) m->opt.timestep = std::atof(e);   // e.g. 0.001 for fast training
    g_model = m;
    const std::string cmd = argc > 1 ? argv[1] : "";

    if (cmd == "names") {
        motion::Params P;
        motion::visit(P, [](const char *n, float &v) { std::printf("%s %g\n", n, v); });
        return 0;
    }
    if (cmd == "serve") {   // eval <seed> <n> [kinds=7] key=value ...
        std::string line;
        while (std::getline(std::cin, line)) {
            std::istringstream is(line);
            std::string w;
            uint64_t seed = 0;
            int n = 0, kinds = 7;
            is >> w >> seed >> n;
            if (w != "eval") { std::cout << "{\"error\":\"bad command\"}" << std::endl; continue; }
            motion::Params P;
            while (is >> w) {
                const auto e = w.find('=');
                if (e == std::string::npos) continue;
                const std::string k = w.substr(0, e);
                if (k == "kinds") kinds = std::stoi(w.substr(e + 1));
                else set_param(P, k, std::stof(w.substr(e + 1)));
            }
            std::cout << summary_json(run_batch(P, seed, n, kinds)) << std::endl;
        }
        return 0;
    }
    if (cmd == "eval" && argc >= 5) {
        const motion::Params P = load_params(argv[2]);
        const auto rs = run_batch(P, std::strtoull(argv[3], nullptr, 10), std::atoi(argv[4]));
        std::cout << summary_json(rs) << std::endl;
        if (argc >= 6) {
            std::ofstream f(argv[5]);
            f << "kind,seed,finished,tipped,cost,time_s,pos_err_mm,head_err_deg,rms_mm,max_off_mm,lost_s,max_pitch_deg\n";
            for (const auto &r : rs)
                f << r.kind << ',' << r.seed << ',' << r.finished << ',' << r.tipped << ',' << r.cost << ',' << r.time << ','
                  << r.pos_err << ',' << r.head_err << ',' << r.rms << ',' << r.max_off << ',' << r.lost << ',' << r.max_pitch << '\n';
        }
        return 0;
    }
    if (cmd == "turns" && argc >= 5) {   // maze turn test: turns <params> <n> <naive 0|1> [rows.csv]
        g_naive_turns = std::atoi(argv[4]) != 0;
        const motion::Params P = load_params(argv[2]);
        const auto rs = run_batch(P, 7000000, std::atoi(argv[3]), 8);
        std::cout << summary_json(rs) << std::endl;
        if (argc >= 6) {
            std::ofstream f(argv[5]);
            f << "seed,cell,finished,wall_hit_steps,deepest_mm,head_err_deg,time_s,reversed_out\n";
            for (const auto &r : rs) f << r.seed << ',' << make_scenario(3, r.seed).cell << ',' << r.finished << ',' << r.hits << ','
                                       << r.hit_mm << ',' << r.head_err << ',' << r.time << ',' << r.reversed << '\n';
        }
        return 0;
    }
    if (cmd == "record" && argc >= 6) {
        g_naive_turns = std::getenv("MB_NAIVE") != nullptr;
        const motion::Params P = load_params(argv[2]);
        const Scenario s = make_scenario(std::atoi(argv[3]), std::strtoull(argv[4], nullptr, 10));
        World W(g_model);
        std::vector<Frame> fr;
        const Result r = run(W, s, P, &fr);
        std::ofstream f(argv[5]);
        f << "{\"kind\":" << s.kind << ",\"seed\":" << s.seed << ",\"line_w\":" << s.line_w
          << ",\"result\":{\"finished\":" << r.finished << ",\"tipped\":" << r.tipped << ",\"time_s\":" << r.time
          << ",\"pos_err_mm\":" << r.pos_err << ",\"head_err_deg\":" << r.head_err << ",\"rms_mm\":" << r.rms
          << ",\"max_off_mm\":" << r.max_off << ",\"max_pitch_deg\":" << r.max_pitch << ",\"cost\":" << r.cost << "}";
        f << ",\"world\":{\"mass_k\":" << s.mass_k << ",\"cog_dx_mm\":" << s.cog_dx * 1000 << ",\"grip\":" << s.mu
          << ",\"motor_l\":" << s.gain[0] << ",\"motor_r\":" << s.gain[1] << ",\"battery\":" << s.batt << "}";
        f << ",\"walls\":[";
        bool first = true;
        for (int g = 0; g < W.m->ngeom; ++g)
            if (W.is_wall[g] && s.kind == 3 && std::fabs(W.m->geom_pos[3 * g] - s.cell_x) < 0.4) {
                f << (first ? "" : ",") << "[" << W.m->geom_pos[3 * g] << "," << W.m->geom_pos[3 * g + 1] << "," << W.m->geom_pos[3 * g + 2]
                  << "," << W.m->geom_size[3 * g] << "," << W.m->geom_size[3 * g + 1] << "," << W.m->geom_size[3 * g + 2] << "]";
                first = false;
            }
        f << "],\"hits\":" << r.hits << ",\"carry\":" << s.carry << ",\"turn_deg\":" << s.turn_deg;
        f << ",\"moves\":[" << s.moves[0] << "," << s.moves[1] << "," << s.moves[2] << "," << s.moves[3] << "]";
        f << ",\"track\":[";
        for (size_t i = 0; i < s.track.size(); ++i) f << (i ? "," : "") << "[" << s.track[i].x << "," << s.track[i].y << "]";
        f << "],\"frames\":[";
        for (size_t i = 0; i < fr.size(); ++i) {
            f << (i ? "," : "") << "[" << fr[i].t;
            for (double v : fr[i].q) f << "," << v;
            f << "]";
        }
        f << "]}\n";
        std::printf("recorded %zu frames, %s, cost %.1f -> %s\n", fr.size(), r.finished ? "finished" : "NOT finished", r.cost, argv[5]);
        return 0;
    }
    std::fprintf(stderr, "usage: motion_bench names | serve | eval <params> <seed> <n> [rows.csv] | record <params> <kind 0..2> <seed> <out.json>\n");
    return 2;
}
