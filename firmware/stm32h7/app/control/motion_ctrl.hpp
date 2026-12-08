// Motion control for the PeraBots robot.
//
// ONE file used by both the STM32 firmware and the MuJoCo trainer (sim/train/motion_bench.cpp), so the
// numbers tuned over 1000 simulated scenarios are exactly the numbers the robot runs.
//
// Layers (200 Hz, kDt = 5 ms):
//   1. moves      trapezoid profiles for move(mm) / turn(deg) with accel + brake limits (stops the nose-dive)
//   2. body loop  heading hold on the gyro, distance hold on the encoders, or line following on the QTR-8RC
//                   line_mode 0: PD on the line offset, gain-scheduled with speed
//                   line_mode 1: LQG = LQR on (offset, angle) + Kalman filter that also estimates the curve,
//                                gains scheduled over speed (table solved once in configure())
//   3. wheel loop speed control per wheel from the encoders, on top of a calibrated motor feedforward
//                   wheel_mode 0: PI         wheel_mode 1: LQR (speed error + integral, from the motor model)
//
// Units: mm, mm/s, rad, rad/s, duty -1..1 (+ = forward). Line offset y: + = line is LEFT of the robot.
#pragma once
#include "sensing.hpp"
#include <cmath>
#include <cstdint>

#include "robot_geometry.hpp"

namespace motion {

inline constexpr float kPi = 3.14159265358979f;
inline constexpr float kDt = 0.005f;   // control period (s)

struct Params {
    // geometry the code assumes (calibrate on the real robot)
    float wheel_mm = robot::kWheelMm, track_mm = robot::kTrackMm, ticks_per_rev = 1400.0f, sensor_ahead_mm = robot::kLineAheadMm;
    // motor feedforward (calibrate): duty = v / ff_vmax + sign(v) * ff_static + ff_accel * tau/vmax * a
    float ff_vmax_l = 279.0f, ff_vmax_r = 268.0f, ff_static = 0.0f, ff_accel = 1.0f;
    // motion limits
    float v_max = 180.0f, a_acc = 600.0f, a_dec = 600.0f;   // mm/s, mm/s^2
    float w_max = 2.5f, alpha_max = 15.0f;                   // rad/s, rad/s^2 (turn on the spot)
    float v_filter_hz = 25.0f;                               // wheel speed estimate low-pass
    // wheel loop
    float wheel_mode = 0;                       // 0 = PI, 1 = LQR
    float w_kp = 0.003f, w_ki = 0.03f;          // PI: duty per mm/s, duty per mm
    float wq_i = 300.0f, wr = 3e4f;             // LQR: weight on the integral (speed error weight = 1), on duty
    float motor_tau = 0.08f;                    // s, motor model for the LQR design and the feedforward
    // body loop (moves)
    float h_kp = 8.0f, h_ki = 2.0f, p_kp = 4.0f;  // heading 1/s, heading integral 1/s^2, distance 1/s
    // line loop
    float line_mode = 0;                        // 0 = PD, 1 = LQG
    float l_kp = 0.10f, l_kd = 0.005f, l_sched = 0.0f;   // PD: rad/s per mm, rad/s per mm/s, gain ~ (v/200)^sched
    float lq_e = 1.0f, lq_psi = 200.0f, lq_r = 50.0f;     // LQR weights: offset mm^2, angle rad^2, turn rate
    float kf_q = 1.0f, kf_qd = 0.01f, kf_r = 4.0f;        // Kalman: process (offset/angle), curve drift, sensor mm^2
    float slow_k = 0.02f;                       // line speed = v_max / (1 + slow_k * |offset mm|)
    float a_lat = 1500.0f;                      // LQG only: corner speed limit from the estimated curve (mm/s^2)
};

// Name table: read/write parameter files, generate firmware constants, CMA-ES vectors.
template <class P, class F> void visit(P &p, F &&f) {
    f("wheel_mm", p.wheel_mm); f("track_mm", p.track_mm); f("ticks_per_rev", p.ticks_per_rev);
    f("sensor_ahead_mm", p.sensor_ahead_mm);
    f("ff_vmax_l", p.ff_vmax_l); f("ff_vmax_r", p.ff_vmax_r); f("ff_static", p.ff_static); f("ff_accel", p.ff_accel);
    f("v_max", p.v_max); f("a_acc", p.a_acc); f("a_dec", p.a_dec); f("w_max", p.w_max); f("alpha_max", p.alpha_max);
    f("v_filter_hz", p.v_filter_hz);
    f("wheel_mode", p.wheel_mode); f("w_kp", p.w_kp); f("w_ki", p.w_ki); f("wq_i", p.wq_i); f("wr", p.wr);
    f("motor_tau", p.motor_tau);
    f("h_kp", p.h_kp); f("h_ki", p.h_ki); f("p_kp", p.p_kp);
    f("line_mode", p.line_mode); f("l_kp", p.l_kp); f("l_kd", p.l_kd); f("l_sched", p.l_sched);
    f("lq_e", p.lq_e); f("lq_psi", p.lq_psi); f("lq_r", p.lq_r);
    f("kf_q", p.kf_q); f("kf_qd", p.kf_qd); f("kf_r", p.kf_r);
    f("slow_k", p.slow_k); f("a_lat", p.a_lat);
}

// ------------------------------------------------------------------ small linear algebra (design time only)
namespace la {
template <int N> struct M {
    double a[N][N]{};
    static M eye() { M r; for (int i = 0; i < N; ++i) r.a[i][i] = 1; return r; }
};
template <int N> M<N> mul(const M<N> &x, const M<N> &y) {
    M<N> r;
    for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) for (int k = 0; k < N; ++k) r.a[i][j] += x.a[i][k] * y.a[k][j];
    return r;
}
template <int N> M<N> add(const M<N> &x, const M<N> &y) {
    M<N> r;
    for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) r.a[i][j] = x.a[i][j] + y.a[i][j];
    return r;
}
template <int N> M<N> tr(const M<N> &x) {
    M<N> r;
    for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) r.a[i][j] = x.a[j][i];
    return r;
}
template <int N> M<N> inv(M<N> x) {   // Gauss-Jordan, partial pivoting
    M<N> r = M<N>::eye();
    for (int c = 0; c < N; ++c) {
        int p = c;
        for (int i = c + 1; i < N; ++i) if (std::fabs(x.a[i][c]) > std::fabs(x.a[p][c])) p = i;
        for (int j = 0; j < N; ++j) { double t = x.a[c][j]; x.a[c][j] = x.a[p][j]; x.a[p][j] = t; t = r.a[c][j]; r.a[c][j] = r.a[p][j]; r.a[p][j] = t; }
        const double d = x.a[c][c] != 0 ? x.a[c][c] : 1e-300;
        for (int j = 0; j < N; ++j) { x.a[c][j] /= d; r.a[c][j] /= d; }
        for (int i = 0; i < N; ++i) {
            if (i == c) continue;
            const double f = x.a[i][c];
            for (int j = 0; j < N; ++j) { x.a[i][j] -= f * x.a[c][j]; r.a[i][j] -= f * r.a[c][j]; }
        }
    }
    return r;
}
// Discrete algebraic Riccati equation X = A'XA - A'XB (R + B'XB)^-1 B'XA + Q, single input,
// by the structure-preserving doubling algorithm (converges in ~20 steps even for slow integrators).
template <int N> M<N> dare(const M<N> &A, const double (&B)[N], const M<N> &Q, double R) {
    M<N> Ak = A, G, H = Q;
    for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) G.a[i][j] = B[i] * B[j] / R;
    for (int it = 0; it < 60; ++it) {
        const M<N> W = inv(add(M<N>::eye(), mul(G, H)));
        const M<N> AW = mul(Ak, W);
        const M<N> Gn = add(G, mul(mul(AW, G), tr(Ak)));
        const M<N> Hn = add(H, mul(mul(mul(tr(Ak), H), W), Ak));
        const M<N> An = mul(AW, Ak);
        double ch = 0, sz = 1e-30;
        for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) { ch += std::fabs(Hn.a[i][j] - H.a[i][j]); sz += std::fabs(Hn.a[i][j]); }
        Ak = An; G = Gn; H = Hn;
        if (ch < 1e-11 * sz) break;
    }
    return H;
}
// LQR gain K (u = -K x)
template <int N> void lqr(const M<N> &A, const double (&B)[N], const M<N> &Q, double R, double (&K)[N]) {
    const M<N> X = dare(A, B, Q, R);
    double XB[N]{}, den = R;
    for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) XB[i] += X.a[i][j] * B[j];
    for (int i = 0; i < N; ++i) den += B[i] * XB[i];
    for (int j = 0; j < N; ++j) { double s = 0; for (int i = 0; i < N; ++i) s += XB[i] * A.a[i][j]; K[j] = s / den; }
}
// Steady-state Kalman gain L (x += L (y - C x)) for y = C x + v, process noise Q, sensor noise R
template <int N> void kalman(const M<N> &A, const double (&C)[N], const M<N> &Q, double R, double (&L)[N]) {
    const M<N> P = dare(tr(A), C, Q, R);   // prior covariance (dual problem)
    double PC[N]{}, den = R;
    for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) PC[i] += P.a[i][j] * C[j];
    for (int i = 0; i < N; ++i) den += C[i] * PC[i];
    for (int i = 0; i < N; ++i) L[i] = PC[i] / den;
}
}  // namespace la

// ------------------------------------------------------------------ trapezoid profile
struct Trapezoid {   // distance d from start speed v0 (same direction), cruise vmax, accel acc, brake dec, end at rest
    float sgn = 1, v0 = 0, vpk = 0, a1 = 1, a2 = 1, t1 = 0, t2 = 0, t3 = 0, dist = 0;
    void plan(float d, float vmax, float acc, float dec, float vstart = 0) {
        sgn = d < 0 ? -1.0f : 1.0f; dist = std::fabs(d); a1 = acc; a2 = dec;
        v0 = std::fmax(0.0f, vstart * sgn);
        if (v0 * v0 / (2.0f * a2) > dist) a2 = v0 * v0 / (2.0f * std::fmax(dist, 1e-3f));   // too close: brake harder
        vpk = std::fmin(vmax, std::sqrt((2.0f * dist * a1 * a2 + a2 * v0 * v0) / (a1 + a2)));
        if (vpk < v0) vpk = v0;
        if (vpk < 1e-6f) { t1 = t2 = t3 = 0; return; }
        t1 = (vpk - v0) / a1;
        const float cruise = dist - (vpk * vpk - v0 * v0) / (2.0f * a1) - vpk * vpk / (2.0f * a2);
        t2 = t1 + (cruise > 0 ? cruise / vpk : 0.0f);
        t3 = t2 + vpk / a2;
    }
    void at(float t, float &s, float &v, float &a) const {
        if (t <= 0) { s = 0; v = v0 * sgn; a = 0; return; }
        const float d1 = v0 * t1 + 0.5f * a1 * t1 * t1;
        if (t < t1) { v = v0 + a1 * t; s = v0 * t + 0.5f * a1 * t * t; a = a1; }
        else if (t < t2) { v = vpk; s = d1 + vpk * (t - t1); a = 0; }
        else if (t < t3) { const float u = t3 - t; v = a2 * u; s = dist - 0.5f * a2 * u * u; a = -a2; }
        else { s = dist; v = 0; a = 0; }
        s *= sgn; v *= sgn; a *= sgn;
    }
};

// ------------------------------------------------------------------ sensors in, duty out
struct Sensors {
    int32_t ticks[2] = {0, 0};   // encoder totals, + = forward
    float gyro_dps = 0;          // yaw rate, CCW +
    uint16_t qtr[8] = {};        // QTR-8RC normalised 0 (white) .. 1000 (black), D1 = leftmost
    uint32_t t_us = 0;           // when the encoders were read (us, any origin); 0 = unknown: every step is kDt apart
};

// Same maths as qtr8rc::read(): weighted centre of the sensors above 100, in mm (+ = line left of centre)
inline float line_offset_mm(const uint16_t (&n)[8], bool &seen, int &wide) {
    int32_t w = 0, s = 0;
    wide = 0;
    for (int i = 0; i < 8; ++i) {
        if (n[i] > 100) { w += n[i] * (i * 1000 - 3500); s += n[i]; }
        if (n[i] > 500) ++wide;
    }
    seen = s > 300;
    return seen ? -8.0f * static_cast<float>(w) / static_cast<float>(s) / 1000.0f : 0.0f;
}

enum class Mode : uint8_t { Hold, Move, Turn, Line, Vel };

class Controller {
public:
    // ---- set up
    void configure(const Params &p) {
        P = p;
        mm_per_tick = kPi * P.wheel_mm / P.ticks_per_rev;
        lpf = kDt / (kDt + 1.0f / (2.0f * kPi * P.v_filter_hz));
        design_wheel_lqr();
        design_line_lqg();
    }
    void set_gyro_bias(float dps) { gyro_bias = dps; }
    void reset(const Sensors &s) {
        for (int w = 0; w < 2; ++w) { last_ticks[w] = s.ticks[w]; v_est[w] = 0; integ[w] = 0; acc_dl[w] = 0; }
        last_t_us = s.t_us; acc_dt = 0;
        heading = 0; dist = 0; h_int = 0; mode = Mode::Hold; hold_s = 0; hold_h = 0; t_mode = 0;
        v_line = 0; lost_t = 0; y_last = 0; yd = 0; xs[0] = xs[1] = xs[2] = 0;
        ready = true;
    }

    // ---- commands
    void hold() { mode = Mode::Hold; hold_s = dist; hold_h = heading_ref(); }
    void move(float mm) {
        prof.plan(mm, P.v_max, P.a_acc, P.a_dec, 0.5f * (v_est[0] + v_est[1]));   // carries on from the current speed
        move_scale = 1.0f;
        mode = Mode::Move; t_mode = 0; s0 = dist; h0 = heading_ref(); h_move = h0; h_int = 0;
    }
    // Steer the current move / hold by this heading offset (rad, + = left) from where it started, e.g. wall
    // centring from the side ToFs. Replaces the previous offset.
    void steer(float rad) { if (mode == Mode::Move) h0 = h_move + rad; else if (mode == Mode::Hold) hold_h = h_move + rad; }
    void stop() {   // brake from the current speed at a_dec (never a hard stop: the nose would dip), then hold
        float v0 = 0.5f * (v_est[0] + v_est[1]);
        if (v0 > P.v_max) v0 = P.v_max;
        if (v0 < -P.v_max) v0 = -P.v_max;
        move((v0 < 0 ? -1.0f : 1.0f) * v0 * v0 / (2.0f * P.a_dec));
    }
    void turn(float deg) {
        prof.plan(deg * kPi / 180.0f, P.w_max, P.alpha_max, P.alpha_max);
        mode = Mode::Turn; t_mode = 0; s0 = dist; h0 = heading_ref(); h_int = 0;
    }
    // Drive at this forward speed (mm/s) and turn rate (rad/s, + = left), like a driver: call it every tick with new
    // values (a path follower). Speed and turn rate ramp at a_acc / a_dec / alpha_max; the gyro holds the turn rate.
    // Leave with stop() (brakes to a halt) or hold().
    void velocity(float v_mm_s, float w_rad_s) {
        if (mode != Mode::Vel) {
            mode = Mode::Vel; t_mode = 0; h_int = 0;
            v_ramp = 0.5f * (v_est[0] + v_est[1]); w_ramp = 0; h_vref = heading_ref(); h_move = h_vref;
        }
        v_cmd = v_mm_s; w_cmd = w_rad_s;
    }
    void follow_line() {
        mode = Mode::Line; t_mode = 0; lost_t = 0; v_line = 0.5f * (v_est[0] + v_est[1]);
        xs[0] = xs[1] = xs[2] = 0; yd = 0; h_int = 0;
    }
    bool done() const {   // move / turn finished and settled
        if (mode == Mode::Hold) return true;
        if (mode == Mode::Line || mode == Mode::Vel) return false;
        if (t_mode <= prof.t3 + 0.05f) return false;
        if (t_mode > prof.t3 + 0.6f) return true;                         // settled as well as it will
        const bool slow = std::fabs(v_est[0]) < 15.0f && std::fabs(v_est[1]) < 15.0f;
        const float err = mode == Mode::Move ? std::fabs(s0 + prof.sgn * prof.dist - dist)                   // mm
                                             : std::fabs(h0 + prof.sgn * prof.dist - heading) * 57.3f;      // deg
        return slow && err < (mode == Mode::Move ? 4.0f : 1.0f);
    }

    // ---- telemetry
    Mode mode_now() const { return mode; }
    float heading_rad() const { return heading; }
    float distance_mm() const { return dist; }
    float line_mm() const { return y_last; }
    float line_now_mm() const { return y_now; }   // this step's QTR line offset (+ = line left of centre); valid if line_seen()
    bool line_seen() const { return seen; }
    float line_lost_s() const { return lost_t; }
    bool junction() const { return wide >= 5; }
    float curve_rate() const { return xs[2]; }
    float move_heading() const { return h_move; }   // heading the current move started with (rad)

    // ---- every kDt
    void step(const Sensors &s, float duty[2]) {
        if (!ready) reset(s);
        // measurements
        float dl[2];
        // Wheel speed over the REAL time between encoder readings. When the main loop falls behind, several steps
        // run back to back: the first sees all the ticks, the next ones none. Dividing by kDt made that 745 mm/s
        // and then 0 (the estimate read 0 most of a Trial 1 run in the simulator: the brake guard thought the robot
        // was standing). Now the ticks are summed until >= 4 ms of real time has passed.
        float dt_meas = kDt;
        if (s.t_us != 0U) {
            if (last_t_us != 0U) dt_meas = static_cast<float>(s.t_us - last_t_us) * 1e-6f;
            last_t_us = s.t_us;
        }
        acc_dt += dt_meas;
        for (int w = 0; w < 2; ++w) {
            dl[w] = static_cast<float>(s.ticks[w] - last_ticks[w]) * mm_per_tick;
            last_ticks[w] = s.ticks[w];
            acc_dl[w] += dl[w];
        }
        if (acc_dt >= 0.004f) {
            for (int w = 0; w < 2; ++w) {
                const float raw = acc_dl[w] / acc_dt;
                if (std::fabs(raw) < 1000.0f) v_est[w] += lpf * (raw - v_est[w]);   // more than the motors can do: a glitch
                acc_dl[w] = 0.0f;
            }
            acc_dt = 0.0f;
        }
        const float gyro = (s.gyro_dps - gyro_bias) * kPi / 180.0f;
        heading += gyro * kDt;
        dist += 0.5f * (dl[0] + dl[1]);
        float y = line_offset_mm(s.qtr, seen, wide);
        y_now = y;   // the line under the QTR, every mode (Trial 3 drives on lines with move() too)
        // move_scale < 1 slows a running Move along the same profile (time-warp: speed x scale, accel x scale^2);
        // the maze sets it from the centring error (slow down when off-centre, like a micromouse)
        t_mode += (mode == Mode::Move ? move_scale : 1.0f) * kDt;

        // body loop -> v, w references (+ accel feedforward)
        float v = 0, a = 0, om = 0, al = 0;
        switch (mode) {
            case Mode::Hold:
                v = P.p_kp * (hold_s - dist);
                om = heading_hold(hold_h);
                break;
            case Mode::Move: {
                float sp, vp, ap;
                prof.at(t_mode, sp, vp, ap);
                v = move_scale * vp + P.p_kp * (s0 + sp - dist); a = move_scale * move_scale * ap;
                om = heading_hold(h0);
                if (done()) { mode = Mode::Hold; hold_s = s0 + prof.sgn * prof.dist; hold_h = h0; }
                break;
            }
            case Mode::Turn: {
                float sp, vp, ap;
                prof.at(t_mode, sp, vp, ap);
                om = vp + heading_hold(h0 + sp); al = ap;
                v = P.p_kp * (s0 - dist);
                if (done()) { mode = Mode::Hold; hold_s = s0; hold_h = h0 + prof.sgn * prof.dist; }
                break;
            }
            case Mode::Line:
                line_step(y, gyro, v, a, om);
                break;
            case Mode::Vel: {
                const float dv = v_cmd - v_ramp, lv = (dv * v_ramp >= 0.0f ? P.a_acc : P.a_dec) * kDt;
                const float sv = dv > lv ? lv : (dv < -lv ? -lv : dv);
                v_ramp += sv;
                const float dw = w_cmd - w_ramp, lw = P.alpha_max * kDt;
                const float sw = dw > lw ? lw : (dw < -lw ? -lw : dw);
                w_ramp += sw;
                h_vref += w_ramp * kDt;                 // the heading the turn rate should have produced
                v = v_ramp; a = sv / kDt;
                om = w_ramp + heading_hold(h_vref); al = sw / kDt;
                break;
            }
        }
        // wheel references
        const float half = 0.5f * P.track_mm;
        const float vr[2] = {v - om * half, v + om * half}, ar[2] = {a - al * half, a + al * half};
        for (int w = 0; w < 2; ++w) duty[w] = wheel(w, vr[w], ar[w]);
        // Out of motor headroom (top speed, weak battery): give up forward speed, never steering. Keep the
        // left/right difference (heading, line) and shrink the common part until both duties fit.
        const float com = 0.5f * (duty[0] + duty[1]), dif = 0.5f * (duty[1] - duty[0]);
        if (std::fabs(com) + std::fabs(dif) > 1.0f) {
            const float c = (com < 0 ? -1.0f : 1.0f) * std::fmax(0.0f, 1.0f - std::fabs(dif));
            duty[0] = c - dif; duty[1] = c + dif;
            for (int w = 0; w < 2; ++w) duty[w] = duty[w] > 1.0f ? 1.0f : (duty[w] < -1.0f ? -1.0f : duty[w]);
        }
        last_duty[0] = duty[0]; last_duty[1] = duty[1];
        // stuck: a wheel driven hard but not turning (pushing a cube / caught on something), for 0.6 s
        stall.update(last_duty, v_est, kDt, 0.30f, 15.0f, 0.6f);
        if (mode == Mode::Hold) stall.t = 0.0f, stall.stuck = false;   // holding still against nothing is not a stall
    }

    Params P;
    float v_est[2] = {0, 0};
    float last_duty[2] = {0, 0};                // the duty sent last step
    sensing::Stall stall;                       // wheels driven but not turning (sensing.hpp)
    float Kw[2] = {0, 0};                       // wheel LQR gain (speed error, integral)
    static constexpr int kSched = 9;            // line LQG gain table over speed
    float sched_v[kSched]{}, Kl[kSched][2]{}, Ll[kSched][3]{};

private:
    float heading_ref() const { return mode == Mode::Hold ? hold_h : heading; }
    float v_cmd = 0, w_cmd = 0, v_ramp = 0, w_ramp = 0, h_vref = 0;   // Mode::Vel
    uint32_t last_t_us = 0;                                          // wheel speed over real time
    float acc_dt = 0, acc_dl[2] = {0, 0};

    float heading_hold(float target) {
        const float e = target - heading;
        h_int += e * kDt;
        if (h_int > 0.2f) h_int = 0.2f;
        if (h_int < -0.2f) h_int = -0.2f;
        return P.h_kp * e + P.h_ki * h_int;
    }

    float wheel(int w, float v_ref, float a_ref) {
        const float vmax = w == 0 ? P.ff_vmax_l : P.ff_vmax_r;
        float ff = v_ref / vmax + P.ff_accel * P.motor_tau * a_ref / vmax;
        if (std::fabs(v_ref) > 2.0f) ff += (v_ref > 0 ? 1.0f : -1.0f) * P.ff_static;
        const float e = v_ref - v_est[w];
        float fb;
        if (P.wheel_mode < 0.5f) fb = P.w_kp * e + P.w_ki * integ[w];
        else fb = Kw[0] * e + Kw[1] * integ[w];   // u = -K x with x = (v - v_ref, integral of (v - v_ref))
        float d = ff + fb;
        const bool sat = d > 1.0f || d < -1.0f;
        if (!sat || (d > 0) != (e > 0)) integ[w] += e * kDt;   // anti-windup
        if (d > 1.6f) d = 1.6f;                                  // the mixer in step() brings it to +-1
        if (d < -1.6f) d = -1.6f;
        if (std::fabs(v_ref) < 0.5f && std::fabs(d) < 0.02f && mode == Mode::Hold) d = 0.0f;   // idle: let it rest
        return d;
    }

    void line_step(float y, float gyro, float &v, float &a, float &om) {
        if (seen) { lost_t = 0; } else { lost_t += kDt; }
        const float vm = 0.5f * (v_est[0] + v_est[1]);
        const float vs = std::fmax(sched_v[0], std::fabs(v_line));
        // target speed: slow down when off the line (and for the LQG, in tight curves)
        float vt = P.v_max / (1.0f + P.slow_k * std::fabs(seen ? y : y_last));
        if (P.line_mode >= 0.5f) {
            const float kap = std::fabs(xs[2]) / std::fmax(vs, 1.0f);
            if (kap > 1e-5f) vt = std::fmin(vt, std::sqrt(P.a_lat / kap));
        }
        if (!seen && lost_t > 0.15f) vt = 0.3f * P.v_max;
        const float dv = vt - v_line, lim = (dv > 0 ? P.a_acc : P.a_dec) * kDt;
        v_line += dv > lim ? lim : (dv < -lim ? -lim : dv);
        v = v_line; a = (std::fabs(dv) > lim) ? (dv > 0 ? P.a_acc : -P.a_dec) : 0.0f;

        if (P.line_mode < 0.5f) {   // PD, gain-scheduled with speed
            const float ym = seen ? y : (y_last >= 0 ? 32.0f : -32.0f);
            const float raw = (ym - (t_mode > kDt ? y_prev : ym)) / kDt;
            yd += 0.3f * (raw - yd);
            y_prev = ym;
            const float g = std::pow(std::fmax(vs, 40.0f) / 200.0f, P.l_sched);
            om = g * (P.l_kp * ym + P.l_kd * yd);
        } else {                    // LQG: Kalman predict with gyro, update with QTR when seen
            float K[2], L[3];
            gains_at(vs, K, L);
            xs[0] += vm * kDt * xs[1] - 0.5f * vm * kDt * kDt * (gyro - xs[2]);
            xs[1] += kDt * (xs[2] - gyro);
            if (seen) {
                const float inn = y - (xs[0] + P.sensor_ahead_mm * xs[1]);
                for (int i = 0; i < 3; ++i) xs[i] += L[i] * inn;
            } else if (lost_t > 0.3f) {   // long gap: pull the estimate towards "line where last seen"
                xs[0] += 0.05f * ((y_last >= 0 ? 32.0f : -32.0f) - xs[0]);
            }
            om = xs[2] - (K[0] * xs[0] + K[1] * xs[1]);
        }
        if (seen) y_last = y;
        const float omax = 0.95f * (std::fmin(P.ff_vmax_l, P.ff_vmax_r) - std::fabs(v)) / (0.5f * P.track_mm);
        const float lim2 = std::fmax(omax, 0.5f);
        if (om > lim2) om = lim2;
        if (om < -lim2) om = -lim2;
    }

    void design_wheel_lqr() {
        const double a = std::exp(-kDt / P.motor_tau);
        const double vmax = 0.5 * (P.ff_vmax_l + P.ff_vmax_r);
        la::M<2> A, Q;
        A.a[0][0] = a; A.a[1][0] = kDt; A.a[1][1] = 1;
        const double B[2] = {(1 - a) * vmax, 0};
        Q.a[0][0] = 1; Q.a[1][1] = P.wq_i;
        double K[2];
        la::lqr(A, B, Q, P.wr, K);
        Kw[0] = static_cast<float>(K[0]); Kw[1] = static_cast<float>(K[1]);
    }

    void design_line_lqg() {
        for (int k = 0; k < kSched; ++k) {
            const double v = 40.0 + 40.0 * k;   // 40 .. 360 mm/s
            sched_v[k] = static_cast<float>(v);
            la::M<2> A2, Q2;
            A2.a[0][0] = 1; A2.a[0][1] = v * kDt; A2.a[1][1] = 1;
            const double B2[2] = {-0.5 * v * kDt * kDt, -kDt};   // input u = w - curve rate
            Q2.a[0][0] = P.lq_e; Q2.a[1][1] = P.lq_psi;
            double K[2];
            la::lqr(A2, B2, Q2, P.lq_r, K);
            Kl[k][0] = static_cast<float>(K[0]); Kl[k][1] = static_cast<float>(K[1]);   // w = curve - K x
            la::M<3> A3, Q3;
            A3.a[0][0] = 1; A3.a[0][1] = v * kDt; A3.a[1][1] = 1; A3.a[1][2] = kDt; A3.a[2][2] = 1;
            Q3.a[0][0] = P.kf_q; Q3.a[1][1] = 1e-4 * P.kf_q; Q3.a[2][2] = P.kf_qd;
            const double C[3] = {1, P.sensor_ahead_mm, 0};
            double L[3];
            la::kalman(A3, C, Q3, P.kf_r, L);
            for (int i = 0; i < 3; ++i) Ll[k][i] = static_cast<float>(L[i]);
        }
    }

    void gains_at(float v, float (&K)[2], float (&L)[3]) const {
        float f = (v - sched_v[0]) / (sched_v[1] - sched_v[0]);
        if (f < 0) f = 0;
        if (f > kSched - 1) f = kSched - 1;
        const int i = f >= kSched - 1 ? kSched - 2 : static_cast<int>(f);
        const float u = f - i;
        for (int j = 0; j < 2; ++j) K[j] = Kl[i][j] + u * (Kl[i + 1][j] - Kl[i][j]);
        for (int j = 0; j < 3; ++j) L[j] = Ll[i][j] + u * (Ll[i + 1][j] - Ll[i][j]);
    }

    float mm_per_tick = 0.1f, lpf = 0.5f, gyro_bias = 0;
    int32_t last_ticks[2] = {0, 0};
    float integ[2] = {0, 0};
    float heading = 0, dist = 0, h_int = 0;
    Mode mode = Mode::Hold;
    float hold_s = 0, hold_h = 0, s0 = 0, h0 = 0, h_move = 0, t_mode = 0;
public:
    float move_scale = 1.0f;   // 0..1: running Move speed factor (1 = as planned)
private:
    Trapezoid prof;
    bool seen = false, ready = false;
    int wide = 0;
    float v_line = 0, lost_t = 0, y_last = 0, y_prev = 0, yd = 0, y_now = 0;
    float xs[3] = {0, 0, 0};   // LQG estimate: line offset at the axle (mm), line angle (rad), curve rate (rad/s)
};

// ------------------------------------------------------------------ maze-safe spin (turn on the spot)
// The jaws reach 135 mm ahead of the wheel axle, so a spin sweeps a 130 mm-radius circle (with a block held),
// bigger than half a maze cell (119 mm to a wall face). Only the arc the jaw tip really passes must be clear:
// for a 90 deg turn that is "ahead" (fixed by backing up first) and the exit side (open by definition).
// A 180 deg turn in a dead end would sweep a side wall: plan_spin says no -> reverse out, turn at the junction.
struct Clearance { float front, left, right, back, diag_left, diag_right; };   // mm from the axle centre (ToF + offset)
struct SpinPlan { bool ok; float shift_mm; };           // shift: drive this far first (- = back up), then spin

// ToF readings (mm) -> clearances from the axle (sensor positions: ds_f x +44, sides x -30 y +-58, 45s at (39, +-44))
inline Clearance clearance_from_tof(float ds_f, float ds_l, float ds_r, float ds_b, float ds_fl45, float ds_fr45) {
    const auto &t = robot::kTof;   // sensor -> axle offsets along each beam (robot_geometry.hpp)
    auto along = [&](int i) { const float a = t[i].yaw_deg * 0.0174533f; return (t[i].x - robot::kAxleX) * std::cos(a) + t[i].y * std::sin(a); };
    return {ds_f + along(0), ds_l + along(5), ds_r + along(6), ds_b + along(7), ds_fl45 + along(1), ds_fr45 + along(2)};
}

inline SpinPlan plan_spin(float deg, const Clearance &c, float sweep_r = robot::kSpinRadiusMm, float rear_r = robot::kSpinRadiusMm,
                          float margin = 12.0f) {   // ToF noise +-4 mm + a few degrees of heading
    const float R = sweep_r + margin, Rr = rear_r + margin, a = std::fabs(deg);
    const bool back = a >= 170.0f;
    const float diag = deg > 0 ? c.diag_left : c.diag_right;
    if (a >= 30.0f && diag < R) return {false, 0};       // something in the swept corner (front-left / front-right)
    // up to 90 deg the tip only sweeps the front quarter towards the exit; past that it crosses the side walls
    // (the side ToFs sit behind the axle, so they only matter when the tip really passes the side)
    if (a > 100.0f && (c.left < R || c.right < R)) return {false, 0};
    if (a >= 80.0f && (deg > 0 ? c.right : c.left) < Rr) return {false, 0};   // the tail swings to the other side
    const float hi = c.front - R;                        // shift <= hi keeps the jaws off the front wall
    const float lo = (back ? R : Rr) - c.back;           // shift >= lo keeps the tail (or jaws) off the back wall
    if (lo > hi) return {false, 0};
    float sft = 0.0f;
    if (sft > hi) sft = hi;
    if (sft < lo) sft = lo;
    if (std::fabs(sft) > 150.0f) return {false, 0};
    return {true, sft};
}

}  // namespace motion
