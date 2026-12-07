// Drive-train and world models for stm32_sim.
//
// Both models take EXACTLY the same input, decoded from the firmware's pins in one place (decode_drive):
//   STBY (PD12), IN1/IN2 (PD8/PD9 left, PD10/PD11 right), PWM duty (TIM4 CCR3 / CCR4 over ARR+1)
//   -> u[w] = sign * duty (right motor x 0.96, real N20s never match), coast[w] when the motor is off.
// and both give the firmware the same thing back: wheel ticks at 1400 per wheel turn, forward positive.
//
//   kinematic (default)  the original first-order model: wheel speed follows u with tau 80 ms (coast 150 ms)
//   MuJoCo (SIM_PHYS=1)   rigid-body physics: the robot from the CAD on the official arena (sim/physics/
//                         perabots.xml); a DC motor torque model per wheel, tuned so the straight-line
//                         response equals the kinematic model; turning, slip, bumps, sensors from physics
#pragma once
#include <cstdint>

namespace phys {

constexpr double kTicksPerRev  = 1400.0;   // 7 PPR x 50:1 x 4 (quadrature)
constexpr double kMaxTicksPerS = 2840.0;   // wheel speed at 100 % duty (~28 cm/s)
constexpr double kRightFactor  = 0.96;     // right motor weaker
constexpr double kTauDrive = 0.08, kTauCoast = 0.15;   // s
constexpr double kPi = 3.14159265358979;

struct DriveCmd {
    double u[2] = {0, 0};          // signed duty x motor factor, -1..1 (+ = forward)
    bool   coast[2] = {true, true};
};

// Pins -> command. The one place both models get their input from.
inline DriveCmd decode_drive(uint32_t gpiod_odr, uint32_t ccr_left, uint32_t ccr_right, uint32_t arr) {
    DriveCmd c;
    const bool stby = gpiod_odr & (1U << 12);
    for (int w = 0; w < 2; ++w) {
        const bool in1 = gpiod_odr & (1U << (w == 0 ? 8 : 10)), in2 = gpiod_odr & (1U << (w == 0 ? 9 : 11));
        double duty = (w == 0 ? ccr_left : ccr_right) / (arr + 1.0);
        if (duty > 1.0) duty = 1.0;
        const double sgn = (!stby || in1 == in2) ? 0.0 : (in2 ? 1.0 : -1.0);
        c.u[w] = sgn * duty * (w == 1 ? kRightFactor : 1.0);
        c.coast[w] = (sgn == 0.0);
    }
    return c;
}

// The original kinematic wheel model (unchanged maths), one step of dt seconds.
inline void kinematic_step(double tps[2], double ticks[2], const DriveCmd &c, double dt) {
    for (int w = 0; w < 2; ++w) {
        const double target = c.u[w] * kMaxTicksPerS;
        const double tau = c.coast[w] ? kTauCoast : kTauDrive;
        tps[w] += (target - tps[w]) * (dt / tau < 1.0 ? dt / tau : 1.0);
        ticks[w] += tps[w] * dt;
    }
}

// Ground truth of the kinematic model: matches active PB_DESIGN (Design 4: 89 mm, Design 3: 105 mm) with 3 % turn scrub.
#if defined(PB_DESIGN) && PB_DESIGN == 4
constexpr double kTrueWheelMm = 43.8, kTrueBaseMm = 89.0, kTurnScrub = 0.97;
#else
constexpr double kTrueWheelMm = 43.8, kTrueBaseMm = 105.0, kTurnScrub = 0.97;
#endif
inline void kinematic_pose(double &x, double &y, double &hd, double &yaw_dps, const double tps[2], double dt) {
    const double mm_per_tick = kPi * kTrueWheelMm / kTicksPerRev;
    const double vl = tps[0] * mm_per_tick, vr = tps[1] * mm_per_tick;
    yaw_dps = (vr - vl) / kTrueBaseMm * kTurnScrub * 180.0 / kPi;
    const double v = 0.5 * (vl + vr), mid = (hd + 0.5 * yaw_dps * dt) * kPi / 180.0;
    x += v * dt * __builtin_cos(mid);
    y += v * dt * __builtin_sin(mid);
    hd += yaw_dps * dt;
}

// ---------------------------------------------------------------- MuJoCo world (phys_mujoco.cpp)
bool init();                       // reads SIM_PHYS / SIM_PHYS_MODEL / SIM_PHYS_SCENE / SIM_PHYS_POSE; true = physics on
bool active();
void reset();                      // back to the start pose, everything at rest (tests)
void step_to(double t_s, const DriveCmd &c);   // advance physics to firmware time t_s with this command
double wheel_angle(int w);         // rad, + = forward (encoder ticks = angle / 2pi x 1400)
double wheel_omega(int w);         // rad/s
double yaw_rate_dps();             // body z rate (what the MPU-6050 gyro sees)
double pitch_deg();                // body pitch, + = nose down
void pose_fw(double &x_mm, double &y_mm, double &hd_deg);   // in the firmware's frame: start = (0, 0, 90 deg)
void pose_arena(double &x_mm, double &y_mm, double &hd_deg);
int tof_mm(int i);                 // ToF1..8 (i = 0..7): nearest hit in a 25 deg cone, 2600 = nothing in range
double qtr_reflect(int i);         // D1..D8 (i = 0..7): 0 = black .. 1 = white floor under the sensor
int floor_color_ahead(double fwd_m);   // stand-in for the camera: floor colour this far ahead of the robot origin: 0 none/black/white, 1 blue, 2 green, 3 red
int floor_color_cam(double pan_deg, double tilt_deg);  // true 3D Mars Rover Mast raycast (respects walls!): 0 other, 1 blue, 2 green, 3 red
double cam_scan_ray(double pan_deg, double rel_deg, double max_m); // 3D optical obstacle ray from panned mast (sees matte-black cubes up to max_m!)
const char *scene();
// servo pulse (us) the firmware wrote to TIM3 CCR1/2, TIM2 CCR2/1: 0 Lift, 1 Grip, 2 CamTilt, 3 CamPan (0 = off)
void set_servo_us(int ch, uint32_t us);
double servo_deg(int ch);          // the angle that pulse means (the firmware's servo calibration)

}  // namespace phys
