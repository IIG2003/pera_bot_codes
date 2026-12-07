module;

#include <cmath>
#include <cstdint>

export module odometry;

// =============================================================================================
// On-robot odometry (no Studio needed: what the labyrinth / mission logic will use).
//   distance : encoders (x4 quadrature)          heading : MPU-6050 gyro when healthy, else encoders
// Pose: x / y in mm from the start point; heading in degrees, CCW positive, starting at 90 (= +Y,
// "up" on Studio's map). Midpoint integration. Encoder-only heading kept alongside for comparison.
// =============================================================================================

export namespace odometry {

struct Params {
    float wheel_diameter_mm = 43.8f;    // RB0003 43 x 19 mm (true diameter, matches robot_geometry.hpp)
    float wheelbase_mm      = 105.0f;   // Design 3 Slim track (wheel centres, make_option3_slim.py)
    float ticks_per_rev     = 1400.0f;  // N20 7 PPR x 50:1 x 4 (quadrature)
};

struct Pose {
    float x_mm = 0.0f, y_mm = 0.0f;
    float heading_deg = 90.0f;          // Starts facing +Y (same convention as the Studio map)
    float heading_enc_deg = 90.0f;      // Encoder-only heading (diagnostics / fallback)
    float distance_mm = 0.0f;           // Total path length
    bool  gyro = false;                 // Heading source of the last update
};

namespace detail {
inline Params p{};
inline Pose pose{};
inline bool have = false;
inline int32_t last_l = 0, last_r = 0;
inline float gyro_ref = 0.0f;           // Gyro heading at the last reset
inline constexpr float kPi = 3.14159265358979f;
}

inline void reset(int32_t left_ticks, int32_t right_ticks, float gyro_heading_deg) {
    using namespace detail;
    pose = Pose{};
    last_l = left_ticks;
    last_r = right_ticks;
    gyro_ref = gyro_heading_deg;
    have = true;
}

// Every main-loop pass: current encoder totals + gyro heading (gyro_ok false -> encoder heading)
inline void update(int32_t left_ticks, int32_t right_ticks, float gyro_heading_deg, bool gyro_ok) {
    using namespace detail;
    if (!have) { reset(left_ticks, right_ticks, gyro_heading_deg); return; }
    const float mm_per_tick = kPi * p.wheel_diameter_mm / p.ticks_per_rev;
    const float dl = static_cast<float>(left_ticks - last_l) * mm_per_tick;
    const float dr = static_cast<float>(right_ticks - last_r) * mm_per_tick;
    last_l = left_ticks;
    last_r = right_ticks;

    const float prev = pose.heading_deg;
    pose.heading_enc_deg += (dr - dl) / p.wheelbase_mm * (180.0f / kPi);
    if (gyro_ok) {
        pose.heading_deg = 90.0f + (gyro_heading_deg - gyro_ref);
    } else {
        // Keep the gyro reference consistent, so switching back doesn't jump
        pose.heading_deg += (dr - dl) / p.wheelbase_mm * (180.0f / kPi);
        gyro_ref = gyro_heading_deg - (pose.heading_deg - 90.0f);
    }
    pose.gyro = gyro_ok;

    const float d = 0.5f * (dl + dr);
    const float mid = 0.5f * (prev + pose.heading_deg) * (kPi / 180.0f);
    pose.x_mm += d * std::cos(mid);
    pose.y_mm += d * std::sin(mid);
    pose.distance_mm += std::fabs(d);
}

inline void set_params(const Params &np) { detail::p = np; }
inline Params params() { return detail::p; }
inline Pose pose() { return detail::pose; }

} // namespace odometry
