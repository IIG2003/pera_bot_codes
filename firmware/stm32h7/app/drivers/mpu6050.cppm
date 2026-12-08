module;

#include <cstdint>
#include "stm32h7xx_hal.h"

export module mpu6050;

import i2c4_bus;

// =============================================================================================
// MPU-6050 (GY-521) / MPU-6500 / MPU-9250 / MPU-9255 gyro for heading — aux bus I2C4 on
// PB6 (SCL) / PB7 (SDA), header J2 pins 40 / 39, shared with the SSD1306 diagnostic OLED
// (see i2c4_bus) (next to the ToF bus PB8/PB9 on J2 42 / 41). 3.3 V + GND from J2 pins 3-6.
// AD0 low -> 0x68.
//
//   - Gyro Z only into the chip's FIFO at 200 Hz (2 B/sample): 1024 B on MPU-6050 (~2.5 s),
//     512 B on MPU-6500/9250 (~1.25 s); every sample is integrated with its exact 5 ms period.
//   - +-500 dps range, ~42 Hz DLPF. Bias calibrated at boot (robot still, 1 s) and re-tracked
//     slowly whenever the robot is stopped, so heading drift stays small over a run.
//   - Bounded: a missing / failing chip marks the gyro offline (odometry falls back to encoder
//     heading) and is re-initialised every 2 s. Never blocks the loop for long.
// =============================================================================================

export namespace mpu6050 {

inline constexpr float    kLsbPerDps   = 65.5f;    // +-500 dps
inline constexpr float    kSampleS     = 0.005f;   // 200 Hz

struct State {
    bool     ok           = false;   // Initialised and answering
    bool     calibrated   = false;
    uint8_t  who_am_i     = 0;
    float    heading_deg  = 0.0f;    // Integrated yaw (CCW positive), unwrapped
    float    rate_dps     = 0.0f;    // Last bias-corrected Z rate
    float    bias_lsb     = 0.0f;
    uint32_t samples      = 0;
    uint32_t overflows    = 0;
    uint32_t errors       = 0;
    uint32_t reinits      = 0;
};

namespace detail {
inline State st{};
inline uint32_t next_init_ms = 0U;
inline uint8_t  fails = 0U;
// Boot calibration accumulator
inline int32_t  cal_sum = 0;
inline uint16_t cal_n = 0;
inline constexpr uint8_t kAddr7 = 0x68U;
inline constexpr uint16_t kMaxBytesPerPass = 128U;   // ~3 ms at 400 kHz; the FIFO holds the rest

inline bool wr(uint8_t reg, uint8_t v) { return i2c4_bus::write(kAddr7, reg, &v, 1U); }
inline bool rd(uint8_t reg, uint8_t *d, uint16_t n) { return i2c4_bus::read(kAddr7, reg, d, n); }

inline void fifo_reset() {
    (void)wr(0x6AU, 0x04U);   // USER_CTRL: FIFO_RESET
    (void)wr(0x6AU, 0x40U);   // USER_CTRL: FIFO_EN
}

inline bool chip_init() {
    uint8_t who = 0U;
    if (!wr(0x6BU, 0x80U)) return false;            // PWR_MGMT_1: device reset
    HAL_Delay(50U);
    IWDG1->KR = 0xAAAAU;
    if (!wr(0x6BU, 0x01U)) return false;            // Clock = PLL with X gyro (stable)
    if (!rd(0x75U, &who, 1U)) return false;         // WHO_AM_I: 0x68 (6050), 0x70 (6500), 0x71 (9250), 0x73 (9255), clones 0x72/0x98
    st.who_am_i = who;
    if (who != 0x68U && who != 0x70U && who != 0x71U && who != 0x72U && who != 0x73U && who != 0x98U) return false;
    bool ok = wr(0x19U, 4U)                          // SMPLRT_DIV: 1 kHz / 5 = 200 Hz
           // CONFIG: DLPF ~42 Hz; on MPU-6500/9250 also FIFO_MODE (bit 6): stop when full instead of overwriting the
           // oldest bytes (a 2-byte sample could be split: one garbage rate before the overflow reset)
           && wr(0x1AU, who == 0x68U ? 3U : 0x43U)
           && wr(0x1BU, 0x08U)                       // GYRO_CONFIG: +-500 dps
           && wr(0x1CU, 0x00U)                       // ACCEL_CONFIG: +-2 g
           && wr(0x23U, 0x10U);                      // FIFO_EN: gyro Z only
    if (!ok) return false;
    fifo_reset();
    return true;
}
} // namespace detail

// Call once at boot with the robot still: init + 1 s bias calibration (bounded, IWDG-fed by caller)
inline void init() {
    using namespace detail;
    i2c4_bus::init();
    st = State{};
    st.ok = chip_init();
    cal_sum = 0;
    cal_n = 0;
    next_init_ms = HAL_GetTick() + 2000U;
}

// Call every main-loop pass. still = robot not moving (motors off, encoders unchanged):
// used to finish the boot calibration and to keep re-tracking the gyro bias.
inline void service(uint32_t now, bool still) {
    using namespace detail;
    if (!st.ok) {
        if (static_cast<int32_t>(now - next_init_ms) >= 0) {
            next_init_ms = now + 2000U;
            if (chip_init()) { st.ok = true; ++st.reinits; fails = 0U; }
        }
        return;
    }
    uint8_t b[2];
    if (!rd(0x72U, b, 2U)) {                         // FIFO_COUNT
        ++st.errors;
        if (++fails >= 5U) { st.ok = false; next_init_ms = now + 2000U; }
        return;
    }
    fails = 0U;
    uint16_t count = static_cast<uint16_t>((b[0] << 8U) | b[1]);
    // MPU-6050 has a 1024 B FIFO; MPU-6500 / MPU-9250 / MPU-9255 have a 512 B FIFO
    const uint16_t fifo_limit = (st.who_am_i == 0x68U) ? 1000U : 500U;
    if (count >= fifo_limit) {                       // Overflowed: restart FIFO
        ++st.overflows;
        fifo_reset();
        return;
    }
    if (count > kMaxBytesPerPass) count = kMaxBytesPerPass;   // Bounded pass; drains over the next passes
    count &= static_cast<uint16_t>(~1U);
    while (count >= 2U) {
        uint8_t d[64];
        const uint16_t n = count > sizeof(d) ? static_cast<uint16_t>(sizeof(d)) : count;
        if (!rd(0x74U, d, n)) { ++st.errors; return; }
        count = static_cast<uint16_t>(count - n);
        for (uint16_t i = 0U; i + 1U < n; i = static_cast<uint16_t>(i + 2U)) {
            const int16_t raw = static_cast<int16_t>((d[i] << 8U) | d[i + 1U]);
            ++st.samples;
            if (!st.calibrated) {                    // Boot: average 1 s of samples while still
                if (still) { cal_sum += raw; ++cal_n; }
                // never still for 3 s after power-up (bumped, rocking)? calibrate from the quiet samples instead
                // (|raw| < 3 dps): an uncalibrated gyro reports 0 and every turn runs blind
                if (!still && st.samples > 600U && raw > -200 && raw < 200) { cal_sum += raw; ++cal_n; }
                if (cal_n >= 200U) { st.bias_lsb = static_cast<float>(cal_sum) / cal_n; st.calibrated = true; }
                continue;
            }
            // slow re-track while still (~2.5 s), guarding against rocking spikes (|rate| < 2.5 dps)
            const float cur_dps = (static_cast<float>(raw) - st.bias_lsb) / kLsbPerDps;
            if (still && cur_dps > -2.5f && cur_dps < 2.5f) {
                st.bias_lsb += 0.002f * (static_cast<float>(raw) - st.bias_lsb);
            }
            st.rate_dps = (static_cast<float>(raw) - st.bias_lsb) / kLsbPerDps;
            if (!still) st.heading_deg += st.rate_dps * kSampleS;
        }
    }
}

inline void reset_heading(float deg = 0.0f) { detail::st.heading_deg = deg; }
inline State state() { return detail::st; }

} // namespace mpu6050
