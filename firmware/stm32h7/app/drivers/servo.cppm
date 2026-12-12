module;

#include <cstdint>
#include "stm32h7xx_hal.h"   // the simulator has its own (TIM2 / TIM3 modelled: the arm moves in the 3D view)

export module servo;

// =============================================================================================
// 4-Channel 50 Hz Hardware PWM Servo Driver for Option 2: Mars Rover (STM32H743VIT6)
//
// Contiguous 4-pin header block on DevEBox J2 (signal + GND; 5 V from dedicated servo buck):
//   Ch 0: Lift    (MG90S Backhoe Boom)   -> PB4  (TIM3_CH1, AF2, J2-38)
//   Ch 1: Grip    (MG90S Optimus Hand)   -> PB5  (TIM3_CH2, AF2, J2-37)
//   Ch 2: CamTilt (SG90  Mastcam-Z Tilt) -> PB3  (TIM2_CH2, AF1, J2-36)
//   Ch 3: CamPan  (SG90  Mastcam-Z Pan)  -> PA15 (TIM2_CH1, AF1, J2-35)
//
// Timing: APB1 timer clock = 240 MHz -> PSC = 239 (1 MHz = 1 us/tick), ARR = 19999 (20.0 ms = 50 Hz).
// Smooth slew-rate limiting prevents simultaneous 5 V buck current spikes and mechanical jerk.
// Safe on macOS SIL (PB_SIM): runs full angle/pulse/slew state machine without touching hardware regs.
// =============================================================================================

export namespace servo {

enum class Channel : uint8_t {
    Lift    = 0,  // Design 3 29 mm Backhoe 4-bar boom: -48 deg (floor grab) .. +62 deg (stowed inward)
    Grip    = 1,  // Optimus 12T->20T jaws: 10 deg (closed 21.6 mm) .. 60 deg (open 57.6 mm)
    CamTilt = 2,  // Mastcam-Z vertical tilt: 0 deg (ahead) .. 75 deg (floor)
    CamPan  = 3,  // Mastcam-Z horizontal pan: -90 deg (right) .. +90 deg (left)
    Count   = 4
};

struct Cal {
    float    deg_min;
    float    deg_max;
    uint16_t us_min;
    uint16_t us_max;
    float    slew_dps;    // max angular speed (deg/s) to prevent current spikes
    bool     invert;
};

// Default calibration for KATI (Design 4). Fine-tune on the bench once assembled (plans/parts_and_parameters.md).
// Slope: 10.56 us per servo degree for every channel (MG90S RB0057 / SG90 clones sweep ~180 deg over ~550-2450 us;
// the MG90S datasheet's 1-2 ms = +-90 is the conservative minimum). Each joint's range is centred on 1500 us:
// fit the horn while the servo holds 1500 us with the joint at the middle of its range (lift +7, jaws 35, tilt 37.5,
// pan 0), so the defaults hold for any servo with the standard slope. The old values (lift 550-2350 for 110 deg,
// 16 us/deg) would have swung a real MG90S ~170 deg, past the floor-grab pose into the robot.
inline constexpr Cal kDefaultCal[4] = {
    // Lift: -48 (floor grab, 12.4 mm clear) .. +62 (stow), MG90S: 110 deg x 10.56 = 1162 us around 1500
    {-48.0f,  62.0f,  919U, 2081U, 180.0f, false},
    // Grip: jaws 10 (closed 21.6 mm) .. 60 (open 57.6 mm); 12T->20T (1.67x) -> 83.3 deg of servo = 880 us around 1500
    { 10.0f,  60.0f, 1060U, 1940U, 240.0f, false},
    // CamTilt: 0 (ahead) .. 75 (floor), SG90: 75 deg x 10.56 = 792 us around 1500
    {  0.0f,  75.0f, 1104U, 1896U, 260.0f, false},
    // CamPan: -90 (right) .. +90 (left), SG90 (clamped +-90 deg to protect camera cable!)
    {-90.0f,  90.0f,  550U, 2450U, 360.0f, false},
};

struct State {
    // Boot stowed (+62 deg) + closed (10 deg)
    float    target_deg[4]  = {62.0f, 10.0f, 34.0f, 0.0f};
    float    current_deg[4] = {62.0f, 10.0f, 34.0f, 0.0f};
    uint16_t pulse_us[4]    = {2081U, 1060U, 1463U, 1500U};
    bool     enabled        = false;
};

namespace detail {
inline Cal      cal[4] = {kDefaultCal[0], kDefaultCal[1], kDefaultCal[2], kDefaultCal[3]};
inline State    st{};
inline uint32_t last_ms = 0U;
inline uint16_t ov_us[4]{};   // bench calibration: raw pulse width override (us), 0 = off (see set_override_us)
// Power management (12 Dec 2026: the robot's supply pulsed; four servos jumping at once at power-on and servos straining
// at a hold pose were the biggest software-controlled loads):
//  - staggered start: a channel only gets its pulse kArmGapMs after the previous one, so at most one servo surges at a time
//  - idle off: when nothing needs the arm (set_hold(false)) a servo that has been at its target for kIdleOffMs gets no
//    pulse at all (an unpowered servo draws ~0; a stalled one stops straining). Any new target wakes it (staggered too).
inline constexpr uint32_t kArmGapMs  = 300U;
inline constexpr uint32_t kIdleOffMs = 10000U;  // 10 s: a run that starts soon after boot (auto-start, bench) still finds every servo powered
inline bool     armed[4]{};      // has had its first pulse since init
inline bool     off[4]{};        // idle: pulse switched off
inline uint32_t still_since[4]{};
inline uint32_t gate_ms = 0U;    // earliest time the next channel may switch on
inline bool     hold = true;     // true: keep every servo powered (a run is active)

inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline uint16_t deg_to_us(uint8_t ch, float deg) {
    const Cal &c = cal[ch];
    const float d = clampf(deg, c.deg_min, c.deg_max);
    float u = (c.deg_max > c.deg_min) ? ((d - c.deg_min) / (c.deg_max - c.deg_min)) : 0.5f;
    if (c.invert) u = 1.0f - u;
    const float us = static_cast<float>(c.us_min) + u * static_cast<float>(c.us_max - c.us_min);
    return static_cast<uint16_t>(clampf(us, 500.0f, 2500.0f));
}

#ifndef PB_SIM
inline void gpio_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af) {
    port->MODER   = (port->MODER   & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    port->OTYPER &= ~(1U << pin);
    port->PUPDR  &= ~(3U << (pin * 2U));
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    volatile uint32_t &afr = (pin < 8U) ? port->AFR[0] : port->AFR[1];
    const uint32_t sh = (pin & 7U) * 4U;
    afr = (afr & ~(0xFU << sh)) | (af << sh);
}

inline void timer_50hz_init(TIM_TypeDef *tim) {
    tim->CR1   = 0U;
    tim->PSC   = 239U;      // 240 MHz / 240 = 1 MHz (1 us per count)
    tim->ARR   = 19999U;    // 20,000 us = 50 Hz
    tim->CCR1  = 0U;
    tim->CCR2  = 0U;
    tim->CCMR1 = (6U << 4U) | TIM_CCMR1_OC1PE | (6U << 12U) | TIM_CCMR1_OC2PE;
    tim->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    tim->EGR   = TIM_EGR_UG;
    tim->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
}
#endif

inline void write_hw(uint8_t ch, uint16_t us) {
    st.pulse_us[ch] = us;
    // also in the simulator: stm32_sim models TIM2 / TIM3 and moves the arm and camera joints from these pulses
    const uint32_t v = (st.enabled && armed[ch] && !off[ch]) ? static_cast<uint32_t>(us) : 0U;
    switch (ch) {
        case 0U: TIM3->CCR1 = v; break;  // PB4  Lift
        case 1U: TIM3->CCR2 = v; break;  // PB5  Grip
        case 2U: TIM2->CCR2 = v; break;  // PB3  CamTilt
        case 3U: TIM2->CCR1 = v; break;  // PA15 CamPan
        default: break;
    }
}
} // namespace detail

inline void init(uint32_t now_ms = 0U) {
    using namespace detail;
    st = State{};
    st.enabled = true;
    last_ms = now_ms;
    for (uint8_t i = 0U; i < 4U; ++i) { armed[i] = false; off[i] = false; still_since[i] = now_ms; }
    gate_ms = now_ms + 100U;   // first servo 100 ms after init, then one every kArmGapMs (see service)
#ifndef PB_SIM
    RCC->AHB4ENR  |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN;
    RCC->APB1LENR |= RCC_APB1LENR_TIM2EN | RCC_APB1LENR_TIM3EN;
    (void)RCC->APB1LENR;

    gpio_af(GPIOB,  4U, 2U); // PB4  = TIM3_CH1 (Lift)
    gpio_af(GPIOB,  5U, 2U); // PB5  = TIM3_CH2 (Grip)
    gpio_af(GPIOB,  3U, 1U); // PB3  = TIM2_CH2 (CamTilt)
    gpio_af(GPIOA, 15U, 1U); // PA15 = TIM2_CH1 (CamPan)

    timer_50hz_init(TIM3);
    timer_50hz_init(TIM2);
#endif
    for (uint8_t i = 0U; i < 4U; ++i) {
        write_hw(i, deg_to_us(i, st.current_deg[i]));
    }
}

// Bench calibration (tools/kati_check "Servos" tab): hold a channel at a raw pulse width, bypassing the angle model and
// the slew limit (the tool ramps it). 0 releases the channel back to the normal controller. Hard-limited to 500..2500 us.
// Keep every servo powered (true while a run needs the arm and camera) or let idle ones switch off (false).
inline void set_hold(bool h) { detail::hold = h; }

// Bit i set = servo i is getting pulses right now (telemetry: idle-off and the staggered start show as 0).
inline uint8_t active_mask() {
    uint8_t m = 0U;
    for (uint8_t i = 0U; i < 4U; ++i)
        if (detail::st.enabled && detail::armed[i] && !detail::off[i]) m = static_cast<uint8_t>(m | (1U << i));
    return m;
}

inline void set_override_us(uint8_t ch, uint16_t us) {
    if (ch >= 4U) return;
    detail::ov_us[ch] = (us == 0U) ? 0U : static_cast<uint16_t>(detail::clampf(static_cast<float>(us), 500.0f, 2500.0f));
}

inline void set_target(Channel ch, float deg) {
    const uint8_t i = static_cast<uint8_t>(ch);
    if (i >= 4U) return;
    detail::st.target_deg[i] = detail::clampf(deg, detail::cal[i].deg_min, detail::cal[i].deg_max);
}

inline void set_immediate(Channel ch, float deg) {
    const uint8_t i = static_cast<uint8_t>(ch);
    if (i >= 4U) return;
    const float d = detail::clampf(deg, detail::cal[i].deg_min, detail::cal[i].deg_max);
    detail::st.target_deg[i]  = d;
    detail::st.current_deg[i] = d;
    detail::write_hw(i, detail::deg_to_us(i, d));
}

// Call periodically from the main loop (or 200 Hz tick) for smooth slew-limited servo motion
inline void service(uint32_t now_ms) {
    using namespace detail;
    const uint32_t dt_ms = now_ms - last_ms;
    if (dt_ms == 0U) return;
    last_ms = now_ms;
    const float dt = (dt_ms > 100U) ? 0.1f : (static_cast<float>(dt_ms) * 0.001f);
    // one channel may switch on per kArmGapMs: first-time arming at boot, then waking from idle-off
    auto may_switch_on = [&](uint8_t i) -> bool {
        if (static_cast<int32_t>(now_ms - gate_ms) < 0) return false;
        gate_ms = now_ms + kArmGapMs;
        armed[i] = true; off[i] = false; still_since[i] = now_ms;
        return true;
    };
    for (uint8_t i = 0U; i < 4U; ++i) {
        if (ov_us[i] != 0U) {                                  // calibration tool owns this channel: always powered
            armed[i] = true; off[i] = false; still_since[i] = now_ms;
            write_hw(i, ov_us[i]);
            continue;
        }
        const bool want_move = st.target_deg[i] != st.current_deg[i];
        if (!armed[i] || off[i]) {
            // not powered: wait for its turn (boot), or stay off until the arm is needed / gets a new target
            if (!armed[i] || hold || want_move) (void)may_switch_on(i);
            if (!armed[i] || off[i]) { write_hw(i, deg_to_us(i, st.current_deg[i])); continue; }
        }
        const float err = st.target_deg[i] - st.current_deg[i];
        const float step = cal[i].slew_dps * dt;
        if (err > step)       st.current_deg[i] += step;
        else if (err < -step) st.current_deg[i] -= step;
        else                  st.current_deg[i]  = st.target_deg[i];
        if (want_move) still_since[i] = now_ms;
        else if (!hold && (now_ms - still_since[i]) >= kIdleOffMs) off[i] = true;   // idle: stop powering it
        write_hw(i, deg_to_us(i, st.current_deg[i]));
    }
}

// Every servo has had its first pulse and none is still moving (or it is idle-off at its target).
inline bool all_settled() {
    for (uint8_t i = 0U; i < 4U; ++i) {
        if (!detail::armed[i]) return false;
        const float e = detail::st.target_deg[i] - detail::st.current_deg[i];
        if (e > 0.5f || e < -0.5f) return false;
    }
    return true;
}

inline bool at_target(Channel ch, float tol_deg = 1.5f) {
    const uint8_t i = static_cast<uint8_t>(ch);
    if (i >= 4U) return true;
    const float e = detail::st.target_deg[i] - detail::st.current_deg[i];
    return (e >= -tol_deg) && (e <= tol_deg);
}

inline void detach_all() {
    detail::st.enabled = false;
    for (uint8_t i = 0U; i < 4U; ++i) detail::write_hw(i, 0U);
}

inline void enable_all() {
    detail::st.enabled = true;
    for (uint8_t i = 0U; i < 4U; ++i) detail::write_hw(i, detail::deg_to_us(i, detail::st.current_deg[i]));
}

inline const State &state() { return detail::st; }

// ---- High-level Design 3: Ultra-Slim 124 mm Mars Rover competition presets ------------------
inline void lift_floor()  { set_target(Channel::Lift, -48.0f); } // Floor pickup (jaws 12.4 mm above ground; OPEN -> 0 mm3 ds_f hit)
inline void lift_short()  { set_target(Channel::Lift, -30.0f); } // Short lift (+19.5 mm ground clear)
inline void lift_carry()  { set_target(Channel::Lift, -20.0f); } // Competition block carry (+24 mm clear, under cam FOV)
inline void lift_high()   { set_target(Channel::Lift,  45.0f); } // High clearance (+54.5 mm, clears ds_f even closed)
inline void lift_stowed() { set_target(Channel::Lift,  62.0f); } // Tight inward stow (+59.6 mm, 184.5 mm length, 0 mm3 ds_f hit)

inline void grip_closed() { set_target(Channel::Grip,  10.0f); } // Compact 37 mm outer width (pair with lift >= +45 deg to clear ds_f!)
inline void grip_travel() { set_target(Channel::Grip,  46.0f); } // Block width (50 mm inner gap, clears ds_f cone)
inline void grip_block()  { set_target(Channel::Grip,  44.0f); } // Firm grip on 50 mm Cube / Ø50 mm Cylinder
inline void grip_open()   { set_target(Channel::Grip,  60.0f); } // Wide funnel (57.6 mm inner gap, 73 mm outer, 0 mm3 ds_f cone hit)

// Safe verified compound poses (both verified 0.0 mm3 ds_f 25-deg laser-cone blockage!)
inline void pose_stowed()      { lift_stowed(); grip_closed(); } // Trials 1 & 2 default (184.5 mm, 190 mm spin dia, zero snag)
inline void pose_ready_grab()  { lift_floor();  grip_open();   } // Trial 3 ready-to-grab (12.4 mm clear, 73 mm wide, ds_f clear!)
inline void pose_carry_block() { lift_carry();  grip_block();  } // Carrying captured 50 mm Cube / Cylinder
// Travel pose for Trials 1 & 2 (the team's "safe stand"): arm down, jaws wide open. The stowed arm sits in front of
// the lens (28 % of the forward view, 55 % of the floor view blocked); this pose blocks 4 % / 23 %. Same spin circle
// (the rear body corners set it), 7 mm shorter in front, all 8 ToF cones clear (CAD ray check, 7 Dec).
inline void pose_travel()      { lift_floor();  grip_open();   }

inline void tilt_ahead()  { set_target(Channel::CamTilt,  0.0f); }
inline void tilt_far()    { set_target(Channel::CamTilt, 34.0f); } // Arena / piece scan
inline void tilt_line()   { set_target(Channel::CamTilt, 50.0f); } // Floor tile ROI (Red/Blue/Green/Black/White)

inline void pan_left()    { set_target(Channel::CamPan,  90.0f); }
inline void pan_center()  { set_target(Channel::CamPan,   0.0f); }
inline void pan_right()   { set_target(Channel::CamPan, -90.0f); }

} // namespace servo
