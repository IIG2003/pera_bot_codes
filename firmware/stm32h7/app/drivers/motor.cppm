module;

#include <cstdint>
#include "stm32h7xx.h"

export module motor;

// =============================================================================================
// TB6612FNG + 2x GA12-N20 (RB0267) drive train — STM32H743 port of the ESP32 motor test sketch.
//
// All on header J2, one block (pins 7-16) + one pair (19-20); 3.3 V / GND on J2 pins 3-6:
//   J2-8  PD8  AIN1     J2-7  PD9  AIN2
//   J2-10 PD10 BIN1     J2-9  PD11 BIN2
//   J2-12 PD12 STBY     J2-11 PD13 (spare)
//   J2-14 PD14 PWMA (TIM4_CH3, 20 kHz)    J2-13 PD15 PWMB (TIM4_CH4)
//   J2-16 PC6  Left enc C1 (TIM8_CH1)     J2-15 PC7  Left enc C2 (TIM8_CH2)
//   (J2-17/18 PC9/PC8 = on-board microSD: leave free)
//   J2-20 PA8  Right enc C1 (TIM1_CH1)    J2-19 PA9  Right enc C2 (TIM1_CH2)
//
// Differences from the ESP32 sketch (same commands / semantics otherwise):
//   - Encoders: hardware quadrature (x4, every edge, zero CPU) instead of A-rising interrupts (x1).
//     -> 4x the ticks per revolution.
//   - Motor output updated in a 1 kHz TIM6 interrupt: SD-card / I2C stalls in the main loop
//     never touch the motors.
//   - Slew limit (full scale in ~130 ms): no instant 0->255 current spikes (battery brownouts).
//   - Fail-safe: no drive command / keepalive for 1 s -> stop. Call stop() before an OTA.
// =============================================================================================

export namespace motor {

inline constexpr int      kPwmMax        = 255;    // Command scale (same as the ESP32 sketch)
inline constexpr int      kTurnSlowDelta = 70;     // Inner wheel slower by this ('a' / 'd')
inline constexpr int      kTurnFastDelta = 60;     // Outer wheel faster by this
inline constexpr uint32_t kCmdTimeoutMs  = 1000U;  // Fail-safe stop without commands
inline constexpr int      kSlewPerMs     = 2;      // PWM units per 1 ms tick
inline constexpr uint32_t kArr           = 11999U; // 240 MHz / 12000 = 20 kHz PWM

struct Telemetry {
    int32_t  left_ticks  = 0;
    int32_t  right_ticks = 0;
    int16_t  left_pwm    = 0;   // Applied (after slew), -255..255
    int16_t  right_pwm   = 0;
    int16_t  base        = 160;
    char     mode        = 'x';
    uint32_t failsafe_stops = 0;
};

namespace detail {
inline volatile int      base_speed   = 160;
inline volatile char     mode         = 'x';
inline volatile int      target_l     = 0, target_r = 0;   // Commanded (-255..255)
inline volatile int      applied_l    = 0, applied_r = 0;  // After slew (ISR)
inline volatile int32_t  ticks_l      = 0, ticks_r   = 0;  // Extended 32-bit counts (ISR)
inline volatile uint32_t ms           = 0;                 // 1 kHz tick count
inline volatile uint32_t last_cmd_ms  = 0;
inline volatile uint32_t failsafe     = 0;
inline volatile bool     zero_req     = false;
inline uint16_t          last_cnt_l   = 0, last_cnt_r = 0;

inline void gpio_out(GPIO_TypeDef *p, uint32_t pin) {
    p->MODER = (p->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
    p->OTYPER &= ~(1U << pin);
}
inline void gpio_af(GPIO_TypeDef *p, uint32_t pin, uint32_t af, bool pullup) {
    p->MODER = (p->MODER & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    p->PUPDR = (p->PUPDR & ~(3U << (pin * 2U))) | ((pullup ? 1U : 0U) << (pin * 2U));
    p->OSPEEDR = (p->OSPEEDR & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    const uint32_t r = pin >> 3U, s = (pin & 7U) * 4U;
    p->AFR[r] = (p->AFR[r] & ~(0xFU << s)) | (af << s);
}
inline void pin(GPIO_TypeDef *p, uint32_t n, bool high) { p->BSRR = high ? (1U << n) : (1U << (n + 16U)); }

// One motor: TB6612 IN1/IN2 + PWM compare. speed > 0: IN1 low, IN2 high (as the ESP32 sketch)
inline void apply(bool left, int speed) {
    const uint32_t in1 = left ? 8U : 10U, in2 = left ? 9U : 11U;
    if (speed > 0)      { pin(GPIOD, in1, false); pin(GPIOD, in2, true); }
    else if (speed < 0) { pin(GPIOD, in1, true);  pin(GPIOD, in2, false); }
    else                { pin(GPIOD, in1, false); pin(GPIOD, in2, false); } // Coast
    const uint32_t mag = static_cast<uint32_t>(speed < 0 ? -speed : speed);
    const uint32_t ccr = (mag * (kArr + 1U)) / static_cast<uint32_t>(kPwmMax);
    if (left) TIM4->CCR3 = ccr; else TIM4->CCR4 = ccr;
}

inline void encoder_init(TIM_TypeDef *t) {
    t->CR1 = 0U;
    t->SMCR = 3U;                                   // Encoder mode 3: count both TI1 and TI2 edges (x4)
    t->CCMR1 = (1U << 0U) | (1U << 8U)              // CC1S = TI1, CC2S = TI2
             | (6U << 4U) | (6U << 12U);            // IC1F/IC2F: fDTS/4, N=6 (glitch filter)
    t->CCER = 0U;                                   // Rising polarity on both
    t->PSC = 0U;
    t->ARR = 0xFFFFU;
    t->CNT = 0U;
    t->CR1 = TIM_CR1_CEN;
}

inline int slew(int cur, int tgt) {
    if (tgt > cur + kSlewPerMs) return cur + kSlewPerMs;
    if (tgt < cur - kSlewPerMs) return cur - kSlewPerMs;
    return tgt;
}

inline int clamp_pwm(int v) { return v > kPwmMax ? kPwmMax : (v < -kPwmMax ? -kPwmMax : v); }

inline void set_targets_for_mode(char m) {
    const int b = base_speed;
    int l = 0, r = 0;
    switch (m) {
        case 'w': l = b;  r = b;  break;
        case 's': l = -b; r = -b; break;
        case 'a': l = (b - kTurnSlowDelta) > 0 ? b - kTurnSlowDelta : 0; r = clamp_pwm(b + kTurnFastDelta); break;
        case 'd': l = clamp_pwm(b + kTurnFastDelta); r = (b - kTurnSlowDelta) > 0 ? b - kTurnSlowDelta : 0; break;
        case 'q': l = -b; r = b;  break;  // Spin left in place
        case 'e': l = b;  r = -b; break;  // Spin right in place
        case 'L': l = b;  r = 0;  break;  // Left motor forward only
        case 'l': l = -b; r = 0;  break;  // Left motor reverse only
        case 'J': l = 0;  r = b;  break;  // Right motor forward only
        case 'j': l = 0;  r = -b; break;  // Right motor reverse only
        default:  m = 'x'; break;
    }
    mode = m;
    target_l = l;
    target_r = r;
}
} // namespace detail

// Pins, 20 kHz PWM, quadrature encoders, 1 kHz control tick. Motors start stopped.
inline void init() {
    RCC->AHB4ENR  |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIODEN;
    RCC->APB1LENR |= RCC_APB1LENR_TIM4EN | RCC_APB1LENR_TIM6EN;
    RCC->APB2ENR  |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM8EN;
    (void)RCC->APB2ENR;

    // Direction + standby (STBY low = driver off until init is done)
    for (uint32_t n = 8U; n <= 12U; ++n) { detail::pin(GPIOD, n, false); detail::gpio_out(GPIOD, n); }

    // PWM: TIM4 CH3 (PD14) / CH4 (PD15), AF2, 20 kHz, PWM mode 1 with preload
    detail::gpio_af(GPIOD, 14U, 2U, false);
    detail::gpio_af(GPIOD, 15U, 2U, false);
    TIM4->CR1 = 0U;
    TIM4->PSC = 0U;
    TIM4->ARR = kArr;
    TIM4->CCR3 = 0U;
    TIM4->CCR4 = 0U;
    TIM4->CCMR2 = (6U << 4U) | TIM_CCMR2_OC3PE | (6U << 12U) | TIM_CCMR2_OC4PE;
    TIM4->CCER = TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM4->EGR = TIM_EGR_UG;
    TIM4->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    // Encoders: left TIM8 (PC6/PC7, AF3), right TIM1 (PA8/PA9, AF1); pull-ups (open-collector Hall)
    detail::gpio_af(GPIOC, 6U, 3U, true);
    detail::gpio_af(GPIOC, 7U, 3U, true);
    detail::gpio_af(GPIOA, 8U, 1U, true);
    detail::gpio_af(GPIOA, 9U, 1U, true);
    detail::encoder_init(TIM8);
    detail::encoder_init(TIM1);
    detail::last_cnt_l = static_cast<uint16_t>(TIM8->CNT);
    detail::last_cnt_r = static_cast<uint16_t>(TIM1->CNT);

    detail::set_targets_for_mode('x');
    detail::apply(true, 0);
    detail::apply(false, 0);
    detail::pin(GPIOD, 12U, true);                  // STBY high: driver active (outputs coast)

    // TIM6: 1 kHz update interrupt -> tick_1khz() (240 MHz / 240 / 1000)
    TIM6->CR1 = 0U;
    TIM6->PSC = 239U;
    TIM6->ARR = 999U;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->DIER = TIM_DIER_UIE;
    constexpr uint32_t irq = static_cast<uint32_t>(TIM6_DAC_IRQn);
    NVIC->IP[irq] = static_cast<uint8_t>(4U << (8U - __NVIC_PRIO_BITS)); // Above USART2 (5)
    NVIC->ISER[irq >> 5U] = (1UL << (irq & 0x1FU));
    TIM6->CR1 = TIM_CR1_CEN;
}

// 1 kHz, from TIM6_DAC_IRQHandler: encoders, fail-safe, slew, outputs
inline void tick_1khz() {
    using namespace detail;
    const uint32_t now = ms + 1U;
    ms = now;
    const uint16_t cl = static_cast<uint16_t>(TIM8->CNT), cr = static_cast<uint16_t>(TIM1->CNT);
    ticks_l = ticks_l + static_cast<int16_t>(static_cast<uint16_t>(cl - last_cnt_l));
#ifdef PB_SIM
    ticks_r = ticks_r + static_cast<int16_t>(static_cast<uint16_t>(cr - last_cnt_r));
#else
    // KATI's right encoder counts backwards (12 Dec 2026: driving forward gave left +1768, right -1854): flip it so
    // forward is + on both wheels, as the odometry and the motion controller expect
    ticks_r = ticks_r - static_cast<int16_t>(static_cast<uint16_t>(cr - last_cnt_r));
#endif
    last_cnt_l = cl;
    last_cnt_r = cr;
    if (zero_req) { ticks_l = 0; ticks_r = 0; zero_req = false; }

    if (mode != 'x' && (now - last_cmd_ms) > kCmdTimeoutMs) { // Link lost / no keepalive: stop
        set_targets_for_mode('x');
        failsafe = failsafe + 1U;
    }
    // Raw mode ('r') = the motion controller (control/motion_ctrl.hpp) drives: it plans its own acceleration
    // (tuned in MuJoCo), so the extra slew here would only add lag it was not tuned for.
    const bool raw = (mode == 'r');
    const int nl = raw ? target_l : slew(applied_l, target_l), nr = raw ? target_r : slew(applied_r, target_r);
    if (nl != applied_l) { applied_l = nl; apply(true, nl); }
    if (nr != applied_r) { applied_r = nr; apply(false, nr); }
}

// ---- Commands (main loop) — same letters as the ESP32 sketch
inline void drive(char m) {                 // 'w' 's' 'a' 'd', anything else = stop
    detail::last_cmd_ms = detail::ms;
    detail::set_targets_for_mode(m);
}
inline void keepalive() { detail::last_cmd_ms = detail::ms; }
inline void set_base(int v) {               // 0..255; live while moving
    detail::base_speed = v < 0 ? 0 : (v > kPwmMax ? kPwmMax : v);
    detail::last_cmd_ms = detail::ms;
    if (detail::mode != 'x') detail::set_targets_for_mode(detail::mode);
}
inline void set_raw(int l, int r) {         // Direct wheel PWM (-255..255), for motion controller (no extra slew)
    detail::last_cmd_ms = detail::ms;
    detail::mode = (l == 0 && r == 0) ? 'x' : 'r';
    detail::target_l = detail::clamp_pwm(l);
    detail::target_r = detail::clamp_pwm(r);
}
inline void set_manual_lr(int l, int r) {   // Slew-limited independent L/R PWM (-255..255) for bench testing
    detail::last_cmd_ms = detail::ms;
    detail::mode = (l == 0 && r == 0) ? 'x' : 'm';
    detail::target_l = detail::clamp_pwm(l);
    detail::target_r = detail::clamp_pwm(r);
}
inline void stop() { detail::set_targets_for_mode('x'); }
// Immediate halt, bypassing the slew (e.g. right before an OTA disables interrupts)
inline void emergency_stop() {
    detail::set_targets_for_mode('x');
    detail::applied_l = 0; detail::applied_r = 0;
    detail::apply(true, 0); detail::apply(false, 0);
}
inline void reset_encoders() { detail::zero_req = true; }

inline Telemetry telemetry() {
    Telemetry t;
    t.left_ticks = detail::ticks_l;
    t.right_ticks = detail::ticks_r;
    t.left_pwm = static_cast<int16_t>(detail::applied_l);
    t.right_pwm = static_cast<int16_t>(detail::applied_r);
    t.base = static_cast<int16_t>(detail::base_speed);
    t.mode = detail::mode;
    t.failsafe_stops = detail::failsafe;
    return t;
}

} // namespace motor
