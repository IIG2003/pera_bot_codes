module;

#include <array>
#include <cstdint>
#include "stm32h7xx.h"

export module qtr8rc;

export namespace qtr8rc {

struct PinDef {
    GPIO_TypeDef *port;
    uint8_t       pin;
};

// Exact DevEBox straight-row wiring:
// D1=PC0, D2=PC2, D3=PA0, D4=PA2, D5=PA4, D6=PA6, D7=PC4, D8=PB0, IR(LEDON)=PE6
inline constexpr std::array<PinDef, 8> kPins{{
    {GPIOC, 0}, {GPIOC, 2}, {GPIOA, 0}, {GPIOA, 2},
    {GPIOA, 4}, {GPIOA, 6}, {GPIOC, 4}, {GPIOB, 0},
}};
inline constexpr uint8_t  kIrPin       = 6U;    // PE6
inline constexpr uint32_t kTimeoutUs   = 2500U; // 2.5 ms max RC decay (400 Hz fast read!)

struct Reading {
    std::array<uint16_t, 8> raw_us{};  // 0..2500 us (low = white, high = black)
    std::array<uint16_t, 8> norm{};    // 0..1000 (0 = white, 1000 = black)
    int16_t position = 0;              // -3500..+3500 weighted line center
    bool    ir_on    = true;
};

namespace detail {
inline std::array<uint16_t, 8> cal_min{150, 150, 150, 150, 150, 150, 150, 150};
inline std::array<uint16_t, 8> cal_max{2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000};
inline bool ir_state = true;

inline void enable_dwt_cycle_counter() {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    // Cortex-M7 (STM32H7) requires unlocking DWT LAR before enabling CYCCNT!
    *reinterpret_cast<volatile uint32_t *>(0xE0001FB0U) = 0xC5ACCE55U;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

inline uint32_t cycles_per_us() {
    const uint32_t c = SystemCoreClock / 1000000U;
    return (c > 0U) ? c : 480U;
}

inline uint32_t elapsed_us(uint32_t start_cycles) {
    // Exact 32-bit unsigned difference: immune to DWT->CYCCNT 8.947s wraparound!
    return (DWT->CYCCNT - start_cycles) / cycles_per_us();
}

inline void set_output_high(const PinDef &p) {
    p.port->BSRR = (1U << p.pin);
    p.port->MODER = (p.port->MODER & ~(3U << (p.pin * 2U))) | (1U << (p.pin * 2U));
}

inline void set_input_nopull(const PinDef &p) {
    p.port->MODER &= ~(3U << (p.pin * 2U));
    p.port->PUPDR &= ~(3U << (p.pin * 2U));
}
} // namespace detail

inline void set_ir(bool on) {
    detail::ir_state = on;
    if (on) GPIOE->BSRR = (1U << kIrPin);
    else    GPIOE->BSRR = (1U << (kIrPin + 16U));
}

inline bool ir_enabled() { return detail::ir_state; }

inline void init() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN |
                    RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;

    detail::enable_dwt_cycle_counter();

    // Configure PE6 (IR emitter control) as Push-Pull Output, default ON
    GPIOE->MODER = (GPIOE->MODER & ~(3U << (kIrPin * 2U))) | (1U << (kIrPin * 2U));
    GPIOE->PUPDR &= ~(3U << (kIrPin * 2U));
    set_ir(true);

    // Ensure D1..D8 start as floating inputs
    for (const auto &p : kPins) detail::set_input_nopull(p);
}

inline void reset_calibration() {
    detail::cal_min.fill(kTimeoutUs);
    detail::cal_max.fill(0U);
}

// Read all 8 RC sensors simultaneously in <= 2.5 ms
inline void read(Reading &out, bool update_cal = false) {
    out.ir_on = detail::ir_state;
    out.raw_us.fill(kTimeoutUs);

    // 1) Charge all 8 sensor capacitors for 12 us (wrap-safe + hard iteration cap)
    for (const auto &p : kPins) detail::set_output_high(p);
    const uint32_t t_charge = DWT->CYCCNT;
    for (uint32_t guard = 0U; guard < 10000U && detail::elapsed_us(t_charge) < 12U; ++guard) {}

    // 2) Switch all 8 to floating input and time discharge
    for (const auto &p : kPins) detail::set_input_nopull(p);
    const uint32_t t0 = DWT->CYCCNT;

    uint8_t done_mask = 0U;
    for (uint32_t guard = 0U; guard < 200000U && done_mask != 0xFFU; ++guard) {
        const uint32_t dt = detail::elapsed_us(t0);
        if (dt >= kTimeoutUs) break;

        for (uint8_t i = 0U; i < 8U; ++i) {
            if ((done_mask & (1U << i)) == 0U) {
                if ((kPins[i].port->IDR & (1U << kPins[i].pin)) == 0U) {
                    out.raw_us[i] = static_cast<uint16_t>(dt);
                    done_mask |= static_cast<uint8_t>(1U << i);
                }
            }
        }
    }

    // 3) Normalize 0 (white) .. 1000 (black) & compute weighted line center (-3500..+3500)
    int32_t weighted = 0;
    int32_t sum = 0;
    for (uint8_t i = 0U; i < 8U; ++i) {
        const uint16_t v = out.raw_us[i];
        if (update_cal) {
            if (v < detail::cal_min[i]) detail::cal_min[i] = v;
            if (v > detail::cal_max[i]) detail::cal_max[i] = v;
        }
        const int32_t lo = detail::cal_min[i];
        const int32_t hi = detail::cal_max[i];
        int32_t n = 0;
        if (hi > lo + 20) {
            n = ((static_cast<int32_t>(v) - lo) * 1000) / (hi - lo);
            if (n < 0) n = 0;
            if (n > 1000) n = 1000;
        }
        out.norm[i] = static_cast<uint16_t>(n);
        if (n > 100) {
            weighted += n * (static_cast<int32_t>(i) * 1000 - 3500);
            sum += n;
        }
    }
    if (sum > 0) out.position = static_cast<int16_t>(weighted / sum);
}

} // namespace qtr8rc
