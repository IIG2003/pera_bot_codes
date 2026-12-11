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
#ifdef PB_SIM
inline std::array<uint16_t, 8> cal_min{150, 150, 150, 150, 150, 150, 150, 150};
inline std::array<uint16_t, 8> cal_max{2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000};
#else // analog bar at 3.3 V: white ~2900, black ~3800 of 4095 (logs/ir_20261202_153832.csv) on the 0..2500 scale
inline std::array<uint16_t, 8> cal_min{1770, 1770, 1770, 1770, 1770, 1770, 1770, 1770};
inline std::array<uint16_t, 8> cal_max{2320, 2320, 2320, 2320, 2320, 2320, 2320, 2320};
#endif
inline bool ir_state = true;

inline void enable_dwt_cycle_counter() {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    // Cortex-M7 (STM32H7) requires unlocking DWT LAR before enabling CYCCNT!
    DWT->LAR = 0xC5ACCE55U;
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

#ifndef PB_SIM
// ---- Analog bar (the 8-channel "GND IR D1..D8 VCC" bar on our robot): each Dn is a phototransistor
// voltage, so it is read with ADC1 (same channels as the teammates' working ir_array.c). The value is
// mapped onto the RC scale (0..2500, higher = darker) so calibration, position and Studio are unchanged.
// Sensor VCC must be 3.3 V (JQP 3V3T): at 5 V the outputs over black exceed the 3.3 V-only ADC pins.
inline constexpr std::array<uint8_t, 8> kAdcCh{10, 12, 16, 14, 18, 3, 4, 9}; // PC0 PC2 PA0 PA2 PA4 PA6 PC4 PB0
inline constexpr uint32_t kAdcSamples = 4U;

inline void set_analog(const PinDef &p) {
    p.port->PUPDR &= ~(3U << (p.pin * 2U));
    p.port->MODER |=  (3U << (p.pin * 2U));
}

inline void adc_init() {
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    SYSCFG->PMCR &= ~SYSCFG_PMCR_PC2SO;                   // LQFP100 bonds only PC2_C: join it to PC2 (INP12)
    for (const auto &p : kPins) set_analog(p);

    // Kernel clock: per_ck = HSI 64 MHz, /4 in the ADC (rev V halves it again: 8 MHz)
    RCC->D1CCIPR &= ~RCC_D1CCIPR_CKPERSEL;                 // per_ck = HSI
    RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) | (2U << RCC_D3CCIPR_ADCSEL_Pos);
    RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN;
    (void)RCC->AHB1ENR;
    ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~(ADC_CCR_CKMODE | ADC_CCR_PRESC)) | (2U << ADC_CCR_PRESC_Pos);

    if (ADC1->CR & ADC_CR_ADEN) {                         // already on (warm restart): turn off first
        ADC1->CR |= ADC_CR_ADDIS;
        for (uint32_t g = 0U; g < 100000U && (ADC1->CR & ADC_CR_ADEN); ++g) {}
    }
    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |= ADC_CR_ADVREGEN;
    for (uint32_t g = 0U; g < 200000U && !(ADC1->ISR & ADC_ISR_LDORDY); ++g) {}
    ADC1->CR = (ADC1->CR & ~ADC_CR_BOOST) | ADC_CR_BOOST;  // bias for up to 50 MHz (any lower clock is fine)

    ADC1->CR &= ~ADC_CR_ADCALDIF;                          // single-ended offset + linearity calibration
    ADC1->CR |= ADC_CR_ADCALLIN | ADC_CR_ADCAL;
    for (uint32_t g = 0U; g < 2000000U && (ADC1->CR & ADC_CR_ADCAL); ++g) {}

    ADC1->CFGR = ADC_CFGR_OVRMOD | ADC_CFGR_JQDIS;         // 16 bit, single, software start, overwrite
    uint32_t pcsel = 0U;
    for (uint8_t ch : kAdcCh) {
        pcsel |= 1U << ch;
        volatile uint32_t &smpr = (ch < 10U) ? ADC1->SMPR1 : ADC1->SMPR2;
        const uint32_t sh = (ch % 10U) * 3U;
        smpr = (smpr & ~(7U << sh)) | (5U << sh);          // 64.5 cycles: the module output is high impedance
    }
    ADC1->PCSEL = pcsel;

    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    for (uint32_t g = 0U; g < 200000U && !(ADC1->ISR & ADC_ISR_ADRDY); ++g) {}
}

// 0..4095 (12-bit scale), kAdcSamples averaged; 0xFFFF if the ADC did not answer
inline uint16_t adc_read(uint8_t ch) {
    ADC1->SQR1 = static_cast<uint32_t>(ch) << ADC_SQR1_SQ1_Pos; // one conversion
    uint32_t sum = 0U;
    for (uint32_t n = 0U; n < kAdcSamples; ++n) {
        ADC1->CR |= ADC_CR_ADSTART;
        uint32_t g = 0U;
        while (!(ADC1->ISR & ADC_ISR_EOC) && ++g < 20000U) {}
        if (g >= 20000U) return 0xFFFFU;
        sum += ADC1->DR;                                    // reading DR clears EOC
    }
    return static_cast<uint16_t>((sum / kAdcSamples) >> 4U);
}
#endif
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

#ifdef PB_SIM
    // Ensure D1..D8 start as floating inputs (the simulator models an RC QTR-8RC)
    for (const auto &p : kPins) detail::set_input_nopull(p);
#else
    detail::adc_init(); // D1..D8 = analog inputs on ADC1
#endif
}

inline void reset_calibration() {
    detail::cal_min.fill(kTimeoutUs);
    detail::cal_max.fill(0U);
}

// Read all 8 RC sensors simultaneously in <= 2.5 ms
inline void read(Reading &out, bool update_cal = false) {
    out.ir_on = detail::ir_state;
    out.raw_us.fill(kTimeoutUs);

#ifndef PB_SIM
    for (uint8_t i = 0U; i < 8U; ++i) {
        const uint16_t v = detail::adc_read(detail::kAdcCh[i]);
        out.raw_us[i] = (v == 0xFFFFU) ? kTimeoutUs : static_cast<uint16_t>((static_cast<uint32_t>(v) * kTimeoutUs) / 4095U);
    }
#else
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

#endif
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
