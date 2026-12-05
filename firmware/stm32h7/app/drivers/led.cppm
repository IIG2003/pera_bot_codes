module;
#include "main.h"

export module led;

// DevEBox STM32H743VIT6: user LED D2 = PA1. (The CubeMX .ioc labels PE3 as LED_USER, but PE3 is
// the K1 calibration button: app_init() turns it into an input, so the heartbeat never showed.)
namespace led {

export inline void init() noexcept {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    (void)RCC->AHB4ENR;
    GPIOA->MODER = (GPIOA->MODER & ~(3U << (1U * 2U))) | (1U << (1U * 2U)); // PA1 output push-pull
    GPIOA->OTYPER &= ~(1U << 1U);
}

export inline void toggle() noexcept {
    GPIOA->ODR ^= (1U << 1U);
}

export inline void set(bool on) noexcept {
    GPIOA->BSRR = on ? (1U << 1U) : (1U << (1U + 16U));
}

} // namespace led
