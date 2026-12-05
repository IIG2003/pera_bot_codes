module;

#include <cstdint>
#include <initializer_list>
#include "stm32h7xx_hal.h"

export module i2c4_bus;

// =============================================================================================
// I2C4 on PB6 (SCL, J2 pin 40) / PB7 (SDA, J2 pin 39): the "aux" bus shared by
//   - MPU-6050 gyro        0x68
//   - SSD1306 OLED 128x64  0x3C (0x3D if its address jumper is moved)
// Kept separate from the ToF bus (I2C1), so a stuck ToF sensor or a ToF bus recovery never
// blanks the diagnostic screen, and the screen's traffic never slows ToF ranging.
//
// 400 kHz Fast mode (both chips support it): a 64-byte OLED chunk takes ~1.7 ms instead of
// ~6.5 ms at 100 kHz. Kernel clock = PCLK4 = 120 MHz (I2C4SEL reset value).
// TIMINGR: PRESC 5 (50 ns), SCLDEL 7 (400 ns), SDADEL 2 (100 ns), SCLH 15 (0.8 us), SCLL 28 (1.45 us)
// -> ~380 kHz with jumper-wire rise times. Use kTiming100k if long wires give NACKs.
// =============================================================================================

export namespace i2c4_bus {

inline constexpr uint32_t kTiming400k = 0x50720F1CU;
inline constexpr uint32_t kTiming100k = 0x307075B1U;

inline I2C_HandleTypeDef h{};

namespace detail { inline bool inited = false; }

// Idempotent: every driver on the bus calls it
inline void init() {
    if (detail::inited) return;
    detail::inited = true;
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN;
    RCC->APB4ENR |= RCC_APB4ENR_I2C4EN;
    (void)RCC->APB4ENR;
    // PB6 SCL, PB7 SDA: AF6, open-drain, internal pull-up (the modules also carry 4.7-10 k)
    for (uint32_t pin : {6U, 7U}) {
        GPIOB->MODER   = (GPIOB->MODER & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
        GPIOB->OTYPER |= (1U << pin);
        GPIOB->PUPDR   = (GPIOB->PUPDR & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
        GPIOB->OSPEEDR = (GPIOB->OSPEEDR & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
        GPIOB->AFR[0]  = (GPIOB->AFR[0] & ~(0xFU << (pin * 4U))) | (6U << (pin * 4U));
    }
    h.Instance = I2C4;
    h.Init.Timing = kTiming400k;
    h.Init.OwnAddress1 = 0U;
    h.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    h.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    h.Init.OwnAddress2 = 0U;
    h.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    h.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    h.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    (void)HAL_I2C_Init(&h);
}

// Short timeouts: a missing device NACKs in microseconds; a stuck bus costs at most this per call
inline bool write(uint8_t addr7, uint8_t reg, const uint8_t *d, uint16_t n, uint32_t timeout_ms = 5U) {
    return HAL_I2C_Mem_Write(&h, static_cast<uint16_t>(addr7 << 1U), reg, I2C_MEMADD_SIZE_8BIT,
                             const_cast<uint8_t *>(d), n, timeout_ms) == HAL_OK;
}
inline bool read(uint8_t addr7, uint8_t reg, uint8_t *d, uint16_t n, uint32_t timeout_ms = 5U) {
    return HAL_I2C_Mem_Read(&h, static_cast<uint16_t>(addr7 << 1U), reg, I2C_MEMADD_SIZE_8BIT,
                            d, n, timeout_ms) == HAL_OK;
}

} // namespace i2c4_bus
