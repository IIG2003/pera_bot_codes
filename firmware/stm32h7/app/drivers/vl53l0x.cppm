module;

#include <array>
#include <cstdint>
#include "stm32h7xx_hal.h"
#include "i2c.h"

export module vl53l0x;

export namespace vl53l0x {

struct PinDef {
    GPIO_TypeDef *port;
    uint8_t       pin;
};

// 8 Physically Consecutive Pins right above PB0 on DevEBox outer header row:
// ToF1=PB2, ToF2=PE8, ToF3=PE10, ToF4=PE12, ToF5=PE14, ToF6=PB10, ToF7=PB12, ToF8=PB14
inline constexpr std::array<PinDef, 8> kXshutPins{{
    {GPIOB,  2}, {GPIOE,  8}, {GPIOE, 10}, {GPIOE, 12},
    {GPIOE, 14}, {GPIOB, 10}, {GPIOB, 12}, {GPIOB, 14},
}};
inline constexpr uint8_t kDefaultAddr7 = 0x29U;
inline constexpr uint8_t kBaseAddr7    = 0x30U; // Assigned 0x30..0x37

struct State {
    uint8_t online_mask = 0U; // bit i = 1 if ToF (i+1) responded
    std::array<uint8_t, 8> fails{}; // Consecutive I2C failures per sensor
    std::array<uint16_t, 8> mm{0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};
};

namespace detail {

inline bool write_reg(uint8_t addr7, uint8_t reg, uint8_t val) {
    return HAL_I2C_Mem_Write(&hi2c1, static_cast<uint16_t>(addr7 << 1U),
                             reg, I2C_MEMADD_SIZE_8BIT, &val, 1U, 10U) == HAL_OK;
}

inline bool read_reg(uint8_t addr7, uint8_t reg, uint8_t &val) {
    return HAL_I2C_Mem_Read(&hi2c1, static_cast<uint16_t>(addr7 << 1U),
                            reg, I2C_MEMADD_SIZE_8BIT, &val, 1U, 10U) == HAL_OK;
}

inline bool read_u16(uint8_t addr7, uint8_t reg, uint16_t &val) {
    uint8_t b[2]{};
    if (HAL_I2C_Mem_Read(&hi2c1, static_cast<uint16_t>(addr7 << 1U),
                         reg, I2C_MEMADD_SIZE_8BIT, b, 2U, 10U) != HAL_OK) {
        return false;
    }
    val = static_cast<uint16_t>((static_cast<uint16_t>(b[0]) << 8U) | b[1]);
    return true;
}

// Safe Open-Drain XSHUT control: LOW = shutdown, Hi-Z = wake via sensor's own 2.8V pull-up!
inline void xshut_setup(const PinDef &p) {
    p.port->OTYPER |= (1U << p.pin); // Open-drain
    p.port->PUPDR  &= ~(3U << (p.pin * 2U)); // No pull
    p.port->BSRR    = (1U << (p.pin + 16U)); // Hold LOW (shutdown)
    p.port->MODER   = (p.port->MODER & ~(3U << (p.pin * 2U))) | (1U << (p.pin * 2U));
}

inline void xshut_low(const PinDef &p)  { p.port->BSRR = (1U << (p.pin + 16U)); }
inline void xshut_wake(const PinDef &p) { p.port->BSRR = (1U << p.pin); } // Open-drain release -> 2.8V!

inline bool perform_single_ref_cal(uint8_t addr7, uint8_t vhv_init_byte) {
    if (!write_reg(addr7, 0x00U, static_cast<uint8_t>(0x01U | vhv_init_byte))) return false;
    const uint32_t t0 = HAL_GetTick();
    uint8_t status = 0U;
    while (true) {
        if (!read_reg(addr7, 0x13U, status)) return false;
        if ((status & 0x07U) != 0U) break;
        if ((HAL_GetTick() - t0) > 100U) return false;
    }
    write_reg(addr7, 0x0BU, 0x01U);
    write_reg(addr7, 0x00U, 0x00U);
    return true;
}

// Full ST/Pololu VL53L0X init (default tuning + VHV/Phase ref calibration) + continuous ranging
inline bool init_single(uint8_t addr7) {
    uint8_t id = 0U;
    if (!read_reg(addr7, 0xC0U, id) || id != 0xEEU) return false;

    // 2.8V I/O mode + standard I2C mode
    write_reg(addr7, 0x89U, 0x01U);
    write_reg(addr7, 0x88U, 0x00U);
    write_reg(addr7, 0x80U, 0x01U);
    write_reg(addr7, 0xFFU, 0x01U);
    write_reg(addr7, 0x00U, 0x00U);
    uint8_t stop_var = 0U;
    read_reg(addr7, 0x91U, stop_var);
    write_reg(addr7, 0x00U, 0x01U);
    write_reg(addr7, 0xFFU, 0x00U);
    write_reg(addr7, 0x80U, 0x00U);

    // Disable SIGNAL_RATE_MSRC & SIGNAL_RATE_PRE_RANGE limit checks
    uint8_t msrc = 0U;
    if (read_reg(addr7, 0x60U, msrc)) write_reg(addr7, 0x60U, msrc | 0x12U);

    // Set final range signal rate limit to 0.25 MCPS (Q9.7 = 32 = 0x0020)
    write_reg(addr7, 0x44U, 0x00U);
    write_reg(addr7, 0x45U, 0x20U);
    write_reg(addr7, 0x01U, 0xFFU);

    // Load ST default tuning settings (required for accurate ranging across all GY-VL53L0X / GY-530 batches)
    static constexpr uint8_t kTuning[][2] = {
        {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00},
        {0x10, 0x00}, {0x11, 0x00}, {0x24, 0x01}, {0x25, 0xFF},
        {0x75, 0x00}, {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00},
        {0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00},
        {0x31, 0x04}, {0x32, 0x03}, {0x40, 0x83}, {0x46, 0x25},
        {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00},
        {0x52, 0x96}, {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00},
        {0x62, 0x00}, {0x64, 0x00}, {0x65, 0x00}, {0x66, 0xA0},
        {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF},
        {0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00},
        {0x78, 0x21}, {0xFF, 0x01}, {0x23, 0x34}, {0x42, 0x00},
        {0x44, 0xFF}, {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40},
        {0x0E, 0x06}, {0x20, 0x1A}, {0x43, 0x40}, {0xFF, 0x00},
        {0x34, 0x03}, {0x35, 0x44}, {0xFF, 0x01}, {0x31, 0x04},
        {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
        {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28},
        {0x67, 0x00}, {0x70, 0x04}, {0x71, 0x01}, {0x72, 0xFE},
        {0x76, 0x00}, {0x77, 0x00}, {0xFF, 0x01}, {0x0D, 0x01},
        {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8}, {0xFF, 0x01},
        {0x8E, 0x01}, {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00},
    };
    for (const auto &kv : kTuning) {
        write_reg(addr7, kv[0], kv[1]);
    }

    // Enable GPIO new-sample-ready interrupt flag (polled via register 0x13)
    write_reg(addr7, 0x0AU, 0x04U);
    uint8_t hv = 0U;
    if (read_reg(addr7, 0x84U, hv)) write_reg(addr7, 0x84U, hv & ~0x10U);
    write_reg(addr7, 0x0BU, 0x01U);

    // Run VHV + Phase reference calibrations (fixes chips stuck at 20 mm)
    write_reg(addr7, 0x01U, 0x01U);
    perform_single_ref_cal(addr7, 0x40U);
    write_reg(addr7, 0x01U, 0x02U);
    perform_single_ref_cal(addr7, 0x00U);
    write_reg(addr7, 0x01U, 0xE8U); // Restore TCC + DSS + Pre-range + Final-range

    // Start continuous back-to-back ranging (~33 ms / ~30 Hz)
    write_reg(addr7, 0x80U, 0x01U);
    write_reg(addr7, 0xFFU, 0x01U);
    write_reg(addr7, 0x00U, 0x00U);
    write_reg(addr7, 0x91U, stop_var);
    write_reg(addr7, 0x00U, 0x01U);
    write_reg(addr7, 0xFFU, 0x00U);
    write_reg(addr7, 0x80U, 0x00U);
    write_reg(addr7, 0x00U, 0x02U); // SYSRANGE_START = continuous back-to-back
    return true;
}

} // namespace detail

inline void init_all(State &st) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;

    st.online_mask = 0U;
    st.mm.fill(0xFFFFU);
    st.fails.fill(0U);

    // 1) Hold ALL 8 VL53L0X sensors in shutdown (XSHUT LOW)
    for (const auto &p : kXshutPins) detail::xshut_setup(p);
    HAL_Delay(15U);

    // 2) Wake one-by-one, reassign unique I2C address 0x30..0x37, start continuous ranging
    for (uint8_t i = 0U; i < 8U; ++i) {
        // Runtime 'tof scan' runs with IWDG1 (2 s) armed; a flaky sensor costs up to ~1 s of
        // I2C timeouts + ref-cal waits, so feed per sensor. (No effect before IWDG is started.)
        IWDG1->KR = 0xAAAAU;
        detail::xshut_wake(kXshutPins[i]);
        HAL_Delay(10U); // VL53L0X boot time is ~1.5 ms; 10 ms is rock-solid

        uint8_t id = 0U;
        if (detail::read_reg(kDefaultAddr7, 0xC0U, id) && id == 0xEEU) {
            const uint8_t new_addr = static_cast<uint8_t>(kBaseAddr7 + i);
            if (detail::write_reg(kDefaultAddr7, 0x8AU, new_addr) &&
                detail::init_single(new_addr)) {
                st.online_mask |= static_cast<uint8_t>(1U << i);
            }
        } else {
            // If sensor isn't plugged in, keep its XSHUT released (no harm)
        }
    }
}

// Non-blocking poll of all online VL53L0X sensors (call every ~10-30 ms)
inline void poll_all(State &st) {
    for (uint8_t i = 0U; i < 8U; ++i) {
        if ((st.online_mask & (1U << i)) == 0U) continue;
        const uint8_t addr = static_cast<uint8_t>(kBaseAddr7 + i);
        uint8_t status = 0U;
        if (!detail::read_reg(addr, 0x13U, status)) {
            // A dead/unplugged sensor costs a 10 ms I2C timeout every poll; after 5 in a row take
            // it offline so it can't stall the control loop. 'tof scan' brings it back.
            if (++st.fails[i] >= 5U) {
                st.online_mask &= static_cast<uint8_t>(~(1U << i));
                st.mm[i] = 0xFFFFU;
            }
            continue;
        }
        st.fails[i] = 0U;
        if ((status & 0x07U) == 0U) continue; // Measurement not ready yet

        uint16_t dist = 0xFFFFU;
        if (detail::read_u16(addr, 0x1EU, dist)) {
            // Filter out-of-range sentinel (> 2000 mm or 0)
            st.mm[i] = (dist >= 20U && dist <= 2000U) ? dist : 2000U;
        }
        detail::write_reg(addr, 0x0BU, 0x01U); // Clear interrupt for next sample
    }
}

} // namespace vl53l0x
