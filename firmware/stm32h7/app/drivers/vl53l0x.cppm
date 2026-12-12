module;

#include <array>
#include <cstdint>
#include "stm32h7xx_hal.h"
#include "i2c.h"

export module vl53l0x;

// =============================================================================================
// 8x VL53L0X time-of-flight driver (I2C1 PB8/PB9 + per-sensor XSHUT), full ST bring-up:
//   DataInit  : 2V8 I/O, standard I2C, stop variable, MSRC/pre-range limit checks off,
//               0.25 MCPS final-range signal limit
//   StaticInit: reference SPAD map from the factory SPAD count/type (NVM), ST default tuning,
//               new-sample interrupt, timing budget re-applied after the sequence change
//   RefCal    : VHV + phase single-reference calibrations
//   Ranging   : continuous back-to-back, 33 ms budget (~30 Hz)
// Reads: range-status validated (only status 11 "range valid" is a distance), stale-sample
// detection, rate-limited per-sensor recovery and I2C bus recovery. Every recovery path is
// bounded and feeds IWDG1, so a bad sensor or a stuck bus can never stall the control loop
// or cause a watchdog reset loop.
// =============================================================================================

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
inline constexpr uint8_t  kDefaultAddr7   = 0x29U;
inline constexpr uint8_t  kBaseAddr7      = 0x30U;  // Assigned 0x30..0x37
inline constexpr uint32_t kTimingBudgetUs = 33000U; // ~30 Hz per sensor

// Distance conventions (mm):
//   kNoTarget (2000)  : valid measurement, nothing within range
//   kOffline (0xFFFF) : sensor not ranging (absent / failed / recovering)
inline constexpr uint16_t kNoTarget = 2000U;
inline constexpr uint16_t kOffline  = 0xFFFFU;

struct State {
    uint8_t online_mask  = 0U;  // bit i = ToF(i+1) ranging now
    uint8_t present_mask = 0U;  // bit i = found since the last full scan (eligible for auto-recovery)
    std::array<uint16_t, 8> mm{kOffline, kOffline, kOffline, kOffline, kOffline, kOffline, kOffline, kOffline};
    std::array<uint8_t, 8>  range_status{};  // Last raw device range status (11 = valid)
    std::array<uint8_t, 8>  fails{};         // Consecutive I2C failures
    std::array<uint32_t, 8> last_sample_ms{};
    std::array<uint16_t, 8> recoveries{};    // Successful per-sensor re-inits since boot
    uint32_t bus_recoveries   = 0U;
    uint8_t  probe_rr         = 0U;  // Round-robin cursor of probe_one_missing()
    uint32_t next_recover_ms  = 0U;
    uint32_t next_bus_fix_ms  = 0U;
    uint8_t  recover_rr       = 0U;
};

namespace detail {

inline void feed_iwdg() { IWDG1->KR = 0xAAAAU; } // No effect before IWDG1 is started

// ---- I2C helpers (10 ms timeout each) ----------------------------------------------------
inline bool write_reg(uint8_t a, uint8_t reg, uint8_t val) {
    return HAL_I2C_Mem_Write(&hi2c1, static_cast<uint16_t>(a << 1U), reg, I2C_MEMADD_SIZE_8BIT, &val, 1U, 10U) == HAL_OK;
}
inline bool write_u16(uint8_t a, uint8_t reg, uint16_t val) {
    uint8_t b[2] = {static_cast<uint8_t>(val >> 8U), static_cast<uint8_t>(val & 0xFFU)};
    return HAL_I2C_Mem_Write(&hi2c1, static_cast<uint16_t>(a << 1U), reg, I2C_MEMADD_SIZE_8BIT, b, 2U, 10U) == HAL_OK;
}
inline bool write_multi(uint8_t a, uint8_t reg, uint8_t *src, uint16_t n) {
    return HAL_I2C_Mem_Write(&hi2c1, static_cast<uint16_t>(a << 1U), reg, I2C_MEMADD_SIZE_8BIT, src, n, 10U) == HAL_OK;
}
inline bool read_reg(uint8_t a, uint8_t reg, uint8_t &val) {
    return HAL_I2C_Mem_Read(&hi2c1, static_cast<uint16_t>(a << 1U), reg, I2C_MEMADD_SIZE_8BIT, &val, 1U, 10U) == HAL_OK;
}
inline bool read_u16(uint8_t a, uint8_t reg, uint16_t &val) {
    uint8_t b[2]{};
    if (HAL_I2C_Mem_Read(&hi2c1, static_cast<uint16_t>(a << 1U), reg, I2C_MEMADD_SIZE_8BIT, b, 2U, 10U) != HAL_OK) return false;
    val = static_cast<uint16_t>((static_cast<uint16_t>(b[0]) << 8U) | b[1]);
    return true;
}
inline bool read_multi(uint8_t a, uint8_t reg, uint8_t *dst, uint16_t n) {
    return HAL_I2C_Mem_Read(&hi2c1, static_cast<uint16_t>(a << 1U), reg, I2C_MEMADD_SIZE_8BIT, dst, n, 10U) == HAL_OK;
}

// ---- XSHUT (open-drain: LOW = shutdown, released = on via the module's pull-up) -----------
inline void xshut_setup(const PinDef &p) {
    p.port->OTYPER |= (1U << p.pin);
    p.port->PUPDR  &= ~(3U << (p.pin * 2U));
    p.port->BSRR    = (1U << (p.pin + 16U));
    p.port->MODER   = (p.port->MODER & ~(3U << (p.pin * 2U))) | (1U << (p.pin * 2U));
}
inline void xshut_low(const PinDef &p)  { p.port->BSRR = (1U << (p.pin + 16U)); }
inline void xshut_wake(const PinDef &p) { p.port->BSRR = (1U << p.pin); }

// ---- Timing-budget math (ST API / Pololu) -------------------------------------------------
struct SeqEnables  { bool tcc, msrc, dss, pre_range, final_range; };
struct SeqTimeouts {
    uint16_t pre_range_vcsel_pclks, final_range_vcsel_pclks;
    uint16_t msrc_dss_tcc_mclks, pre_range_mclks, final_range_mclks;
    uint32_t msrc_dss_tcc_us, pre_range_us, final_range_us;
};

inline uint16_t decode_vcsel(uint8_t reg) { return static_cast<uint16_t>((reg + 1U) << 1U); }
inline uint32_t macro_period_ns(uint16_t vcsel_pclks) { return ((2304UL * vcsel_pclks * 1655UL) + 500UL) / 1000UL; }
inline uint16_t decode_timeout(uint16_t v) {
    return static_cast<uint16_t>(((v & 0x00FFU) << ((v & 0xFF00U) >> 8U)) + 1U);
}
inline uint16_t encode_timeout(uint32_t mclks) {
    if (mclks == 0U) return 0U;
    uint32_t ls = mclks - 1U;
    uint16_t ms = 0U;
    while ((ls & 0xFFFFFF00UL) > 0U) { ls >>= 1U; ++ms; }
    return static_cast<uint16_t>((ms << 8U) | (ls & 0xFFU));
}
inline uint32_t mclks_to_us(uint16_t mclks, uint16_t vcsel) {
    const uint32_t mp = macro_period_ns(vcsel);
    return ((mclks * mp) + 500UL) / 1000UL;
}
inline uint32_t us_to_mclks(uint32_t us, uint16_t vcsel) {
    const uint32_t mp = macro_period_ns(vcsel);
    return ((us * 1000UL) + (mp / 2UL)) / mp;
}

inline bool get_seq(uint8_t a, SeqEnables &e, SeqTimeouts &t) {
    uint8_t sc = 0U, v = 0U;
    uint16_t w = 0U;
    if (!read_reg(a, 0x01U, sc)) return false;
    e.tcc = (sc >> 4U) & 1U; e.dss = (sc >> 3U) & 1U; e.msrc = (sc >> 2U) & 1U;
    e.pre_range = (sc >> 6U) & 1U; e.final_range = (sc >> 7U) & 1U;

    if (!read_reg(a, 0x50U, v)) return false;              // PRE_RANGE_CONFIG_VCSEL_PERIOD
    t.pre_range_vcsel_pclks = decode_vcsel(v);
    if (!read_reg(a, 0x46U, v)) return false;              // MSRC_CONFIG_TIMEOUT_MACROP
    t.msrc_dss_tcc_mclks = static_cast<uint16_t>(v + 1U);
    t.msrc_dss_tcc_us = mclks_to_us(t.msrc_dss_tcc_mclks, t.pre_range_vcsel_pclks);
    if (!read_u16(a, 0x51U, w)) return false;              // PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI
    t.pre_range_mclks = decode_timeout(w);
    t.pre_range_us = mclks_to_us(t.pre_range_mclks, t.pre_range_vcsel_pclks);
    if (!read_reg(a, 0x70U, v)) return false;              // FINAL_RANGE_CONFIG_VCSEL_PERIOD
    t.final_range_vcsel_pclks = decode_vcsel(v);
    if (!read_u16(a, 0x71U, w)) return false;              // FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI
    t.final_range_mclks = decode_timeout(w);
    if (e.pre_range) t.final_range_mclks = static_cast<uint16_t>(t.final_range_mclks - t.pre_range_mclks);
    t.final_range_us = mclks_to_us(t.final_range_mclks, t.final_range_vcsel_pclks);
    return true;
}

inline bool set_timing_budget(uint8_t a, uint32_t budget_us) {
    constexpr uint32_t kStart = 1910U, kEnd = 960U, kMsrc = 660U, kTcc = 590U, kDss = 690U,
                       kPre = 660U, kFinal = 550U, kMin = 20000U;
    if (budget_us < kMin) return false;
    SeqEnables e{};
    SeqTimeouts t{};
    if (!get_seq(a, e, t)) return false;

    uint32_t used = kStart + kEnd;
    if (e.tcc) used += t.msrc_dss_tcc_us + kTcc;
    if (e.dss) used += 2U * (t.msrc_dss_tcc_us + kDss);
    else if (e.msrc) used += t.msrc_dss_tcc_us + kMsrc;
    if (e.pre_range) used += t.pre_range_us + kPre;
    if (!e.final_range) return true;

    used += kFinal;
    if (used > budget_us) return false;
    uint32_t final_mclks = us_to_mclks(budget_us - used, t.final_range_vcsel_pclks);
    if (e.pre_range) final_mclks += t.pre_range_mclks;
    return write_u16(a, 0x71U, encode_timeout(final_mclks));
}

// Factory reference-SPAD count/type from NVM (ST VL53L0X_get_info_from_device)
inline bool get_spad_info(uint8_t a, uint8_t &count, bool &is_aperture) {
    uint8_t v = 0U;
    bool ok = write_reg(a, 0x80U, 0x01U) && write_reg(a, 0xFFU, 0x01U) && write_reg(a, 0x00U, 0x00U) &&
              write_reg(a, 0xFFU, 0x06U) && read_reg(a, 0x83U, v) && write_reg(a, 0x83U, v | 0x04U) &&
              write_reg(a, 0xFFU, 0x07U) && write_reg(a, 0x81U, 0x01U) && write_reg(a, 0x80U, 0x01U) &&
              write_reg(a, 0x94U, 0x6BU) && write_reg(a, 0x83U, 0x00U);
    if (!ok) return false;
    const uint32_t t0 = HAL_GetTick();
    do {
        if (!read_reg(a, 0x83U, v)) return false;
        if ((HAL_GetTick() - t0) > 100U) return false;
    } while (v == 0x00U);
    if (!write_reg(a, 0x83U, 0x01U) || !read_reg(a, 0x92U, v)) return false;
    count = v & 0x7FU;
    is_aperture = ((v >> 7U) & 0x01U) != 0U;
    uint8_t r = 0U;
    return write_reg(a, 0x81U, 0x00U) && write_reg(a, 0xFFU, 0x06U) && read_reg(a, 0x83U, r) &&
           write_reg(a, 0x83U, r & static_cast<uint8_t>(~0x04U)) && write_reg(a, 0xFFU, 0x01U) &&
           write_reg(a, 0x00U, 0x01U) && write_reg(a, 0xFFU, 0x00U) && write_reg(a, 0x80U, 0x00U);
}

inline bool single_ref_cal(uint8_t a, uint8_t vhv_init_byte) {
    if (!write_reg(a, 0x00U, static_cast<uint8_t>(0x01U | vhv_init_byte))) return false;
    const uint32_t t0 = HAL_GetTick();
    uint8_t st = 0U;
    do {
        if (!read_reg(a, 0x13U, st)) return false;
        if ((HAL_GetTick() - t0) > 100U) return false;
    } while ((st & 0x07U) == 0U);
    return write_reg(a, 0x0BU, 0x01U) && write_reg(a, 0x00U, 0x00U);
}

// Full ST bring-up of one sensor already at address a; ends in continuous ranging
inline bool init_single(uint8_t a) {
    uint8_t id = 0U, v = 0U;
    if (!read_reg(a, 0xC0U, id) || id != 0xEEU) return false;

    // ---- DataInit
    if (!read_reg(a, 0x89U, v) || !write_reg(a, 0x89U, v | 0x01U)) return false; // 2V8 I/O
    write_reg(a, 0x88U, 0x00U);                                                   // Standard I2C
    write_reg(a, 0x80U, 0x01U); write_reg(a, 0xFFU, 0x01U); write_reg(a, 0x00U, 0x00U);
    uint8_t stop_var = 0U;
    if (!read_reg(a, 0x91U, stop_var)) return false;
    write_reg(a, 0x00U, 0x01U); write_reg(a, 0xFFU, 0x00U); write_reg(a, 0x80U, 0x00U);
    if (read_reg(a, 0x60U, v)) write_reg(a, 0x60U, v | 0x12U);  // MSRC + pre-range limit checks off
    write_u16(a, 0x44U, 0x0020U);                               // Final range signal limit 0.25 MCPS (Q9.7)
    write_reg(a, 0x01U, 0xFFU);

    // ---- StaticInit: reference SPADs from factory NVM values
    uint8_t spad_count = 0U;
    bool spad_aperture = false;
    if (!get_spad_info(a, spad_count, spad_aperture)) return false;
    uint8_t ref_map[6]{};
    if (!read_multi(a, 0xB0U, ref_map, 6U)) return false;        // GLOBAL_CONFIG_SPAD_ENABLES_REF_0
    write_reg(a, 0xFFU, 0x01U);
    write_reg(a, 0x4FU, 0x00U);                                  // DYNAMIC_SPAD_REF_EN_START_OFFSET
    write_reg(a, 0x4EU, 0x2CU);                                  // DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD
    write_reg(a, 0xFFU, 0x00U);
    write_reg(a, 0xB6U, 0xB4U);                                  // GLOBAL_CONFIG_REF_EN_START_SELECT
    const uint8_t first = spad_aperture ? 12U : 0U;              // 12 = first aperture SPAD
    uint8_t enabled = 0U;
    for (uint8_t i = 0U; i < 48U; ++i) {
        if (i < first || enabled == spad_count) ref_map[i / 8U] &= static_cast<uint8_t>(~(1U << (i % 8U)));
        else if ((ref_map[i / 8U] >> (i % 8U)) & 0x1U) ++enabled;
    }
    if (!write_multi(a, 0xB0U, ref_map, 6U)) return false;

    // ST default tuning settings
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
        if (!write_reg(a, kv[0], kv[1])) return false;
    }

    // New-sample-ready interrupt (polled via 0x13), active low
    write_reg(a, 0x0AU, 0x04U);
    if (read_reg(a, 0x84U, v)) write_reg(a, 0x84U, v & static_cast<uint8_t>(~0x10U));
    write_reg(a, 0x0BU, 0x01U);

    // Sequence = TCC + DSS + pre-range + final-range, then (re)apply the timing budget
    write_reg(a, 0x01U, 0xE8U);
    if (!set_timing_budget(a, kTimingBudgetUs)) return false;

    // ---- Reference calibrations (VHV, then phase)
    write_reg(a, 0x01U, 0x01U);
    if (!single_ref_cal(a, 0x40U)) return false;
    write_reg(a, 0x01U, 0x02U);
    if (!single_ref_cal(a, 0x00U)) return false;
    write_reg(a, 0x01U, 0xE8U);

    // ---- Continuous back-to-back ranging
    write_reg(a, 0x80U, 0x01U); write_reg(a, 0xFFU, 0x01U); write_reg(a, 0x00U, 0x00U);
    write_reg(a, 0x91U, stop_var);
    write_reg(a, 0x00U, 0x01U); write_reg(a, 0xFFU, 0x00U); write_reg(a, 0x80U, 0x00U);
    return write_reg(a, 0x00U, 0x02U);
}

// Power-cycle one sensor via XSHUT, readdress and bring it up. The other sensors are already at
// 0x30.. so the woken sensor is alone at 0x29.
inline bool bring_up(uint8_t i) {
    const auto &p = kXshutPins[i];
    xshut_low(p);
    HAL_Delay(2U);
    xshut_wake(p);
    HAL_Delay(10U);                                            // tBOOT 1.2 ms max
    feed_iwdg();
    uint8_t id = 0U;
    if (!read_reg(kDefaultAddr7, 0xC0U, id) || id != 0xEEU) return false;
    const uint8_t addr = static_cast<uint8_t>(kBaseAddr7 + i);
    if (!write_reg(kDefaultAddr7, 0x8AU, addr & 0x7FU)) return false;
    const bool ok = init_single(addr);
    feed_iwdg();
    if (!ok) xshut_low(p); // Failed: hold it in shutdown so it can't squat on 0x29
    return ok;
}

// I2C bus recovery: if a slave was interrupted mid-byte and holds SDA low, every transaction
// fails forever. Clock SCL 9x as open-drain GPIO, issue a STOP, then re-init I2C1.
inline void bus_recover() {
    HAL_I2C_DeInit(&hi2c1);
    GPIO_InitTypeDef g{};
    g.Pin   = GPIO_PIN_8 | GPIO_PIN_9; // PB8 SCL, PB9 SDA
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOB, &g);
    auto pause = [] { for (uint32_t k = 0U; k < 1200U; ++k) { __asm__ volatile("nop"); } }; // ~5 us
    for (int c = 0; c < 9; ++c) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET); pause();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   pause();
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET); pause(); // STOP: SDA low -> high while SCL high
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);   pause();
    MX_I2C1_Init();
}

inline void mark_offline(State &st, uint8_t i) {
    st.online_mask &= static_cast<uint8_t>(~(1U << i));
    st.mm[i] = kOffline;
}

} // namespace detail

// Full scan: every sensor to shutdown, then wake/readdress/init one by one (~60-90 ms each)
inline void init_all(State &st) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;

    st = State{};
    for (const auto &p : kXshutPins) detail::xshut_setup(p);
    HAL_Delay(15U);

    for (uint8_t i = 0U; i < 8U; ++i) {
        if (detail::bring_up(i)) {
            st.online_mask  |= static_cast<uint8_t>(1U << i);
            st.present_mask |= static_cast<uint8_t>(1U << i);
            st.last_sample_ms[i] = HAL_GetTick();
            st.mm[i] = kNoTarget;
        }
    }
    st.next_recover_ms = HAL_GetTick() + 2000U;
}

// Idle-time probe: try ONE sensor that has never been found (about 15-30 ms). A sensor whose 3.3 V came up late
// (battery switched on after the STM32 booted, slow rail) or whose wire was fixed joins without a reset. Call it only
// while the robot is idle (it blocks for the XSHUT power-cycle). Returns true when a sensor came online.
inline bool probe_one_missing(State &st) {
    const uint8_t absent = static_cast<uint8_t>(~st.present_mask);
    if (absent == 0U) return false;
    for (uint8_t k = 0U; k < 8U; ++k) {
        const uint8_t i = static_cast<uint8_t>((st.probe_rr + k) % 8U);
        if ((absent & (1U << i)) == 0U) continue;
        st.probe_rr = static_cast<uint8_t>((i + 1U) % 8U);
        if (detail::bring_up(i)) {
            st.online_mask  |= static_cast<uint8_t>(1U << i);
            st.present_mask |= static_cast<uint8_t>(1U << i);
            st.fails[i] = 0U;
            st.last_sample_ms[i] = HAL_GetTick();
            st.mm[i] = kNoTarget;
            return true;
        }
        break;
    }
    return false;
}

// Non-blocking poll of all online sensors (call every ~30 ms) + bounded self-healing
inline void poll_all(State &st) {
    const uint32_t now = HAL_GetTick();
    uint8_t polled = 0U, i2c_failed = 0U;

    for (uint8_t i = 0U; i < 8U; ++i) {
        if ((st.online_mask & (1U << i)) == 0U) continue;
        ++polled;
        const uint8_t a = static_cast<uint8_t>(kBaseAddr7 + i);

        // One burst: 0x13 interrupt status, 0x14 range status ... 0x1E/0x1F distance
        uint8_t r[13]{};
        if (!detail::read_multi(a, 0x13U, r, sizeof(r))) {
            ++i2c_failed;
            if (++st.fails[i] >= 5U) detail::mark_offline(st, i); // Recovery below brings it back
            continue;
        }
        st.fails[i] = 0U;

        if ((r[0] & 0x07U) == 0U) {
            // No new sample. Continuous mode delivers one per ~33 ms; silence for 500 ms means
            // the sensor's ranging stalled -> offline, recovery re-inits it.
            if ((now - st.last_sample_ms[i]) > 500U) detail::mark_offline(st, i);
            continue;
        }

        const uint8_t  dev_status = static_cast<uint8_t>((r[1] & 0x78U) >> 3U);
        const uint16_t dist = static_cast<uint16_t>((static_cast<uint16_t>(r[11]) << 8U) | r[12]);
        st.range_status[i]   = dev_status;
        st.last_sample_ms[i] = now;
        if (dev_status == 11U && dist < 8190U) {
            // Valid range. Keep very close readings as CLOSE (the old code turned < 20 mm into
            // "2000 / nothing there", i.e. an obstacle touching the sensor read as clear path).
            st.mm[i] = (dist == 0U) ? 1U : (dist > kNoTarget ? kNoTarget : dist);
        } else {
            st.mm[i] = kNoTarget; // Signal/phase fail or out of range: no valid target
        }
        detail::write_reg(a, 0x0BU, 0x01U); // Clear interrupt for the next sample
    }

    // Stuck bus: every online sensor failed in the same poll -> recover the bus (max 1/s)
    if (polled > 0U && i2c_failed == polled && static_cast<int32_t>(now - st.next_bus_fix_ms) >= 0) {
        st.next_bus_fix_ms = now + 1000U;
        detail::bus_recover();
        ++st.bus_recoveries;
    }

    // Self-healing: re-init ONE missing sensor (that was present at the last scan) every 2 s.
    // Never-found sensors are left alone (use 'tof scan'), so empty sockets cost nothing.
    const uint8_t missing = static_cast<uint8_t>(st.present_mask & ~st.online_mask);
    if (missing != 0U && static_cast<int32_t>(now - st.next_recover_ms) >= 0) {
        st.next_recover_ms = now + 2000U;
        for (uint8_t k = 0U; k < 8U; ++k) {
            const uint8_t i = static_cast<uint8_t>((st.recover_rr + k) % 8U);
            if ((missing & (1U << i)) == 0U) continue;
            st.recover_rr = static_cast<uint8_t>((i + 1U) % 8U);
            if (detail::bring_up(i)) {
                st.online_mask |= static_cast<uint8_t>(1U << i);
                st.fails[i] = 0U;
                st.last_sample_ms[i] = HAL_GetTick();
                st.mm[i] = kNoTarget;
                ++st.recoveries[i];
            }
            break;
        }
    }
}

} // namespace vl53l0x
