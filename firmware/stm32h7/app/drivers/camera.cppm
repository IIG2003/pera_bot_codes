module;
#include <cstdint>
#include "i2c.h"

export module camera;

namespace camera {

constexpr uint16_t kGc2145Addr8 = 0x3CU << 1; /* 7-bit 0x3C -> 8-bit 0x78 */
constexpr uint8_t  kRegChipIdH  = 0xF0U;
constexpr uint8_t  kRegChipIdL  = 0xF1U;

export inline bool read_reg(uint8_t reg, uint8_t& val) noexcept {
    return HAL_I2C_Mem_Read(&hi2c1, kGc2145Addr8, reg, I2C_MEMADD_SIZE_8BIT, &val, 1U, 20U) == HAL_OK;
}

export inline uint16_t probe_id() noexcept {
    uint8_t id_h = 0U;
    uint8_t id_l = 0U;
    if (!read_reg(kRegChipIdH, id_h) || !read_reg(kRegChipIdL, id_l)) {
        return 0U;
    }
    return static_cast<uint16_t>((static_cast<uint16_t>(id_h) << 8U) | id_l);
}

} // namespace camera
