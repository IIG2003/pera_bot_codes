#ifndef PB_PLATFORM_H
#define PB_PLATFORM_H
/*
 * Target-specific helpers. The SIL simulator (sim/stm32shim) provides its own pb_platform.h with
 * the same API, so these few spots run on macOS too. On the STM32 everything compiles to the same
 * code as before.
 */
#include <cstdint>

/* Code that must run from RAM (OTA bank copy): placed in DTCM via the .data section */
#define PB_RAMFUNC __attribute__((section(".data.ota_ram"), noinline))

namespace pb {
/* Internal flash is memory-mapped at its physical address */
inline volatile uint8_t *flash_ptr(uint32_t addr) { return reinterpret_cast<volatile uint8_t *>(addr); }
/* Source-buffer address argument of HAL_FLASH_Program (32-bit address on the MCU) */
inline uint32_t data_addr(const void *p) { return reinterpret_cast<uint32_t>(p); }
} // namespace pb

#endif
