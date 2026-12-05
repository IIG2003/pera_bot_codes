#ifndef PB_PLATFORM_H
#define PB_PLATFORM_H
// SIL version of stm32h7/app/pb_platform.h: flash lives in a file-backed mapping that survives
// simulated resets (so an OTA's bank copy is really there after the reboot).
#include <cstdint>

#define PB_RAMFUNC __attribute__((noinline))

extern "C" volatile uint8_t *pbsim_flash_ptr(uint32_t addr);

namespace pb {
inline volatile uint8_t *flash_ptr(uint32_t addr) { return pbsim_flash_ptr(addr); }
inline uintptr_t data_addr(const void *p) { return reinterpret_cast<uintptr_t>(p); }
} // namespace pb

#endif
