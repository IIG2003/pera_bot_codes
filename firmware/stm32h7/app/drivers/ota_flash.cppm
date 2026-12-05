module;

#include <cstdint>
#include <cstring>
#include "stm32h7xx_hal.h"

export module ota_flash;

import uart2_rx;

export namespace ota {

inline constexpr uint32_t kBank1Base  = 0x08000000U;
inline constexpr uint32_t kBank2Base  = 0x08100000U;
inline constexpr uint32_t kSectorSize = 128U * 1024U; // STM32H743 = 128 KB per sector
inline constexpr uint32_t kMaxAppSize = 512U * 1024U; // Up to 4 sectors (512 KB)

inline constexpr uint8_t kSubBegin = 0x10U;
inline constexpr uint8_t kSubData  = 0x11U;
inline constexpr uint8_t kSubEnd   = 0x12U;

inline constexpr uint8_t kAckOk    = 0x00U;
inline constexpr uint8_t kAckBusy  = 0x01U;
inline constexpr uint8_t kAckCrc   = 0x02U;
inline constexpr uint8_t kAckFlash = 0x03U;
inline constexpr uint8_t kAckDone  = 0x04U;

namespace detail {

inline uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
    crc = ~crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
    return ~crc;
}

inline void send_uart2_byte(uint8_t b) {
    while ((USART2->ISR & USART_ISR_TXE_TXFNF) == 0U) {}
    USART2->TDR = b;
}

inline void send_ack(uint8_t status, uint16_t seq) {
    send_uart2_byte(0x5AU);
    send_uart2_byte(0xA5U);
    send_uart2_byte(status);
    send_uart2_byte(static_cast<uint8_t>(seq & 0xFFU));
    send_uart2_byte(static_cast<uint8_t>((seq >> 8U) & 0xFFU));
}

inline bool read_uart2_byte_timeout(uint8_t &out, uint32_t timeout_ms) {
    const uint32_t t0 = HAL_GetTick();
    while (!uart2_rx::pop(out)) {
        if ((HAL_GetTick() - t0) >= timeout_ms) return false;
    }
    return true;
}

inline void feed_iwdg() { IWDG1->KR = 0xAAAAU; }

// D-cache invalidate by address (CMSIS SCB_InvalidateDCache_by_Addr is TU-local static inline)
void dcache_invalidate(uint32_t addr, uint32_t size) {
    if ((SCB->CCR & SCB_CCR_DC_Msk) == 0U) return;
    const uint32_t end = addr + size;
    __DSB();
    for (uint32_t a = addr & ~31U; a < end; a += 32U) SCB->DCIMVAC = a;
    __DSB();
    __ISB();
}

// Stretch IWDG1 to its maximum (~32 s) for the final Bank 1 erase/copy. A 128 KB sector erase
// can take > 2 s (datasheet max), and a watchdog reset half-way through erasing Bank 1 leaves
// no bootable firmware (recoverable only with an ST-Link). Runs from RAM, IRQs off.
__attribute__((section(".data.ota_ram"), noinline))
void iwdg_stretch_max() {
    IWDG1->KR  = 0x5555U;
    IWDG1->PR  = 6U;       // /256 -> 125 Hz
    IWDG1->RLR = 0x0FFFU;  // 4095 / 125 Hz = ~32.7 s
    for (uint32_t guard = 0U; guard < 2000000U && IWDG1->SR != 0U; ++guard) {}
    IWDG1->KR  = 0xAAAAU;
}

// Executes 100% from DTCMRAM (0x20000000) with interrupts disabled -> ZERO Flash fetches!
// Erases required Bank 1 sectors, copies Bank 2 -> Bank 1 (32-byte flash words), and resets MCU.
__attribute__((section(".data.ota_ram"), noinline, noreturn))
void ram_copy_bank2_to_bank1_and_reset(uint32_t size_bytes) {
    __disable_irq();
    __DSB();
    __ISB();
    iwdg_stretch_max();

    // Unlock Bank 1 Flash
    if (FLASH->CR1 & FLASH_CR_LOCK) {
        FLASH->KEYR1 = 0x45670123U;
        FLASH->KEYR1 = 0xCDEF89ABU;
    }

    // Clear all Bank 1 status flags
    FLASH->CCR1 = 0x0FEF0000U;

    const uint32_t num_sectors = (size_bytes + kSectorSize - 1U) / kSectorSize;
    for (uint32_t s = 0; s < num_sectors; ++s) {
        IWDG1->KR = 0xAAAAU; // Feed hardware watchdog between Bank 1 sector erases
        while (FLASH->SR1 & (FLASH_SR_BSY | FLASH_SR_QW)) {}
        FLASH->CR1 = FLASH_CR_SER | (3U << FLASH_CR_PSIZE_Pos) | (s << FLASH_CR_SNB_Pos);
        FLASH->CR1 |= FLASH_CR_START;
        __DSB();
        while (FLASH->SR1 & (FLASH_SR_BSY | FLASH_SR_QW)) {}
        FLASH->CCR1 = 0x0FEF0000U;
    }

    // Program Bank 1 from Bank 2 in 32-byte (8 x uint32_t) native STM32H7 flash words
    const uint32_t aligned_size = (size_bytes + 31U) & ~31U;
    FLASH->CR1 = FLASH_CR_PG | (3U << FLASH_CR_PSIZE_Pos);
    __DSB();

    const volatile uint32_t *src = reinterpret_cast<const volatile uint32_t *>(kBank2Base);
    volatile uint32_t       *dst = reinterpret_cast<volatile uint32_t *>(kBank1Base);

    for (uint32_t off = 0; off < aligned_size; off += 32U) {
        if ((off & 0x3FFU) == 0U) IWDG1->KR = 0xAAAAU; // Feed hardware watchdog during RAM copy
        while (FLASH->SR1 & (FLASH_SR_BSY | FLASH_SR_QW)) {}
        for (uint32_t w = 0; w < 8U; ++w) {
            dst[w] = src[w];
        }
        __DSB();
        while (FLASH->SR1 & (FLASH_SR_BSY | FLASH_SR_QW)) {}
        FLASH->CCR1 = 0x0FEF0000U;
        src += 8U;
        dst += 8U;
    }

    FLASH->CR1 = FLASH_CR_LOCK;
    __DSB();

    // Trigger Cortex-M7 system reset into freshly flashed Bank 1 firmware!
    SCB->AIRCR = (0x5FAUL << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
    __DSB();
    for (;;) {}
}

struct Session {
    bool     active       = false;
    uint32_t total_size   = 0U;
    uint32_t expected_crc = 0U;
    uint32_t written      = 0U;
    uint16_t next_seq     = 0U;
    uint32_t last_ms      = 0U; // Last OTA frame; session expires if the host goes away
    alignas(32) uint8_t word_buf[32]{};
    uint8_t  word_fill    = 0U;
};

inline Session g_sess{};

inline bool flush_flash_word(Session &s) {
    if (s.word_fill == 0U) return true;
    while (s.word_fill < 32U) s.word_buf[s.word_fill++] = 0xFFU;

    const uint32_t addr = kBank2Base + s.written;
    const HAL_StatusTypeDef st = HAL_FLASH_Program(
        FLASH_TYPEPROGRAM_FLASHWORD, addr,
        reinterpret_cast<uint32_t>(s.word_buf));
    s.word_fill = 0U;
    if (st != HAL_OK) return false;
    s.written += 32U;
    return true;
}

inline bool write_bytes_bank2(Session &s, const uint8_t *data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        s.word_buf[s.word_fill++] = data[i];
        if (s.word_fill == 32U) {
            if (!flush_flash_word(s)) return false;
        }
    }
    return true;
}

inline bool erase_bank2(uint32_t size_bytes) {
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);

    // One sector at a time, feeding IWDG1 (2 s) in between: a single HAL call erasing up to
    // 4 x 128 KB sectors takes several seconds and used to reset the MCU mid-OTA_BEGIN.
    const uint32_t n = (size_bytes + kSectorSize - 1U) / kSectorSize;
    for (uint32_t i = 0U; i < n; ++i) {
        feed_iwdg();
        FLASH_EraseInitTypeDef erase{};
        erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
        erase.Banks        = FLASH_BANK_2;
        erase.Sector       = FLASH_SECTOR_0 + i;
        erase.NbSectors    = 1U;
        erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
        uint32_t sector_err = 0U;
        if (HAL_FLASHEx_Erase(&erase, &sector_err) != HAL_OK) return false;
    }
    feed_iwdg();
    // D-cache may still hold Bank 2 lines from an earlier (failed) session's CRC pass
    dcache_invalidate(kBank2Base, n * kSectorSize);
    return true;
}

} // namespace detail

// Called by vision::poll() whenever binary OTA frame header 0xA5 0x5A arrives on USART2.
// Reads the frame payload and processes OTA_BEGIN / OTA_DATA / OTA_END safely into Bank 2.
inline void handle_uart2_frame() {
    uint8_t sub = 0U, len_lo = 0U, len_hi = 0U;
    if (!detail::read_uart2_byte_timeout(sub, 50U)) return;
    if (!detail::read_uart2_byte_timeout(len_lo, 50U)) return;
    if (!detail::read_uart2_byte_timeout(len_hi, 50U)) return;

    const uint16_t plen = static_cast<uint16_t>(len_lo) | (static_cast<uint16_t>(len_hi) << 8U);
    if (plen > 240U) { detail::send_ack(kAckFlash, 0U); return; }

    uint8_t payload[240];
    uint8_t calc_xor = sub ^ len_lo ^ len_hi;
    for (uint16_t i = 0; i < plen; ++i) {
        if (!detail::read_uart2_byte_timeout(payload[i], 50U)) return;
        calc_xor ^= payload[i];
    }
    uint8_t rx_xor = 0U;
    if (!detail::read_uart2_byte_timeout(rx_xor, 50U)) return;
    if (rx_xor != calc_xor) {
        detail::send_ack(kAckCrc, 0U);
        return;
    }

    auto &s = detail::g_sess;
    s.last_ms = HAL_GetTick();

    if (sub == kSubBegin && plen >= 9U) {
        uint32_t sz = 0U, crc = 0U;
        std::memcpy(&sz,  payload + 1, 4);
        std::memcpy(&crc, payload + 5, 4);
        if (sz == 0U || sz > kMaxAppSize) {
            detail::send_ack(kAckFlash, 0U);
            return;
        }
        s = detail::Session{};
        if (!detail::erase_bank2(sz)) {
            HAL_FLASH_Lock();
            detail::send_ack(kAckFlash, 0U);
            return;
        }
        s.active       = true;
        s.last_ms      = HAL_GetTick();
        s.total_size   = sz;
        s.expected_crc = crc;
        s.written      = 0U;
        s.next_seq     = 0U;
        s.word_fill    = 0U;
        detail::send_ack(kAckOk, 0U);
    } else if (sub == kSubData && plen >= 2U) {
        if (!s.active) { detail::send_ack(kAckBusy, 0U); return; }
        uint16_t seq = static_cast<uint16_t>(payload[0]) | (static_cast<uint16_t>(payload[1]) << 8U);
        if (seq + 1U == s.next_seq) {
            // Duplicate retry of previous chunk -> re-ACK cleanly
            detail::send_ack(kAckOk, seq);
            return;
        }
        if (seq != s.next_seq) {
            detail::send_ack(kAckCrc, s.next_seq);
            return;
        }
        if (!detail::write_bytes_bank2(s, payload + 2, plen - 2U)) {
            HAL_FLASH_Lock();
            s.active = false;
            detail::send_ack(kAckFlash, seq);
            return;
        }
        s.next_seq++;
        detail::send_ack(kAckOk, seq);
    } else if (sub == kSubEnd && plen >= 5U) {
        if (!s.active) { detail::send_ack(kAckBusy, 0U); return; }
        if (!detail::flush_flash_word(s)) {
            HAL_FLASH_Lock();
            s.active = false;
            detail::send_ack(kAckFlash, 0U);
            return;
        }
        HAL_FLASH_Lock();
        s.active = false;

        // Verify full CRC-32 directly over staged image in Bank 2 (0x08100000).
        // Invalidate first so the CPU reads what was programmed, not stale cached lines.
        detail::dcache_invalidate(kBank2Base, s.total_size);
        const uint8_t *b2 = reinterpret_cast<const uint8_t *>(kBank2Base);
        const uint32_t actual_crc = detail::crc32_update(0U, b2, s.total_size);
        if (actual_crc != s.expected_crc) {
            detail::send_ack(kAckCrc, 0U);
            return;
        }

        // CRC-32 verified 100%! Notify ESP32-CAM & host, wait for TX complete, swap & reboot!
        detail::send_ack(kAckDone, 0U);
        while ((USART2->ISR & USART_ISR_TC) == 0U) {}
        HAL_Delay(20U);

        detail::ram_copy_bank2_to_bank1_and_reset(s.total_size);
    }
}

// Expires an abandoned session (host/ESP-NOW link died mid-OTA). Without this, active() stayed
// true forever and the $IR/$TOF telemetry it pauses never came back until a reboot.
inline bool active() {
    auto &s = detail::g_sess;
    if (s.active && (HAL_GetTick() - s.last_ms) > 10000U) {
        HAL_FLASH_Lock();
        s.active = false;
    }
    return s.active;
}

} // namespace ota
