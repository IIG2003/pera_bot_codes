module;

#include <cstdint>
#include "stm32h7xx.h"

export module uart2_rx;

// Interrupt-driven USART2 receive ring buffer (ESP32-CAM link, PD6 RX).
//
// USART2 runs without its FIFO, so RDR holds ONE byte (~87 us at 115200). The main loop
// regularly blocks for several ms (QTR-8RC discharge timing, 8x VL53L0X I2C polls, $IR/$TOF
// TX, debugger halts), so polling RDR from the loop lost bytes to overrun: $PB packets got
// corrupted, $IRON/$TOFSCAN/$CAL commands vanished, and OTA frames failed their XOR check.
// The ISR drains RDR as each byte lands; vision::poll() and the OTA reader pop from here.
export namespace uart2_rx {

inline constexpr uint32_t kSize = 1024U; // Power of two
inline volatile uint8_t  g_buf[kSize]{};
inline volatile uint32_t g_head = 0U;     // Written by ISR only
inline volatile uint32_t g_tail = 0U;     // Written by main loop only
inline volatile uint32_t g_dropped = 0U;  // Bytes lost because the ring was full

// Call from USART2_IRQHandler
inline void on_irq() {
    const uint32_t isr = USART2->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }
    while (USART2->ISR & USART_ISR_RXNE_RXFNE) {
        const uint8_t b = static_cast<uint8_t>(USART2->RDR & 0xFFU);
        const uint32_t h = g_head;
        const uint32_t next = (h + 1U) & (kSize - 1U);
        if (next == g_tail) { g_dropped = g_dropped + 1U; continue; }
        g_buf[h] = b;
        g_head = next;
    }
}

// Enable RXNE interrupt + NVIC. Call after USART2 is configured & enabled.
inline void enable() {
    g_head = 0U;
    g_tail = 0U;
    USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    USART2->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
    // Direct NVIC writes: CMSIS NVIC_* helpers are static inline (TU-local, unusable in a module)
    constexpr uint32_t irq = static_cast<uint32_t>(USART2_IRQn);
    NVIC->IP[irq] = static_cast<uint8_t>(5U << (8U - __NVIC_PRIO_BITS));
    NVIC->ISER[irq >> 5U] = (1UL << (irq & 0x1FU));
}

inline bool pop(uint8_t &out) {
    const uint32_t t = g_tail;
    if (t == g_head) return false;
    out = g_buf[t];
    g_tail = (t + 1U) & (kSize - 1U);
    return true;
}

} // namespace uart2_rx
