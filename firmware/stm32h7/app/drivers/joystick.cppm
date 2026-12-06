module;

#include <cstdint>
#include "stm32h7xx_hal.h"

export module joystick;

// =============================================================================================
// 5-way joystick module (MD1073: UP / DWN / LFT / RHT / MID + SET + RST, common COM pin).
// COM -> GND, every key -> one GPIO with the internal pull-up: idle high, pressed low.
// All 7 keys sit on ONE row of header J3 (odd pins 7..19), COM on J3 pin 3/4 (GND):
//
//   J3 pin  7 PB15 UP     9 PB13 DWN    11 PB11 LFT    13 PE15 RHT
//   J3 pin 15 PE13 MID   17 PE11 SET    19 PE9  RST    (21 PE7 spare)
//
// "RST" is an ordinary key (not wired to NRST). Module unplugged = all keys idle (pull-ups).
// poll() returns press events: 20 ms debounce per key, auto-repeat on held UP / DWN,
// and a separate "long press" event for keys held 1 s.
// =============================================================================================

export namespace joystick {

enum Key : uint8_t { Up = 0, Down, Left, Right, Mid, Set, Rst, kCount };

struct Events {
    uint8_t pressed = 0;    // bit k = key k went down (or auto-repeated)
    uint8_t longpress = 0;  // bit k = key k held for 1 s (once per hold)
    uint8_t held = 0;       // bit k = key k down now (debounced)
};

namespace detail {
struct Pin { GPIO_TypeDef *port; uint8_t pin; };
inline const Pin kPins[kCount] = {
    {GPIOB, 15U}, {GPIOB, 13U}, {GPIOB, 11U}, {GPIOE, 15U}, {GPIOE, 13U}, {GPIOE, 11U}, {GPIOE, 9U},
};
inline constexpr uint32_t kDebounceMs = 20U, kRepeatDelayMs = 400U, kRepeatMs = 150U, kLongMs = 1000U;

inline uint8_t  stable = 0U;              // Debounced state
inline uint8_t  raw_last = 0U;
inline uint32_t raw_since[kCount]{};
inline uint32_t down_since[kCount]{};
inline uint32_t next_repeat[kCount]{};
inline uint8_t  long_sent = 0U;
}

inline void init() {
    using namespace detail;
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;
    for (const Pin &p : kPins) {
        p.port->MODER &= ~(3U << (p.pin * 2U));                                        // Input
        p.port->PUPDR = (p.port->PUPDR & ~(3U << (p.pin * 2U))) | (1U << (p.pin * 2U)); // Pull-up
    }
}

inline uint8_t read_raw() {
    uint8_t m = 0U;
    for (uint8_t k = 0U; k < kCount; ++k)
        if ((detail::kPins[k].port->IDR & (1U << detail::kPins[k].pin)) == 0U) m = static_cast<uint8_t>(m | (1U << k));
    return m;
}

// Call every main-loop pass (cheap: 7 IDR reads)
inline Events poll(uint32_t now) {
    using namespace detail;
    Events ev{};
    const uint8_t raw = read_raw();
    for (uint8_t k = 0U; k < kCount; ++k) {
        const uint8_t bit = static_cast<uint8_t>(1U << k);
        if ((raw ^ raw_last) & bit) raw_since[k] = now;          // Raw level changed: restart debounce
        const bool rdown = raw & bit, sdown = stable & bit;
        if (rdown != sdown && (now - raw_since[k]) >= kDebounceMs) {
            stable = static_cast<uint8_t>(stable ^ bit);
            if (rdown) {
                ev.pressed = static_cast<uint8_t>(ev.pressed | bit);
                down_since[k] = now;
                next_repeat[k] = now + kRepeatDelayMs;
                long_sent = static_cast<uint8_t>(long_sent & ~bit);
            }
        } else if (sdown) {
            if ((k == Up || k == Down) && static_cast<int32_t>(now - next_repeat[k]) >= 0) {
                next_repeat[k] = now + kRepeatMs;
                ev.pressed = static_cast<uint8_t>(ev.pressed | bit);
            }
            if (!(long_sent & bit) && (now - down_since[k]) >= kLongMs) {
                long_sent = static_cast<uint8_t>(long_sent | bit);
                ev.longpress = static_cast<uint8_t>(ev.longpress | bit);
            }
        }
    }
    raw_last = raw;
    ev.held = stable;
    return ev;
}

} // namespace joystick
