module;

#include <cstdint>
#include "stm32h7xx_hal.h"

export module rgb_led;

// =============================================================================================
// Alphatronic RGB SMD LED 5050 module (SKU E18 / KY-009, common cathode, silkscreen: - R G B)
//   IMPORTANT: This 5050 SMD board has NO on-board resistors! Put external series resistors on
//   the dot-board jumpers to protect the 3.3 V STM32H7 GPIO pins:
//     R = PE7 (J3 pin 21) -> 100-150 ohm -> JLED J26 (R)
//     G = PB1 (J3 pin 23) -> 22-47 ohm   -> JLED I26 (G)
//     B = PA7 (J3 pin 27) -> 22-47 ohm   -> JLED H26 (B)
//     - = GND             -> direct      -> JLED K26 (-)
//
// Status (highest first):
//   red blinking      fault: SD card error or a ToF sensor missing
//   green solid       run started (OLED menu START)
//   green short blink idle and healthy (1 flash / 2 s)
//   + blue            camera link alive (vision packets in the last 1.5 s): green + blue = cyan
// =============================================================================================

export namespace rgb_led {

enum Color : uint8_t { Off = 0, Red = 1, Green = 2, Blue = 4, Yellow = Red | Green, Cyan = Green | Blue,
                       Magenta = Red | Blue, White = Red | Green | Blue };

namespace detail {
inline uint8_t shown = 0xFFU;
inline void pin_out(GPIO_TypeDef *port, uint32_t pin) {
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
    port->OTYPER &= ~(1U << pin);
    port->BSRR = (1U << (pin + 16U));
}
inline void put(GPIO_TypeDef *port, uint32_t pin, bool on) { port->BSRR = on ? (1U << pin) : (1U << (pin + 16U)); }
}

inline void init() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;
    detail::pin_out(GPIOE, 7U);
    detail::pin_out(GPIOB, 1U);
    detail::pin_out(GPIOA, 7U);
}

inline void set(uint8_t c) {
    if (c == detail::shown) return;                 // only touch the pins on a change
    detail::shown = c;
    detail::put(GPIOE, 7U, c & Red);
    detail::put(GPIOB, 1U, c & Green);
    detail::put(GPIOA, 7U, c & Blue);
}

// Call every loop pass with the robot's state; picks the colour / blink by itself.
inline void status(uint32_t now, bool fault, bool running, bool camera_ok) {
    uint8_t c;
    if (fault)        c = ((now / 250U) & 1U) ? Red : Off;               // 2 Hz red blink
    else if (running) c = Green;
    else              c = ((now % 2000U) < 120U) ? Green : Off;          // short heartbeat flash
    if (camera_ok && !fault) c |= Blue;
    set(c);
}

inline uint8_t shown() { return detail::shown; }

} // namespace rgb_led
