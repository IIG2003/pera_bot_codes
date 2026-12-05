module;
#include "main.h"

export module led;

namespace led {

export inline void toggle() noexcept {
    HAL_GPIO_TogglePin(LED_USER_GPIO_Port, LED_USER_Pin);
}

export inline void set(bool on) noexcept {
    HAL_GPIO_WritePin(LED_USER_GPIO_Port, LED_USER_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

} // namespace led
