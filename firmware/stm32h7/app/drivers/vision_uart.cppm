module;

#include <cstdint>
#include <cstring>
#include "stm32h7xx.h"

export module vision_uart;

import ota_flash;
import uart2_rx;

export namespace vision {

enum class ObjColor : uint8_t {
    None   = 0,
    Red    = 1,
    Green  = 2,
    Yellow = 3,
    Blue   = 4,
};

enum class PathState : uint8_t {
    Straight   = 0,
    CurveLeft  = 1,
    CurveRight = 2,
    LeftTurn   = 3,
    RightTurn  = 4,
    TJunction  = 5,
    Cross      = 6,
    DeadEnd    = 7,
};

enum class FloorColor : uint8_t {
    Unknown = 0,
    Black   = 1,
    White   = 2,
    Red     = 3,
    Blue    = 4,
    Green   = 5,
};

struct Packet {
    uint32_t   rx_count    = 0;
    ObjColor   obj_color   = ObjColor::None;
    PathState  path_state  = PathState::Straight;
    FloorColor floor_color = FloorColor::Unknown;
    int16_t    obj_dx      = 0;
    int16_t    obj_dist    = 0;
    int16_t    line_err    = 0;
    int16_t    line_angle  = 0;
    int16_t    gap_deg     = 0; // Best passable >= 18 cm corridor angle (-35..+35 deg, + = CCW left)
    int16_t    gap_cm      = 0; // Bottleneck clear depth along best corridor (0..90 cm)
    // camera wall finder, left / centre / right: angle of the wall's foot below the image centre (0.1 deg);
    // 9999 = floor clear to the top of the view, -9999 = unknown (older camera firmware, no floor reference)
    int16_t    wall_a10[3]  = {-9999, -9999, -9999};
};

namespace detail {
inline char     line_buf[128]{};
inline uint8_t  line_len = 0;
inline bool     ota_magic_a5 = false;

inline int16_t parse_i16(const char *&p) {
    int sign = 1;
    if (*p == '-') { sign = -1; ++p; }
    else if (*p == '+') { ++p; }
    int val = 0;
    while (*p >= '0' && *p <= '9') {
        val = val * 10 + (*p - '0');
        ++p;
    }
    if (*p == ',') ++p;
    return static_cast<int16_t>(val * sign);
}

inline void skip_token(const char *&p) {
    while (*p && *p != ',') ++p;
    if (*p == ',') ++p;
}

inline ObjColor parse_color(const char *s) {
    if (std::strncmp(s, "RED", 3) == 0)    return ObjColor::Red;
    if (std::strncmp(s, "GREEN", 5) == 0)  return ObjColor::Green;
    if (std::strncmp(s, "YELLOW", 6) == 0) return ObjColor::Yellow;
    if (std::strncmp(s, "BLUE", 4) == 0)   return ObjColor::Blue;
    return ObjColor::None;
}

inline PathState parse_path(const char *s) {
    if (std::strncmp(s, "CURVE_LEFT", 10) == 0)  return PathState::CurveLeft;
    if (std::strncmp(s, "CURVE_RIGHT", 11) == 0) return PathState::CurveRight;
    if (std::strncmp(s, "LEFT_TURN", 9) == 0)    return PathState::LeftTurn;
    if (std::strncmp(s, "RIGHT_TURN", 10) == 0)  return PathState::RightTurn;
    if (std::strncmp(s, "T_JUNCTION", 10) == 0)  return PathState::TJunction;
    if (std::strncmp(s, "CROSS", 5) == 0)        return PathState::Cross;
    if (std::strncmp(s, "DEAD_END", 8) == 0)     return PathState::DeadEnd;
    return PathState::Straight;
}

inline FloorColor parse_floor(const char *s) {
    if (std::strncmp(s, "BLACK", 5) == 0) return FloorColor::Black;
    if (std::strncmp(s, "WHITE", 5) == 0) return FloorColor::White;
    if (std::strncmp(s, "RED",   3) == 0) return FloorColor::Red;
    if (std::strncmp(s, "BLUE",  4) == 0) return FloorColor::Blue;
    if (std::strncmp(s, "GREEN", 5) == 0) return FloorColor::Green;
    return FloorColor::Unknown;
}
} // namespace detail

// Configure USART2 on PD5 (TX) / PD6 (RX) @ 115200 baud (APB1 = 120 MHz, AF7)
inline void init() {
    RCC->AHB4ENR  |= RCC_AHB4ENR_GPIODEN;
    RCC->APB1LENR |= RCC_APB1LENR_USART2EN;
    (void)RCC->APB1LENR;

    // PD5 = TX (AF7), PD6 = RX (AF7)
    GPIOD->MODER  &= ~((3U << (5U * 2U)) | (3U << (6U * 2U)));
    GPIOD->MODER  |=  ((2U << (5U * 2U)) | (2U << (6U * 2U)));
    GPIOD->PUPDR  &= ~((3U << (5U * 2U)) | (3U << (6U * 2U)));
    GPIOD->PUPDR  |=  (1U << (6U * 2U)); // Pull-up on RX
    GPIOD->AFR[0] &= ~((0xFU << (5U * 4U)) | (0xFU << (6U * 4U)));
    GPIOD->AFR[0] |=  ((7U << (5U * 4U)) | (7U << (6U * 4U)));

    USART2->CR1 = 0U;
    USART2->BRR = 120000000U / 115200U; // 1041 (0.03% error @ 120 MHz D2PCLK1)
    USART2->CR1 = USART_CR1_RE | USART_CR1_TE | USART_CR1_UE;
    uart2_rx::enable(); // Interrupt-driven RX: no more overrun-lost bytes while the loop is busy
}

// Bytes dropped because the transmitter stayed busy past the guard (read via ST-Link:
// symbol vision::g_tx_dropped). Previously these vanished without a trace.
inline volatile uint32_t g_tx_dropped = 0U;

// Send a single control byte to ESP32-CAM over USART2 (PD5 TX -> ESP32 GPIO 14 RX)
// Bounded wait (~2 ms max) so a UART glitch can never lock up the robot control loop!
inline void send_cmd(char c) {
    for (uint32_t guard = 0U; guard < 100000U; ++guard) {
        if ((USART2->ISR & USART_ISR_TXE_TXFNF) != 0U) {
            USART2->TDR = static_cast<uint8_t>(c);
            return;
        }
    }
    g_tx_dropped = g_tx_dropped + 1U;
}

inline void send_str(const char *s) {
    while (*s) send_cmd(*s++);
}

struct HostCmds {
    char motor     = 0;      // $MOT,<c>: w/s/a/d/q/e/L/l/J/j drive, x stop, k keepalive, r reset encoders
    int  motor_speed = -1;   // $SPD,<0..255>
    bool motor_raw = false;  // $RAW,<left_pwm>,<right_pwm> (-255..255, slew-limited)
    int16_t raw_l  = 0;
    int16_t raw_r  = 0;
    int8_t  servo_ch  = -1;  // $SRV,<ch 0..3>,<deg>
    int16_t servo_deg = 0;
    int8_t  servo_us_ch = -1; // $SRVU,<ch 0..3>,<us 0 or 500..2500> raw pulse calibration override
    uint16_t servo_us   = 0;
    bool ir_toggle = false;
    bool ir_on     = false;
    bool ir_off    = false;
    bool tof_scan  = false;
    bool cal       = false;
};

// Non-blocking poll: parses $PB,... vision packets AND wireless host commands from ESP32-CAM
inline bool poll(Packet &out, HostCmds &cmds) {
    bool updated = false;

    uint8_t raw = 0U;
    for (int rx_budget = 0; rx_budget < 512 && uart2_rx::pop(raw); ++rx_budget) {
        if (detail::ota_magic_a5) {
            detail::ota_magic_a5 = false;
            if (raw == 0x5AU) {
                detail::line_len = 0;
                ota::handle_uart2_frame();
                continue;
            }
        }
        if (raw == 0xA5U) {
            detail::ota_magic_a5 = true;
            continue;
        }

        const char ch = static_cast<char>(raw);
        if (ch == '\r') continue;
        if (ch == '\n') {
            detail::line_buf[detail::line_len] = '\0';
            detail::line_len = 0;

            if (std::strncmp(detail::line_buf, "$PB,", 4) == 0) {
                const char *p = detail::line_buf + 4;
                out.obj_color = detail::parse_color(p);
                detail::skip_token(p);
                out.obj_dx   = detail::parse_i16(p);
                out.obj_dist = detail::parse_i16(p);
                out.path_state = detail::parse_path(p);
                detail::skip_token(p);
                out.line_err    = detail::parse_i16(p);
                out.line_angle  = detail::parse_i16(p);
                if (*p != '\0') {
                    out.floor_color = detail::parse_floor(p);
                    detail::skip_token(p);
                } else {
                    out.floor_color = FloorColor::Unknown;
                }
                out.gap_deg = (*p != '\0') ? detail::parse_i16(p) : 0;
                out.gap_cm  = (*p != '\0') ? detail::parse_i16(p) : 0;
                for (int k = 0; k < 3; ++k) out.wall_a10[k] = (*p != '\0') ? detail::parse_i16(p) : static_cast<int16_t>(-9999);
                out.rx_count++;
                updated = true;
            } else if (std::strncmp(detail::line_buf, "$IRTOG", 6) == 0) {
                cmds.ir_toggle = true;
            } else if (std::strncmp(detail::line_buf, "$IRON", 5) == 0) {
                cmds.ir_on = true;
            } else if (std::strncmp(detail::line_buf, "$IROFF", 6) == 0) {
                cmds.ir_off = true;
            } else if (std::strncmp(detail::line_buf, "$TOFSCAN", 8) == 0) {
                cmds.tof_scan = true;
            } else if (std::strncmp(detail::line_buf, "$CAL", 4) == 0) {
                cmds.cal = true;
            } else if (std::strncmp(detail::line_buf, "$MOT,", 5) == 0 && detail::line_buf[5] != '\0') {
                cmds.motor = detail::line_buf[5];
            } else if (std::strncmp(detail::line_buf, "$SPD,", 5) == 0) {
                const char *p = detail::line_buf + 5;
                cmds.motor_speed = detail::parse_i16(p);
            } else if (std::strncmp(detail::line_buf, "$RAW,", 5) == 0) {
                const char *p = detail::line_buf + 5;
                cmds.raw_l = detail::parse_i16(p);
                cmds.raw_r = detail::parse_i16(p);
                cmds.motor_raw = true;
            } else if (std::strncmp(detail::line_buf, "$SRV,", 5) == 0) {
                const char *p = detail::line_buf + 5;
                cmds.servo_ch = static_cast<int8_t>(detail::parse_i16(p));
                cmds.servo_deg = detail::parse_i16(p);
            } else if (std::strncmp(detail::line_buf, "$SRVU,", 6) == 0) {
                const char *p = detail::line_buf + 6;
                cmds.servo_us_ch = static_cast<int8_t>(detail::parse_i16(p));
                const int16_t us = detail::parse_i16(p);
                cmds.servo_us = (us > 0) ? static_cast<uint16_t>(us) : 0U;
            }
        } else if (detail::line_len < sizeof(detail::line_buf) - 1U) {
            detail::line_buf[detail::line_len++] = ch;
        } else {
            detail::line_len = 0;
        }
    }
    return updated;
}

} // namespace vision
