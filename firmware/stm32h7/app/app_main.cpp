#include <cstdint>
#include <cstdio>
#include "main.h"
#include "app_main.h"

import led;
import vision_uart;
import qtr8rc;
import vl53l0x;
import ota_flash;
import uart2_rx;
import sdlog;
import motor;

/* Exposed in RAM so PeraBots Studio / OpenOCD CLI can inspect all sensors live */
extern "C" {
volatile uint32_t g_vision_rx_count = 0U;
volatile uint8_t  g_vision_obj      = 0U;
volatile uint8_t  g_vision_path     = 0U;
volatile int16_t  g_vision_obj_dx   = 0;
volatile int16_t  g_vision_line_err = 0;

volatile uint16_t g_qtr_raw[8]      = {};
volatile uint16_t g_qtr_norm[8]     = {};
volatile int16_t  g_qtr_pos         = 0;
volatile uint8_t  g_qtr_ir_on       = 1U;
volatile uint8_t  g_qtr_ir_cmd      = 1U;

volatile uint8_t  g_tof_mask        = 0U;
volatile uint16_t g_tof_mm[8]       = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};
volatile uint8_t  g_tof_rescan_cmd  = 0U;
volatile uint8_t  g_esp_cmd         = 0U; // Studio -> STM32 -> PD5 TX -> ESP32 GPIO 14 RX!

// microSD logger status (read by Studio over ST-Link)
volatile uint8_t  g_sd_state        = 0U; // 0 no card, 1 logging, 2 error, 3 paused
volatile uint32_t g_sd_file         = 0U; // LOGnnnnn.CSV index
volatile uint32_t g_sd_bytes        = 0U; // Bytes in the current file
volatile uint32_t g_sd_errors       = 0U;
volatile uint32_t g_sd_dropped      = 0U;
volatile uint32_t g_sd_max_write_us = 0U;
volatile uint8_t  g_reset_cause     = 0U; // 0 power-on, 1 NRST pin, 2 software, 3 IWDG, 4 brownout, 5 other

// Drive train (Studio over ST-Link writes the *_req fields; telemetry for Studio / OpenOCD)
volatile uint8_t  g_mot_cmd         = 0U;      // 'w' 's' 'a' 'd' 'x' 'k' (keepalive) 'r' (reset encoders)
volatile int16_t  g_mot_speed_req   = -1;      // 0..255 sets the base speed, -1 = none
volatile int32_t  g_enc_left        = 0;
volatile int32_t  g_enc_right       = 0;
volatile int16_t  g_pwm_left        = 0;
volatile int16_t  g_pwm_right       = 0;
volatile int16_t  g_mot_base        = 160;
volatile uint8_t  g_mot_mode        = 'x';

void SysTick_Handler(void) {
    HAL_IncTick();
}

void USART2_IRQHandler(void) {
    uart2_rx::on_irq();
}

// 1 kHz drive-train tick (encoders, fail-safe, slew, PWM): independent of main-loop stalls
void TIM6_DAC_IRQHandler(void) {
    if (TIM6->SR & TIM_SR_UIF) {
        TIM6->SR = ~TIM_SR_UIF;
        motor::tick_1khz();
    }
}
}

static vision::Packet  g_pkt{};
static qtr8rc::Reading g_ir{};
static vl53l0x::State  g_tof{};
static uint32_t g_last_blink_ms = 0U;
static uint32_t g_last_cal_ms   = 0U;
static uint32_t g_last_sens_ms  = 0U;
static uint32_t g_last_log_ms   = 0U;
static uint32_t g_last_enc_ms   = 0U;

static void motor_command(char c) {
    switch (c) {
        case 'w': case 's': case 'a': case 'd': case 'x': motor::drive(c); break;
        case 'k': motor::keepalive(); break;
        case 'r': motor::reset_encoders(); break;
        default: break;
    }
}
static uint8_t  g_logged_tof_mask = 0U;
static uint32_t g_logged_uart_drops = 0U;
static bool     g_logged_ota    = false;

static constexpr const char *kResetNames[] = {"POWERON", "NRST", "SW", "IWDG", "BROWNOUT", "OTHER"};

// Why did we boot? Read before anything else, then clear (RM0433 RCC_RSR). Logged on the SD card,
// so a reset loop (watchdog / brownout) is visible after a run even with no Mac attached.
static uint8_t read_reset_cause() {
    const uint32_t rsr = RCC->RSR;
    RCC->RSR |= RCC_RSR_RMVF;
    if (rsr & RCC_RSR_IWDG1RSTF) return 3U;
    if (rsr & RCC_RSR_BORRSTF)   return (rsr & RCC_RSR_PORRSTF) ? 0U : 4U; // BOR is also set on power-on
    if (rsr & RCC_RSR_SFTRSTF)   return 2U;
    if (rsr & RCC_RSR_PORRSTF)   return 0U;
    if (rsr & RCC_RSR_PINRSTF)   return 1U;
    return 5U;
}

static void publish_sd_stats() {
    const auto s = sdlog::stats();
    g_sd_state        = static_cast<uint8_t>(s.state);
    g_sd_file         = s.file_index;
    g_sd_bytes        = s.file_bytes;
    g_sd_errors       = s.errors;
    g_sd_dropped      = s.dropped;
    g_sd_max_write_us = s.max_write_us;
}
// Remote calibration window: Studio 'cal' ($CAL) wipes QTR min/max, so it must also sweep-learn
// for a while. Before, only a physically HELD K1 button learned, so a remote 'cal' left every
// channel at norm=0 (line sensor dead) until someone pressed K1.
static constexpr uint32_t kRemoteCalMs = 5000U;
static uint32_t g_cal_until_ms  = 0U;

static void init_cal_button() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;
    GPIOE->MODER &= ~(3U << (3U * 2U));
    GPIOE->PUPDR &= ~(3U << (3U * 2U));
    GPIOE->PUPDR |=  (1U << (3U * 2U));
}

static bool cal_button_pressed() {
    return (GPIOE->IDR & (1U << 3U)) == 0U;
}

static void init_iwdg_watchdog() {
    // RM0433: MUST write 0xCCCC first to start IWDG1/LSI clock, otherwise IWDG1->SR never clears!
    IWDG1->KR  = 0xCCCCU; // Start hardware watchdog (enables LSI clock)
    IWDG1->KR  = 0x5555U; // Unlock PR & RLR registers
    IWDG1->PR  = 4U;      // Prescaler /64 -> 500 Hz
    IWDG1->RLR = 1000U;   // 2.0 s timeout
    for (uint32_t guard = 0U; guard < 200000U && IWDG1->SR != 0U; ++guard) {}
    IWDG1->KR  = 0xAAAAU; // Reload counter
}

static inline void feed_watchdog() {
    IWDG1->KR = 0xAAAAU;
}

extern "C" void app_init(void) {
    g_reset_cause = read_reset_cause();
    led::init();
    init_cal_button();
    qtr8rc::init();         // D1..D8 = PC0,PC2,PA0,PA2,PA4,PA6,PC4,PB0 | IR = PE6
    vl53l0x::init_all(g_tof); // I2C1 (PB8/PB9) + XSHUT = PB2,PE8,PE10,PE12,PE14,PB10,PB12,PB14
    g_tof_mask = g_tof.online_mask;
    vision::init();         // USART2: PD6 (RX) <- ESP32 GPIO 13, PD5 (TX) -> ESP32 GPIO 14
    motor::init();          // TB6612FNG PD8-PD15 + encoders PC6/PC7 (TIM8), PA8/PA9 (TIM1), 1 kHz TIM6

    char note[96];
    std::snprintf(note, sizeof(note), "reset=%s,tof_mask=0x%02X", kResetNames[g_reset_cause],
                  static_cast<unsigned>(g_tof.online_mask));
    sdlog::init(note,
        "t_ms,ir_on,qtr_pos,q1,q2,q3,q4,q5,q6,q7,q8,tof_mask,tof1,tof2,tof3,tof4,tof5,tof6,tof7,tof8,"
        "vis_rx,obj,obj_dx,obj_dist,path,line_err,line_ang,uart_tx_drop,tof_bus_rec,enc_l,enc_r,pwm_l,pwm_r\n");
    sdlog::event("boot reset=%s tof_online=0x%02X", kResetNames[g_reset_cause],
                 static_cast<unsigned>(g_tof.online_mask));
    g_logged_tof_mask = g_tof.online_mask;
    publish_sd_stats();
    init_iwdg_watchdog();
}

extern "C" void app_loop(void) {
    feed_watchdog();
    // 1) Poll ESP32-CAM vision packets & wireless host commands
    vision::HostCmds cmds{};
    if (vision::poll(g_pkt, cmds)) {
        g_vision_rx_count = g_pkt.rx_count;
        g_vision_obj      = static_cast<uint8_t>(g_pkt.obj_color);
        g_vision_path     = static_cast<uint8_t>(g_pkt.path_state);
        g_vision_obj_dx   = g_pkt.obj_dx;
        g_vision_line_err = g_pkt.line_err;
    }
    if (cmds.ir_toggle) g_qtr_ir_cmd = qtr8rc::ir_enabled() ? 0U : 1U;
    if (cmds.ir_on)     g_qtr_ir_cmd = 1U;
    if (cmds.ir_off)    g_qtr_ir_cmd = 0U;
    if (cmds.tof_scan)  g_tof_rescan_cmd = 1U;
    if (cmds.motor)     motor_command(cmds.motor);
    if (cmds.motor_speed >= 0) motor::set_base(cmds.motor_speed);
    if (g_mot_cmd != 0U) {           // From Studio over ST-Link
        const char c = static_cast<char>(g_mot_cmd);
        g_mot_cmd = 0U;
        motor_command(c);
    }
    if (g_mot_speed_req >= 0) {
        motor::set_base(g_mot_speed_req);
        g_mot_speed_req = -1;
    }
    {
        const auto mt = motor::telemetry();
        g_enc_left = mt.left_ticks;  g_enc_right = mt.right_ticks;
        g_pwm_left = mt.left_pwm;    g_pwm_right = mt.right_pwm;
        g_mot_base = mt.base;        g_mot_mode = static_cast<uint8_t>(mt.mode);
    }
    if (cmds.cal) {
        sdlog::event("cal remote");
        qtr8rc::reset_calibration();
        g_cal_until_ms = HAL_GetTick() + kRemoteCalMs; // Sweep the robot over line + floor now
        vision::send_cmd('\n');
        vision::send_cmd('W');
    }
    const bool want_ir = (g_qtr_ir_cmd != 0U);
    if (want_ir != qtr8rc::ir_enabled()) {
        sdlog::event("ir %s", want_ir ? "on" : "off");
        qtr8rc::set_ir(want_ir);
    }

    // Forward any Studio/host command to ESP32-CAM through STM32 PD5 TX -> ESP32 GPIO 14 RX!
    if (g_esp_cmd != 0U) {
        const char cmd = static_cast<char>(g_esp_cmd);
        g_esp_cmd = 0U;
        vision::send_cmd('\n'); // Guarantee ESP32 Serial2 parser is at line start
        vision::send_cmd(cmd);
    }

    // Allow hot-rescanning ToF sensors from Studio Console ('tof scan')!
    if (g_tof_rescan_cmd != 0U) {
        g_tof_rescan_cmd = 0U;
        sdlog::event("tof scan");
        vl53l0x::init_all(g_tof);
        g_tof_mask = g_tof.online_mask;
    }

    const uint32_t now = HAL_GetTick();

    // 2) Physical Calibration Button (K1 / PE3)
    const bool cal_held   = cal_button_pressed();
    const bool remote_cal = static_cast<int32_t>(g_cal_until_ms - now) > 0;
    if (cal_held && (now - g_last_cal_ms) > 500U) {
        if ((now - g_last_cal_ms) > 1500U) sdlog::event("cal button");
        g_last_cal_ms = now;
        qtr8rc::reset_calibration();
        vision::send_cmd('W');
    }

    // 3) Read QTR-8RC + all online VL53L0X ToF sensors every 30 ms (~33 Hz)
    // Pause UART telemetry TX while a wireless OTA update is in progress so ACKs stay clean!
    // 20 Hz drive-train telemetry to the ESP32-CAM -> Studio (same fields as the ESP32 sketch's T line)
    if (!ota::active() && (now - g_last_enc_ms) >= 50U) {
        // Fixed 20 Hz cadence (g_last_enc_ms = now drifted to ~16 Hz with loop jitter)
        g_last_enc_ms = ((now - g_last_enc_ms) > 500U) ? now : g_last_enc_ms + 50U;
        const auto mt = motor::telemetry();
        char eb[80];
        std::snprintf(eb, sizeof(eb), "$ENC,%lu,%ld,%ld,%d,%d,%d\n", static_cast<unsigned long>(now),
                      static_cast<long>(mt.left_ticks), static_cast<long>(mt.right_ticks),
                      static_cast<int>(mt.left_pwm), static_cast<int>(mt.right_pwm), static_cast<int>(mt.base));
        vision::send_str(eb);
    }

    if (!ota::active() && (now - g_last_sens_ms) >= 30U) {
        g_last_sens_ms = now;

        qtr8rc::read(g_ir, cal_held || remote_cal);
        for (int i = 0; i < 8; ++i) {
            g_qtr_raw[i]  = g_ir.raw_us[i];
            g_qtr_norm[i] = g_ir.norm[i];
        }
        g_qtr_pos   = g_ir.position;
        g_qtr_ir_on = g_ir.ir_on ? 1U : 0U;

        vl53l0x::poll_all(g_tof);
        g_tof_mask = g_tof.online_mask;
        for (int i = 0; i < 8; ++i) g_tof_mm[i] = g_tof.mm[i];

        char buf[96];
        std::snprintf(buf, sizeof(buf), "$IR,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d\n",
                      g_ir.ir_on ? 1U : 0U,
                      g_ir.norm[0], g_ir.norm[1], g_ir.norm[2], g_ir.norm[3],
                      g_ir.norm[4], g_ir.norm[5], g_ir.norm[6], g_ir.norm[7],
                      static_cast<int>(g_ir.position));
        vision::send_str(buf);

        std::snprintf(buf, sizeof(buf), "$TOF,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                      static_cast<unsigned>(g_tof.online_mask),
                      g_tof.mm[0], g_tof.mm[1], g_tof.mm[2], g_tof.mm[3],
                      g_tof.mm[4], g_tof.mm[5], g_tof.mm[6], g_tof.mm[7]);
        vision::send_str(buf);
    }

    // 4) microSD run log: 10 Hz telemetry row + change events, then one bounded write
    if (ota::active()) {
        if (!g_logged_ota) {           // An OTA ends in a reset: flush and close the file first
            g_logged_ota = true;
            motor::emergency_stop();   // The final bank copy runs with interrupts off: no PWM left on
            sdlog::event("ota begin");
            sdlog::close();
            publish_sd_stats();        // Status shows PAUSED during the OTA (was stale "logging")
        }
    } else {
        if (g_logged_ota) {            // OTA ended without the reset (aborted / timed out): log again
            g_logged_ota = false;
            sdlog::resume();
            sdlog::event("ota aborted, logging resumed");
        }
        if (g_tof.online_mask != g_logged_tof_mask) {
            sdlog::event("tof online 0x%02X -> 0x%02X", static_cast<unsigned>(g_logged_tof_mask),
                         static_cast<unsigned>(g_tof.online_mask));
            g_logged_tof_mask = g_tof.online_mask;
        }
        if (vision::g_tx_dropped != g_logged_uart_drops) {
            sdlog::event("uart tx dropped %lu", static_cast<unsigned long>(vision::g_tx_dropped));
            g_logged_uart_drops = vision::g_tx_dropped;
        }
        if ((now - g_last_log_ms) >= 100U) {
            // Fixed 10 Hz cadence (g_last_log_ms = now drifted to ~8.5 Hz with loop jitter);
            // resync after a long stall instead of bursting catch-up rows
            g_last_log_ms = ((now - g_last_log_ms) > 1000U) ? now : g_last_log_ms + 100U;
            const auto mt = motor::telemetry();
            sdlog::line("%lu,%u,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%lu,%u,%d,%d,%u,%d,%d,%lu,%lu,%ld,%ld,%d,%d",
                        static_cast<unsigned long>(now), g_ir.ir_on ? 1U : 0U, static_cast<int>(g_ir.position),
                        g_ir.norm[0], g_ir.norm[1], g_ir.norm[2], g_ir.norm[3],
                        g_ir.norm[4], g_ir.norm[5], g_ir.norm[6], g_ir.norm[7],
                        static_cast<unsigned>(g_tof.online_mask),
                        g_tof.mm[0], g_tof.mm[1], g_tof.mm[2], g_tof.mm[3],
                        g_tof.mm[4], g_tof.mm[5], g_tof.mm[6], g_tof.mm[7],
                        static_cast<unsigned long>(g_pkt.rx_count), static_cast<unsigned>(g_pkt.obj_color),
                        static_cast<int>(g_pkt.obj_dx), static_cast<int>(g_pkt.obj_dist),
                        static_cast<unsigned>(g_pkt.path_state), static_cast<int>(g_pkt.line_err),
                        static_cast<int>(g_pkt.line_angle),
                        static_cast<unsigned long>(vision::g_tx_dropped),
                        static_cast<unsigned long>(g_tof.bus_recoveries),
                        static_cast<long>(mt.left_ticks), static_cast<long>(mt.right_ticks),
                        static_cast<int>(mt.left_pwm), static_cast<int>(mt.right_pwm));
        }
        sdlog::service(now);
        publish_sd_stats();
    }

    // 5) Status LED heartbeat
    uint32_t period_ms = 800U;
    if (g_pkt.rx_count > 0U || g_tof.online_mask != 0U) {
        period_ms = (g_pkt.obj_color != vision::ObjColor::None) ? 100U : 300U;
    }
    if ((now - g_last_blink_ms) >= period_ms) {
        g_last_blink_ms = now;
        led::toggle();
    }
}
