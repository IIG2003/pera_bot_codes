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

void SysTick_Handler(void) {
    HAL_IncTick();
}

void USART2_IRQHandler(void) {
    uart2_rx::on_irq();
}
}

static vision::Packet  g_pkt{};
static qtr8rc::Reading g_ir{};
static vl53l0x::State  g_tof{};
static uint32_t g_last_blink_ms = 0U;
static uint32_t g_last_cal_ms   = 0U;
static uint32_t g_last_sens_ms  = 0U;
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
    led::init();
    init_cal_button();
    qtr8rc::init();         // D1..D8 = PC0,PC2,PA0,PA2,PA4,PA6,PC4,PB0 | IR = PE6
    vl53l0x::init_all(g_tof); // I2C1 (PB8/PB9) + XSHUT = PB2,PE8,PE10,PE12,PE14,PB10,PB12,PB14
    g_tof_mask = g_tof.online_mask;
    vision::init();         // USART2: PD6 (RX) <- ESP32 GPIO 13, PD5 (TX) -> ESP32 GPIO 14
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
    if (cmds.cal) {
        qtr8rc::reset_calibration();
        g_cal_until_ms = HAL_GetTick() + kRemoteCalMs; // Sweep the robot over line + floor now
        vision::send_cmd('\n');
        vision::send_cmd('W');
    }
    const bool want_ir = (g_qtr_ir_cmd != 0U);
    if (want_ir != qtr8rc::ir_enabled()) {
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
        vl53l0x::init_all(g_tof);
        g_tof_mask = g_tof.online_mask;
    }

    const uint32_t now = HAL_GetTick();

    // 2) Physical Calibration Button (K1 / PE3)
    const bool cal_held   = cal_button_pressed();
    const bool remote_cal = static_cast<int32_t>(g_cal_until_ms - now) > 0;
    if (cal_held && (now - g_last_cal_ms) > 500U) {
        g_last_cal_ms = now;
        qtr8rc::reset_calibration();
        vision::send_cmd('W');
    }

    // 3) Read QTR-8RC + all online VL53L0X ToF sensors every 30 ms (~33 Hz)
    // Pause UART telemetry TX while a wireless OTA update is in progress so ACKs stay clean!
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

    // 4) Status LED heartbeat
    uint32_t period_ms = 800U;
    if (g_pkt.rx_count > 0U || g_tof.online_mask != 0U) {
        period_ms = (g_pkt.obj_color != vision::ObjColor::None) ? 100U : 300U;
    }
    if ((now - g_last_blink_ms) >= period_ms) {
        g_last_blink_ms = now;
        led::toggle();
    }
}
