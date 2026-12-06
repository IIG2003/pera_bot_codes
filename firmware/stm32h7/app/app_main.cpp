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
import mpu6050;
import odometry;
import oled;
import joystick;
import rgb_led;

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

// On-robot odometry (encoders + MPU-6050 gyro heading)
volatile int32_t  g_pose_x_mm       = 0;
volatile int32_t  g_pose_y_mm       = 0;
volatile int32_t  g_heading_cdeg    = 9000;   // 0.01 deg, CCW +, starts at 90 (= +Y)
volatile int32_t  g_heading_enc_cdeg = 9000;  // Encoder-only heading, for comparison
volatile int32_t  g_gyro_rate_cdps  = 0;
volatile uint8_t  g_gyro_ok         = 0U;     // 1 = gyro healthy + calibrated (heading from gyro)

// Main-loop health (also on the OLED SYS page)
volatile uint32_t g_loop_hz         = 0U;     // Passes in the last second
volatile uint32_t g_loop_max_us     = 0U;     // Longest pass in the last second
volatile uint8_t  g_oled_page_req   = 0xFFU;  // Studio / OpenOCD: set 0..4 to pick an OLED page
volatile uint8_t  g_oled_page       = 0U;     // Page shown now
volatile uint8_t  g_oled_on         = 1U;     // 0 = screen asleep
volatile uint8_t  g_oled_menu       = 0U;     // 1 = action menu open
volatile uint8_t  g_joy_keys        = 0U;     // Joystick keys held: bit0 UP 1 DWN 2 LFT 3 RHT 4 MID 5 SET 6 RST
volatile uint8_t  g_run_active      = 0U;     // 1 = run started from the OLED menu (mission logic hooks here)
volatile uint32_t g_run_start_ms    = 0U;
volatile uint8_t  g_rgb_led         = 0U;     // KY-016 colour shown: bit0 R, bit1 G, bit2 B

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
static uint32_t g_odo_reset_at  = 0U;     // Pending pose reset (after the ISR zeroes the encoders)
static int32_t  g_still_l = 0, g_still_r = 0;
static uint32_t g_still_since   = 0U;
static bool     g_gyro_was_ok   = false;

static void motor_command(char c) {
    switch (c) {
        case 'w': case 's': case 'a': case 'd': case 'x': motor::drive(c); break;
        case 'k': motor::keepalive(); break;
        case 'r': motor::reset_encoders(); g_odo_reset_at = HAL_GetTick() + 5U; break; // + pose reset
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

// =============================================================================================
// On-robot diagnostic OLED (SSD1306 128x64 on I2C4). 5 pages, redrawn at 5 Hz into RAM; the driver
// trickles changed 64-byte chunks to the panel. Pages auto-rotate every 4 s until K2 (PC5) is
// pressed; then K2 steps pages manually. Yellow band (rows 0-1): page title, uptime, link flags.
// =============================================================================================
namespace diag {
constexpr int kPages = 5;
constexpr const char *kTitles[kPages] = {"SYSTEM", "LINE", "TOF", "DRIVE", "VISION"};
constexpr const char *kColors[] = {"none", "RED", "GREEN", "YELLOW", "BLUE"};
constexpr const char *kPaths[]  = {"straight", "curve L", "curve R", "turn L", "turn R", "T-junct", "cross", "dead end"};

int      page = 0;
bool     manual = false;
uint32_t next_draw_ms = 0U, next_auto_ms = 4000U;
bool     k2_idle_level = true, k2_last = false;
uint32_t k2_change_ms = 0U;
uint32_t last_rx = 0U, last_rx_ms = 0U;
// Loop statistics
uint32_t loop_cyc_prev = 0U, loop_count = 0U, loop_max_us_win = 0U, loop_win_start_ms = 0U;

// K2 on the DevEBox board (PC5). Input with pull-up; the level sampled at boot is "released",
// so the button works whichever way the board wires it.
void k2_init() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN;
    (void)RCC->AHB4ENR;
    GPIOC->MODER &= ~(3U << (5U * 2U));
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3U << (5U * 2U))) | (1U << (5U * 2U));
    for (int i = 0; i < 200; ++i) __NOP();   // Pull-up settle
    k2_idle_level = (GPIOC->IDR & (1U << 5U)) != 0U;
}
bool k2_pressed_edge(uint32_t now) {   // Debounced press (30 ms)
    const bool down = ((GPIOC->IDR & (1U << 5U)) != 0U) != k2_idle_level;
    if (down == k2_last) return false;
    if ((now - k2_change_ms) < 30U) return false;
    k2_change_ms = now;
    k2_last = down;
    return down;
}

void loop_stats(uint32_t now) {
    const uint32_t c = DWT->CYCCNT;
    if (loop_count > 0U || loop_cyc_prev != 0U) {
        const uint32_t us = (c - loop_cyc_prev) / (SystemCoreClock / 1000000U); // Wrap-safe: diff first
        if (us > loop_max_us_win) loop_max_us_win = us;
    }
    loop_cyc_prev = c;
    ++loop_count;
    if ((now - loop_win_start_ms) >= 1000U) {
        g_loop_hz = loop_count * 1000U / (now - loop_win_start_ms);
        g_loop_max_us = loop_max_us_win;
        loop_count = 0U;
        loop_max_us_win = 0U;
        loop_win_start_ms = now;
    }
}

const char *sd_word() {
    switch (g_sd_state) { case 1: return "LOG"; case 2: return "ERR"; case 3: return "PAU"; default: return "---"; }
}

void header(uint32_t now) {
    const uint32_t s = now / 1000U;
    if (g_run_active) {
        const uint32_t rs = (now - g_run_start_ms) / 1000U;
        char rb[24];
        std::snprintf(rb, sizeof(rb), " RUN %02lu:%02lu   %-7s", static_cast<unsigned long>(rs / 60U),
                      static_cast<unsigned long>(rs % 60U), kTitles[page]);
        oled::text(0, 0, rb, true);
    } else
    oled::textf(0, 0, "%-7s %02lu:%02lu:%02lu %d/%d", kTitles[page], static_cast<unsigned long>(s / 3600U),
                static_cast<unsigned long>((s / 60U) % 60U), static_cast<unsigned long>(s % 60U), page + 1, kPages);
    const bool cam = (now - last_rx_ms) < 1500U && last_rx_ms != 0U;
    const auto gy = mpu6050::state();
    const char *g = gy.ok ? (gy.calibrated ? "ok" : "cal") : "--";
    int tof_n = 0;
    for (int i = 0; i < 8; ++i) tof_n += (g_tof.online_mask >> i) & 1;
    oled::textf(1, 0, "C:%s S:%s G:%-3s T%d/8", cam ? "ok" : "--", sd_word(), g, tof_n);
    oled::hline(0, 15, 128);
}

void page_system(uint32_t) {
    oled::textf(2, 0, "reset %s", kResetNames[g_reset_cause]);
    if (g_reset_cause == 3U || g_reset_cause == 4U) oled::text(2, 15, " ALERT", true);
    oled::textf(3, 0, "loop %luHz max %lums", static_cast<unsigned long>(g_loop_hz),
                static_cast<unsigned long>(g_loop_max_us / 1000U));
    oled::textf(4, 0, "uart rx %lu drop %lu", static_cast<unsigned long>(g_pkt.rx_count),
                static_cast<unsigned long>(vision::g_tx_dropped));
    oled::textf(5, 0, "sd %s #%lu %lukB", sd_word(), static_cast<unsigned long>(g_sd_file),
                static_cast<unsigned long>(g_sd_bytes / 1024U));
    oled::textf(6, 0, "sd err %lu drp %lu %lums", static_cast<unsigned long>(g_sd_errors),
                static_cast<unsigned long>(g_sd_dropped), static_cast<unsigned long>(g_sd_max_write_us / 1000U));
    const auto os = oled::status();
    oled::textf(7, 0, "oled %02X e%lu tofbus %lu", os.addr, static_cast<unsigned long>(os.errors),
                static_cast<unsigned long>(g_tof.bus_recoveries));
}

void page_line(uint32_t) {
    // 8 bars, 14 px wide, rows 17..48 (32 px tall) = norm 0..1000 (1000 = black line)
    for (int i = 0; i < 8; ++i) {
        const int h = static_cast<int>(g_ir.norm[i]) * 32 / 1000;
        oled::rect(i * 16 + 1, 17, 14, 32);
        oled::fill_rect(i * 16 + 1, 17 + 32 - h, 14, h);
    }
    // Line position marker under the bars: -3500..+3500 -> 0..127
    const int x = (static_cast<int>(g_ir.position) + 3500) * 127 / 7000;
    oled::fill_rect(x - 2, 51, 5, 3);
    oled::textf(7, 0, "pos %+5d IR %s%s", static_cast<int>(g_ir.position), g_ir.ir_on ? "on" : "OFF",
                (static_cast<int32_t>(g_cal_until_ms - HAL_GetTick()) > 0) ? " CAL" : "");
}

void page_tof(uint32_t) {
    for (int i = 0; i < 8; ++i) {
        char v[8];
        if (!((g_tof.online_mask >> i) & 1U)) std::snprintf(v, sizeof(v), "  off");
        else if (g_tof.mm[i] >= 8000U)        std::snprintf(v, sizeof(v), "  ---");
        else                                  std::snprintf(v, sizeof(v), "%5u", static_cast<unsigned>(g_tof.mm[i]));
        oled::textf(2 + (i % 4), (i / 4) * 11, "T%d%s", i + 1, v);
    }
    oled::textf(6, 0, "mask %02X bus rec %lu", static_cast<unsigned>(g_tof.online_mask),
                static_cast<unsigned long>(g_tof.bus_recoveries));
    oled::text(7, 0, "values in mm");
}

void page_drive(uint32_t) {
    const auto mt = motor::telemetry();
    const auto gy = mpu6050::state();
    oled::textf(2, 0, "enc L%7ld R%7ld", static_cast<long>(mt.left_ticks), static_cast<long>(mt.right_ticks));
    oled::textf(3, 0, "pwm L%4d R%4d b%d", static_cast<int>(mt.left_pwm), static_cast<int>(mt.right_pwm),
                static_cast<int>(mt.base));
    oled::textf(4, 0, "mode %c failsafe %lu", mt.mode, static_cast<unsigned long>(mt.failsafe_stops));
    oled::textf(5, 0, "x%6ld y%6ld mm", static_cast<long>(g_pose_x_mm), static_cast<long>(g_pose_y_mm));
    const long hd = g_heading_cdeg, ha = hd < 0 ? -hd : hd;
    oled::textf(6, 0, "hd %s%ld.%ld\x7F enc %ld\x7F", hd < 0 ? "-" : "", ha / 100, ha % 100 / 10,
                static_cast<long>(g_heading_enc_cdeg / 100));
    if (gy.ok) oled::textf(7, 0, "gyro %s %+ld\x7F/s", gy.calibrated ? "ok" : "cal",
                           static_cast<long>(g_gyro_rate_cdps / 100));
    else       oled::textf(7, 0, "gyro offline (enc hd)");
}

void page_vision(uint32_t now) {
    const unsigned oc = static_cast<unsigned>(g_pkt.obj_color);
    const unsigned ps = static_cast<unsigned>(g_pkt.path_state);
    oled::textf(2, 0, "obj %s", oc < 5U ? kColors[oc] : "?");
    if (oc != 0U) oled::textf(3, 0, "dx %+d dist %d", static_cast<int>(g_pkt.obj_dx), static_cast<int>(g_pkt.obj_dist));
    oled::textf(4, 0, "path %s", ps < 8U ? kPaths[ps] : "?");
    oled::textf(5, 0, "line err %+d ang %+d", static_cast<int>(g_pkt.line_err), static_cast<int>(g_pkt.line_angle));
    oled::textf(6, 0, "pkts %lu", static_cast<unsigned long>(g_pkt.rx_count));
    if (last_rx_ms == 0U) oled::text(7, 0, "no data from camera", true);
    else oled::textf(7, 0, "last %lums ago", static_cast<unsigned long>(now - last_rx_ms));
}

// ---- joystick action menu --------------------------------------------------------------------
// Closed: LFT / RHT = page, MID = open this page's actions, SET = screen on/off,
//         RST held 1 s = STOP motors (works any time, even with the screen asleep).
// Open:   UP / DWN = select, MID = run (twice for risky ones), LFT or RST = close.
// Asleep: any key (or K2) only wakes the screen. Auto-sleep after 2 min without a key.
constexpr uint32_t kSleepMs = 120000U, kToastMs = 1500U, kConfirmMs = 3000U;
bool     menu_open = false;
int      cursor = 0;
int      confirm_idx = -1;
uint32_t confirm_until = 0U;
bool     auto_sleep = true;
uint32_t last_input_ms = 0U;
char     toast_txt[22] = {};
uint32_t toast_until = 0U;

void toast(uint32_t now, const char *t) {
    std::snprintf(toast_txt, sizeof(toast_txt), "%s", t);
    toast_until = now + kToastMs;
    sdlog::event("ui %s", t);
}

int action_count(int pg) {
    switch (pg) {
        case 0: return 5;   // start / stop run, calibrate, auto-sleep, auto-rotate, reboot
        case 1: return 2;   // IR, calibrate
        case 2: return 1;   // ToF rescan
        case 3: return 4;   // stop, speed +, speed -, reset odometry
        default: return 0;
    }
}
// Risky = needs MID twice: starting a run (motors may move), reboot, odometry reset
bool action_risky(int pg, int i) { return (pg == 0 && i == 0 && !g_run_active) || (pg == 0 && i == 4) || (pg == 3 && i == 3); }
void action_label(int pg, int i, char *b, size_t n) {
    const char *t = "";
    switch (pg * 10 + i) {
        case 0:  t = g_run_active ? "STOP run" : "START run"; break;
        case 1:  t = "Calibrate line 5s"; break;
        case 2:  std::snprintf(b, n, "Auto-sleep 2m: %s", auto_sleep ? "ON" : "OFF"); return;
        case 3:  std::snprintf(b, n, "Auto-rotate:   %s", manual ? "OFF" : "ON"); return;
        case 4:  t = "Reboot STM32"; break;
        case 10: std::snprintf(b, n, "IR emitters:   %s", qtr8rc::ir_enabled() ? "ON" : "OFF"); return;
        case 11: t = "Calibrate line 5s"; break;
        case 20: t = "Rescan ToF sensors"; break;
        case 30: t = "STOP motors"; break;
        case 31: std::snprintf(b, n, "Speed +20  (%d)", static_cast<int>(motor::telemetry().base)); return;
        case 32: std::snprintf(b, n, "Speed -20  (%d)", static_cast<int>(motor::telemetry().base)); return;
        case 33: t = "Reset odometry"; break;
        default: break;
    }
    std::snprintf(b, n, "%s", t);
}
void action_run(int pg, int i, uint32_t now) {
    switch (pg * 10 + i) {
        case 0:
            if (g_run_active) { g_run_active = 0U; motor_command('x'); toast(now, "run stopped"); }
            else { g_run_active = 1U; g_run_start_ms = now; toast(now, "run started"); }
            break;
        case 1: case 11:
            qtr8rc::reset_calibration();
            g_cal_until_ms = now + kRemoteCalMs;
            toast(now, "sweep over line 5s");
            break;
        case 2:  auto_sleep = !auto_sleep; toast(now, auto_sleep ? "auto-sleep on" : "auto-sleep off"); break;
        case 3:  manual = !manual; next_auto_ms = now + 4000U; toast(now, manual ? "auto-rotate off" : "auto-rotate on"); break;
        case 4:
            sdlog::event("ui reboot");
            motor::emergency_stop();
            sdlog::close();
            SCB->AIRCR = (0x5FAUL << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
            break;
        case 10: g_qtr_ir_cmd = qtr8rc::ir_enabled() ? 0U : 1U; toast(now, g_qtr_ir_cmd ? "IR on" : "IR off"); break;
        case 20: g_tof_rescan_cmd = 1U; toast(now, "ToF rescan"); break;
        case 30: motor_command('x'); toast(now, "motors stopped"); break;
        case 31: case 32: {
            int b = motor::telemetry().base + (i == 1 ? 20 : -20);
            b = b < 0 ? 0 : (b > 255 ? 255 : b);
            motor::set_base(b);
            char t[22];
            std::snprintf(t, sizeof(t), "speed %d", b);
            toast(now, t);
            break;
        }
        case 33: motor_command('r'); toast(now, "odometry reset"); break;
        default: break;
    }
}

void draw_menu() {
    const int n = action_count(page);
    oled::fill_rect(0, 16, 128, 48, false);
    if (n == 0) { oled::text(3, 1, "no actions here"); oled::text(5, 1, "LFT/RST: back"); return; }
    const int first = cursor > 4 ? cursor - 4 : 0;               // 5 visible rows (2..6)
    for (int r = 0; r < 5 && first + r < n; ++r) {
        char b[22];
        action_label(page, first + r, b, sizeof(b));
        char line[24];
        std::snprintf(line, sizeof(line), "%c%-20s", (first + r) == cursor ? '>' : ' ', b);
        oled::text(2 + r, 0, line, (first + r) == cursor);
    }
    if (confirm_idx >= 0) oled::text(7, 0, " MID again: confirm ", true);
    else                  oled::text(7, 0, "MID run  LFT back");
}

void handle_keys(const joystick::Events &ev, uint32_t now, bool k2) {
    using joystick::Key;
    auto hit = [&](Key k) { return (ev.pressed >> k) & 1U; };
    if ((ev.longpress >> Key::Rst) & 1U) {                       // Emergency STOP, any state
        motor_command('x');
        oled::set_on(true);
        last_input_ms = now;
        g_run_active = 0U;
        toast(now, "STOP (RST hold)");
        return;
    }
    if (!ev.pressed && !k2) return;
    last_input_ms = now;
    next_draw_ms = now;
    if (!oled::is_on()) { oled::set_on(true); return; }          // Wake only; the press is consumed
    if (hit(Key::Set)) { oled::set_on(false); menu_open = false; confirm_idx = -1; return; }
    if (k2) { manual = true; menu_open = false; page = (page + 1) % kPages; return; }
    if (!menu_open) {
        if (hit(Key::Left))  { manual = true; page = (page + kPages - 1) % kPages; }
        if (hit(Key::Right)) { manual = true; page = (page + 1) % kPages; }
        if (hit(Key::Mid))   { menu_open = true; cursor = 0; confirm_idx = -1; }
        return;
    }
    const int n = action_count(page);
    if (hit(Key::Left) || hit(Key::Rst)) { menu_open = false; confirm_idx = -1; return; }
    if (n == 0) return;
    if (hit(Key::Up))   { cursor = (cursor + n - 1) % n; confirm_idx = -1; }
    if (hit(Key::Down)) { cursor = (cursor + 1) % n; confirm_idx = -1; }
    if (hit(Key::Mid)) {
        if (action_risky(page, cursor) && !(confirm_idx == cursor && static_cast<int32_t>(confirm_until - now) > 0)) {
            confirm_idx = cursor;
            confirm_until = now + kConfirmMs;
            return;
        }
        confirm_idx = -1;
        action_run(page, cursor, now);
    }
}

void init() {
    k2_init();
    joystick::init();
    oled::init();
}

void service(uint32_t now) {
    loop_stats(now);
    if (g_pkt.rx_count != last_rx) { last_rx = g_pkt.rx_count; last_rx_ms = now; }
    const auto ev = joystick::poll(now);
    g_joy_keys = ev.held;
    handle_keys(ev, now, k2_pressed_edge(now));
    if (g_oled_page_req < kPages) {
        page = g_oled_page_req;
        g_oled_page_req = 0xFFU;
        manual = true;
        menu_open = false;
        oled::set_on(true);
        last_input_ms = now;
        next_draw_ms = now;
    }
    if (confirm_idx >= 0 && static_cast<int32_t>(now - confirm_until) >= 0) confirm_idx = -1;
    if (auto_sleep && oled::is_on() && (now - last_input_ms) >= kSleepMs) {
        oled::set_on(false);
        menu_open = false;
    }
    if (!manual && !menu_open && static_cast<int32_t>(now - next_auto_ms) >= 0) {
        next_auto_ms = now + 4000U;
        page = (page + 1) % kPages;
        next_draw_ms = now;
    }
    g_oled_page = static_cast<uint8_t>(page);
    g_oled_on   = oled::is_on() ? 1U : 0U;
    g_oled_menu = menu_open ? 1U : 0U;
    // Asleep: no drawing at all (no CPU, no bus traffic beyond the 5 s self-heal)
    if (oled::is_on() && static_cast<int32_t>(now - next_draw_ms) >= 0 && oled::status().ok) {
        next_draw_ms = now + 200U;
        oled::clear();
        header(now);
        if (menu_open) draw_menu();
        else switch (page) {
            case 0: page_system(now); break;
            case 1: page_line(now); break;
            case 2: page_tof(now); break;
            case 3: page_drive(now); break;
            default: page_vision(now); break;
        }
        if (static_cast<int32_t>(toast_until - now) > 0) {
            char t[24];
            std::snprintf(t, sizeof(t), " %-19s", toast_txt);
            oled::text(7, 0, t, true);
        }
    }
    oled::service(now);
}
} // namespace diag

extern "C" void app_init(void) {
    g_reset_cause = read_reset_cause();
    led::init();
    init_cal_button();
    qtr8rc::init();         // D1..D8 = PC0,PC2,PA0,PA2,PA4,PA6,PC4,PB0 | IR = PE6
    vl53l0x::init_all(g_tof); // I2C1 (PB8/PB9) + XSHUT = PB2,PE8,PE10,PE12,PE14,PB10,PB12,PB14
    g_tof_mask = g_tof.online_mask;
    vision::init();         // USART2: PD6 (RX) <- ESP32 GPIO 13, PD5 (TX) -> ESP32 GPIO 14
    motor::init();          // TB6612FNG PD8-PD15 + encoders PC6/PC7 (TIM8), PA8/PA9 (TIM1), 1 kHz TIM6
    mpu6050::init();        // MPU-6050 on I2C4 PB6/PB7; gyro bias calibrates over the first second (keep still)
    diag::init();           // SSD1306 OLED on I2C4 too (0x3C) + K2 (PC5) page button
    rgb_led::init();        // KY-016 status light: R PE7, G PB1, B PA7

    char note[96];
    std::snprintf(note, sizeof(note), "reset=%s,tof_mask=0x%02X", kResetNames[g_reset_cause],
                  static_cast<unsigned>(g_tof.online_mask));
    sdlog::init(note,
        "t_ms,ir_on,qtr_pos,q1,q2,q3,q4,q5,q6,q7,q8,tof_mask,tof1,tof2,tof3,tof4,tof5,tof6,tof7,tof8,"
        "vis_rx,obj,obj_dx,obj_dist,path,line_err,line_ang,uart_tx_drop,tof_bus_rec,enc_l,enc_r,pwm_l,pwm_r,"
        "x_mm,y_mm,heading_cdeg,gyro\n");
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
        // Still = motors off and encoders unchanged for 200 ms: gyro calibrates / re-tracks bias
        const uint32_t tnow = HAL_GetTick();
        if (mt.left_pwm != 0 || mt.right_pwm != 0 || mt.left_ticks != g_still_l || mt.right_ticks != g_still_r) {
            g_still_l = mt.left_ticks; g_still_r = mt.right_ticks; g_still_since = tnow;
        }
        const bool still = (tnow - g_still_since) >= 200U;
        mpu6050::service(tnow, still);
        const auto gy = mpu6050::state();
        const bool gyro_ok = gy.ok && gy.calibrated;
        if (gyro_ok != g_gyro_was_ok) {
            sdlog::event(gyro_ok ? "gyro ok who=0x%02X bias=%d" : "gyro offline (who=0x%02X, errors %d) -> encoder heading",
                         static_cast<unsigned>(gy.who_am_i), gyro_ok ? static_cast<int>(gy.bias_lsb) : static_cast<int>(gy.errors));
            g_gyro_was_ok = gyro_ok;
        }
        if (g_odo_reset_at != 0U && static_cast<int32_t>(tnow - g_odo_reset_at) >= 0) {
            g_odo_reset_at = 0U;
            odometry::reset(mt.left_ticks, mt.right_ticks, gy.heading_deg);
        }
        odometry::update(mt.left_ticks, mt.right_ticks, gy.heading_deg, gyro_ok);
        const auto po = odometry::pose();
        g_pose_x_mm = static_cast<int32_t>(po.x_mm);
        g_pose_y_mm = static_cast<int32_t>(po.y_mm);
        g_heading_cdeg = static_cast<int32_t>(po.heading_deg * 100.0f);
        g_heading_enc_cdeg = static_cast<int32_t>(po.heading_enc_deg * 100.0f);
        g_gyro_rate_cdps = static_cast<int32_t>(gy.rate_dps * 100.0f);
        g_gyro_ok = gyro_ok ? 1U : 0U;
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
        char eb[140];
        // ms, ticks L/R, PWM L/R, base, | robot pose: x mm, y mm, heading cdeg, gyro ok, gyro rate cdps, enc-only heading cdeg
        std::snprintf(eb, sizeof(eb), "$ENC,%lu,%ld,%ld,%d,%d,%d,%ld,%ld,%ld,%u,%ld,%ld\n", static_cast<unsigned long>(now),
                      static_cast<long>(mt.left_ticks), static_cast<long>(mt.right_ticks),
                      static_cast<int>(mt.left_pwm), static_cast<int>(mt.right_pwm), static_cast<int>(mt.base),
                      static_cast<long>(g_pose_x_mm), static_cast<long>(g_pose_y_mm), static_cast<long>(g_heading_cdeg),
                      static_cast<unsigned>(g_gyro_ok), static_cast<long>(g_gyro_rate_cdps), static_cast<long>(g_heading_enc_cdeg));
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
            sdlog::line("%lu,%u,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%lu,%u,%d,%d,%u,%d,%d,%lu,%lu,%ld,%ld,%d,%d,%ld,%ld,%ld,%u",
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
                        static_cast<int>(mt.left_pwm), static_cast<int>(mt.right_pwm),
                        static_cast<long>(g_pose_x_mm), static_cast<long>(g_pose_y_mm),
                        static_cast<long>(g_heading_cdeg), static_cast<unsigned>(g_gyro_ok));
        }
        sdlog::service(now);
        publish_sd_stats();
    }

    // 5) Diagnostic OLED (bounded: <= one 64-byte I2C chunk per pass)
    diag::service(now);

    // 6) KY-016 status light: red blink = fault (SD error / a ToF that was found went offline),
    //    green = run, green flash = idle, + blue = camera link alive
    {
        const bool fault = (g_sd_state == 2U) || ((g_tof.present_mask & ~g_tof.online_mask) != 0U);
        const bool cam_ok = diag::last_rx_ms != 0U && (now - diag::last_rx_ms) < 1500U;
        rgb_led::status(now, fault, g_run_active != 0U, cam_ok);
        g_rgb_led = rgb_led::shown();
    }

    // 7) On-board LED heartbeat
    uint32_t period_ms = 800U;
    if (g_pkt.rx_count > 0U || g_tof.online_mask != 0U) {
        period_ms = (g_pkt.obj_color != vision::ObjColor::None) ? 100U : 300U;
    }
    if ((now - g_last_blink_ms) >= period_ms) {
        g_last_blink_ms = now;
        led::toggle();
    }
}
