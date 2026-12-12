#include <Arduino.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "esp_system.h"

#include "vision_cv.hpp"
#include "espnow_ota.hpp"

// Set BOTH to 0 on PeraBots 2026 competition day to keep Wi-Fi / ESP-NOW / Bluetooth 100% OFF!
// Use ENABLE_BT=1 (with ENABLE_ESPNOW=0) for direct laptop Bluetooth SPP ("KATI-BOT") without a dongle:
//   cd firmware/esp32cam && make flash-bt PORT=/dev/ttyUSB0
#ifndef ENABLE_BT
#define ENABLE_BT 0
#endif
#ifndef ENABLE_ESPNOW
#define ENABLE_ESPNOW 1
#endif
#if ENABLE_BT && ENABLE_ESPNOW
#error "Enable either ENABLE_ESPNOW or ENABLE_BT (not both simultaneously on ESP32-CAM DRAM budget)"
#endif
#if ENABLE_BT
#include <BluetoothSerial.h>
#endif

// AI-Thinker ESP32-CAM pinout
static constexpr int kPwdnPin    = 32;
static constexpr int kResetPin   = -1;
static constexpr int kXclkPin    = 0;
static constexpr int kSiodPin    = 26;
static constexpr int kSiocPin    = 27;
static constexpr int kY9Pin      = 35;
static constexpr int kY8Pin      = 34;
static constexpr int kY7Pin      = 39;
static constexpr int kY6Pin      = 36;
static constexpr int kY5Pin      = 21;
static constexpr int kY4Pin      = 19;
static constexpr int kY3Pin      = 18;
static constexpr int kY2Pin      = 5;
static constexpr int kVsyncPin   = 25;
static constexpr int kHrefPin    = 23;
static constexpr int kPclkPin    = 22;

static constexpr int kFlashPin   = 4;
static constexpr int kStatusPin  = 33;
static constexpr int kStm32TxPin = 13;
static constexpr int kStm32RxPin = 14; // Non-strap pin -> clean boot with STM32 PD5 connected!

static constexpr uint32_t kStm32Baud     = 115200;
static constexpr uint32_t kUsbBaud       = 115200;
static constexpr size_t   kMaxFrameBytes = 320 * 240 * 2;

namespace {

bool         g_cam_ok       = false;
int          g_flash_lvl    = 0; // Default OFF at boot (brownout-safe)
int          g_res_mode     = 0; // 0=160x120, 1=240x240, 2=320x240
volatile int g_req_res_mode = -1;

perabots::vision::WbGains g_wb{};
volatile bool             g_req_wb_cal = false;

SemaphoreHandle_t        g_mb_mtx     = nullptr;
uint8_t                 *g_mb_rgb565  = nullptr;
uint8_t                 *g_c1_rgb565  = nullptr;
size_t                   g_buf_cap    = 0;  // Capacity of BOTH mailbox buffers (smaller if PSRAM missing)
size_t                   g_mb_len     = 0;
perabots::vision::Result g_mb_res{};
uint32_t                 g_mb_seq     = 0;
char                     g_last_msg[64] = "Classical CV Ready";

// Live STM32H743 telemetry forwarded over Serial2
int      g_ir_on      = 1;
int      g_ir_vals[8] = {};
int      g_ir_pos     = 0;
bool     g_ir_live    = false;
uint8_t  g_tof_mask   = 0;
int      g_tof_mm[8]  = {2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000};
bool     g_tof_live   = false;
uint32_t g_ir_ms      = 0;  // Last $IR / $TOF line from the STM32: telemetry goes stale (not
uint32_t g_tof_ms     = 0;  // "live" forever) if the STM32 resets, hangs or is unplugged
static constexpr uint32_t kTelemStaleMs = 1000;
// Drive-train telemetry from the STM32 ($ENC,...) is forwarded verbatim (see EncSample)
uint32_t g_enc_rx_ms = 0;
bool     g_enc_live = false;
// Studio -> STM32 passthrough: "!<text>\n" from USB / ESP-NOW is relayed as "$<text>\n" on Serial2
char     g_pass[48] = {};
int      g_pass_len = -1;   // -1 = not capturing
char     g_s2_line[128] = {};
uint8_t  g_s2_len     = 0;

// Video output select. Studio re-sends 'U' every ~1 s while it reads this board's USB port,
// so wired mode keeps working even when the ESP-NOW dongle is powered & paired nearby.
// 'N' (sent through the dongle) ends the USB hold immediately. Without a hold: ESP-NOW if paired.
static constexpr uint32_t kUsbHoldMs = 4000;
volatile uint32_t g_usb_hold_until = 0;
volatile bool     g_usb_hold       = false;

// ---- Diagnostics (sent in every frame's metadata; Studio overlay + CSV log) ----
volatile uint32_t g_dg_fb_null    = 0; // esp_camera_fb_get() returned NULL (sensor/DMA stall)
volatile uint32_t g_dg_cam_reinit = 0; // Camera re-inits (stall self-heal + resolution changes)
volatile uint32_t g_dg_cam_fail   = 0; // esp_camera_init() failures
volatile uint32_t g_dg_captured   = 0; // Frames captured by the vision task (Core 0)
volatile uint32_t g_dg_cv_us      = 0; // Last classical-CV time
uint32_t          g_dg_jpg_us     = 0; // Last JPEG encode time
uint32_t          g_dg_send_us    = 0; // Previous frame's send time (USB write or ESP-NOW)
uint32_t          g_dg_jpg_fail   = 0;
uint32_t          g_dg_frame_seq  = 0; // Frames handed to the output (gaps at Studio = lost)
const char       *g_dg_rst        = "?";
int               g_dg_txp_qdbm   = 60; // Wi-Fi TX power in use (0.25 dBm units)

// Consecutive brownout resets (survives the reset in RTC no-init RAM; magic-checked)
RTC_NOINIT_ATTR uint32_t g_bo_magic;
RTC_NOINIT_ATTR uint32_t g_bo_count;
static constexpr uint32_t kBoMagic = 0xB0B0CAFEUL;

const char *reset_reason_str() {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON:   return "POWERON";
        case ESP_RST_EXT:       return "EXT";
        case ESP_RST_SW:        return "SW";
        case ESP_RST_PANIC:     return "PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "WDT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "UNKNOWN";
    }
}

bool usb_output_held() {
    return g_usb_hold && static_cast<int32_t>(g_usb_hold_until - millis()) > 0;
}

// Single decision point for where video AND telemetry go
#if ENABLE_BT
BluetoothSerial g_bt;
#endif

bool output_is_espnow() {
#if ENABLE_ESPNOW
    return !usb_output_held() && perabots::wireless::is_paired();
#else
    return false;
#endif
}

bool output_is_bt() {
#if ENABLE_BT
    return !usb_output_held() && g_bt.hasClient();
#else
    return false;
#endif
}

void set_msg(const char *s) {
    if (g_mb_mtx && xSemaphoreTake(g_mb_mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
        strncpy(g_last_msg, s, sizeof(g_last_msg) - 1);
        g_last_msg[sizeof(g_last_msg) - 1] = '\0';
        xSemaphoreGive(g_mb_mtx);
    }
}

// Flash LED (GPIO 4) — battery policy:
//   0 OFF  : default at every boot.
//   1 LOW  : dim 5 kHz PWM (~4 % duty) for status signalling; a few mA instead of ~hundreds.
//   2 FULL : 100 %. Only set by an explicit '6' (Studio's Flash dropdown / 'flash high'),
//            never by the 'F' cycle — full power drains the battery and its current peaks on
//            top of Wi-Fi TX bursts are a brownout risk.
static constexpr uint8_t kFlashDutyLow  = 10;  // of 255
static constexpr uint8_t kFlashDutyFull = 255;

void apply_flash_level(int lvl) {
    g_flash_lvl = (lvl < 0 || lvl > 2) ? 0 : lvl;
    const uint8_t duty = (g_flash_lvl == 0) ? 0 : (g_flash_lvl == 1 ? kFlashDutyLow : kFlashDutyFull);
    ledcWrite(kFlashPin, duty);
    set_msg((g_flash_lvl == 0) ? "Flash OFF" :
            (g_flash_lvl == 1) ? "Flash LOW (signal)" : "Flash FULL");
}

bool init_camera_for_mode(int mode) {
    if (g_cam_ok) {
        esp_camera_deinit();
        g_cam_ok = false;
        vTaskDelay(pdMS_TO_TICKS(40));
    }

    g_res_mode = mode % 3;
    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = kY2Pin;
    config.pin_d1       = kY3Pin;
    config.pin_d2       = kY4Pin;
    config.pin_d3       = kY5Pin;
    config.pin_d4       = kY6Pin;
    config.pin_d5       = kY7Pin;
    config.pin_d6       = kY8Pin;
    config.pin_d7       = kY9Pin;
    config.pin_xclk     = kXclkPin;
    config.pin_pclk     = kPclkPin;
    config.pin_vsync    = kVsyncPin;
    config.pin_href     = kHrefPin;
    config.pin_sccb_sda = kSiodPin;
    config.pin_sccb_scl = kSiocPin;
    config.pin_pwdn     = kPwdnPin;
    config.pin_reset    = kResetPin;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_RGB565;
    config.frame_size   = (g_res_mode == 0) ? FRAMESIZE_QQVGA :
                          (g_res_mode == 1) ? FRAMESIZE_240X240 : FRAMESIZE_QVGA;
    config.fb_count     = (g_res_mode == 0) ? 2 : 1;
    config.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    config.grab_mode    = (config.fb_count > 1) ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;

    g_dg_cam_reinit = g_dg_cam_reinit + 1;
    if (esp_camera_init(&config) != ESP_OK) {
        g_dg_cam_fail = g_dg_cam_fail + 1;
        set_msg("Camera init FAILED!");
        return false;
    }

    if (sensor_t *s = esp_camera_sensor_get()) {
        s->set_whitebal(s, 1);
        s->set_awb_gain(s, 1);
        s->set_wb_mode(s, 0);
        if (s->id.PID == OV3660_PID) {
            s->set_vflip(s, 1);
            s->set_saturation(s, 1);
        }
    }
    g_cam_ok = true;
    set_msg((g_res_mode == 0) ? "160x120 (Fast)" :
            (g_res_mode == 1) ? "240x240 (Balanced)" : "320x240 (Sharp)");
    return true;
}

void send_studio_frame(const perabots::vision::Result &m,
                       const uint8_t *jpg, size_t jpg_len, const char *msg) {
    // Diagnostics block (appended to the JSON)
    char diag[640];
    {
        const bool via_espnow = output_is_espnow();
        const bool via_bt     = output_is_bt();
#if ENABLE_ESPNOW
        const auto ws = perabots::wireless::stats();
#else
        const perabots::wireless::Stats ws{};
#endif
        snprintf(diag, sizeof(diag),
                 "\"d_up\":%lu,\"d_rst\":\"%s\",\"d_heap\":%u,\"d_heapmin\":%u,\"d_psram\":%u,"
                 "\"d_fs\":%lu,\"d_cap\":%lu,\"d_fbnull\":%lu,\"d_reinit\":%lu,\"d_camfail\":%lu,"
                 "\"d_cvus\":%lu,\"d_jpgus\":%lu,\"d_jpgb\":%u,\"d_sendus\":%lu,\"d_jpgfail\":%lu,"
                 "\"d_out\":\"%s\",\"d_hold\":%s,\"d_paired\":%s,\"d_rssi\":%d,\"d_linkage\":%lu,"
                 "\"d_fok\":%lu,\"d_ffail\":%lu,\"d_retry\":%lu,\"d_tmo\":%lu,\"d_streak\":%u,"
                 "\"d_pairs\":%lu,\"d_bcn\":%lu,\"d_cmds\":%lu,\"d_irage\":%lu,\"d_tofage\":%lu,"
                 "\"d_bo\":%lu,\"d_txp\":%d",
                 static_cast<unsigned long>(millis() / 1000UL), g_dg_rst,
                 static_cast<unsigned>(ESP.getFreeHeap()), static_cast<unsigned>(ESP.getMinFreeHeap()),
                 static_cast<unsigned>(ESP.getFreePsram()),
                 static_cast<unsigned long>(g_dg_frame_seq), static_cast<unsigned long>(g_dg_captured),
                 static_cast<unsigned long>(g_dg_fb_null), static_cast<unsigned long>(g_dg_cam_reinit),
                 static_cast<unsigned long>(g_dg_cam_fail), static_cast<unsigned long>(g_dg_cv_us),
                 static_cast<unsigned long>(g_dg_jpg_us), static_cast<unsigned>(jpg_len),
                 static_cast<unsigned long>(g_dg_send_us), static_cast<unsigned long>(g_dg_jpg_fail),
                 via_espnow ? "ESPNOW" : (via_bt ? "BT" : "USB"), usb_output_held() ? "true" : "false",
                 (ws.paired || via_bt) ? "true" : "false", ws.rssi, static_cast<unsigned long>(ws.link_age_ms),
                 static_cast<unsigned long>(ws.frames_ok), static_cast<unsigned long>(ws.frames_fail),
                 static_cast<unsigned long>(ws.chunk_retries), static_cast<unsigned long>(ws.chunk_timeouts),
                 static_cast<unsigned>(ws.fail_streak), static_cast<unsigned long>(ws.pair_events),
                 static_cast<unsigned long>(ws.beacons_rx), static_cast<unsigned long>(ws.cmds_rx),
                 static_cast<unsigned long>(g_ir_live ? millis() - g_ir_ms : 999999UL),
                 static_cast<unsigned long>(g_tof_live ? millis() - g_tof_ms : 999999UL),
                 static_cast<unsigned long>(g_bo_count), g_dg_txp_qdbm);
    }

    char meta[1408];
    int meta_len = snprintf(
        meta, sizeof(meta),
        "{\"ms\":%lu,\"w\":%d,\"h\":%d,\"rmode\":%d,\"r\":%u,\"g\":%u,\"b\":%u,"
        "\"hue\":%.1f,\"sat\":%.1f,\"val\":%.1f,"
        "\"pg\":%.1f,\"py\":%.1f,\"pr\":%.1f,\"pd\":%.1f,"
        "\"of\":%s,\"bx\":%d,\"by\":%d,\"bw\":%d,\"bh\":%d,\"odx\":%d,\"dist\":%d,"
        "\"fx\":%d,\"ff\":%s,\"mx\":%d,\"mf\":%s,\"nx\":%d,\"nf\":%s,"
        "\"lerr\":%d,\"lang\":%d,\"pstate\":\"%s\","
        "\"iron\":%d,\"irlive\":%s,\"irpos\":%d,\"ir\":\"%d,%d,%d,%d,%d,%d,%d,%d\","
        "\"toflive\":%s,\"tofmask\":%u,\"tof\":\"%d,%d,%d,%d,%d,%d,%d,%d\","
        "\"stage\":\"%s\",\"sd\":false,\"flash\":%d,\"dir\":\"\",\"msg\":\"%s\",%s}",
        static_cast<unsigned long>(m.ms), static_cast<int>(m.width), static_cast<int>(m.height),
        g_res_mode, m.avg_r, m.avg_g, m.avg_b, m.avg_h, m.avg_s, m.avg_v,
        m.pct_green, m.pct_yellow, m.pct_red, m.pct_blue,
        m.obj_found ? "true" : "false", static_cast<int>(m.bx), static_cast<int>(m.by),
        static_cast<int>(m.bw), static_cast<int>(m.bh),
        static_cast<int>(m.obj_dx), static_cast<int>(m.obj_dist_cm),
        static_cast<int>(m.row_far.x),  m.row_far.found  ? "true" : "false",
        static_cast<int>(m.row_mid.x),  m.row_mid.found  ? "true" : "false",
        static_cast<int>(m.row_near.x), m.row_near.found ? "true" : "false",
        static_cast<int>(m.line_err), static_cast<int>(m.line_angle), m.path_state,
        g_ir_on, (g_ir_live && (millis() - g_ir_ms) < kTelemStaleMs) ? "true" : "false", g_ir_pos,
        g_ir_vals[0], g_ir_vals[1], g_ir_vals[2], g_ir_vals[3],
        g_ir_vals[4], g_ir_vals[5], g_ir_vals[6], g_ir_vals[7],
        (g_tof_live && (millis() - g_tof_ms) < kTelemStaleMs) ? "true" : "false", static_cast<unsigned>(g_tof_mask),
        g_tof_mm[0], g_tof_mm[1], g_tof_mm[2], g_tof_mm[3],
        g_tof_mm[4], g_tof_mm[5], g_tof_mm[6], g_tof_mm[7],
        m.stage, g_flash_lvl, msg, diag);
    if (meta_len < 0) meta_len = 0;
    if (meta_len >= static_cast<int>(sizeof(meta))) meta_len = static_cast<int>(sizeof(meta)) - 1;

    const uint8_t magic[4] = {0xAA, 0x55, 0xFE, 0xED};
    uint8_t hdr[6] = {
        static_cast<uint8_t>(meta_len & 0xFF),
        static_cast<uint8_t>((meta_len >> 8) & 0xFF),
        static_cast<uint8_t>(jpg_len & 0xFF),
        static_cast<uint8_t>((jpg_len >> 8) & 0xFF),
        static_cast<uint8_t>((jpg_len >> 16) & 0xFF),
        static_cast<uint8_t>((jpg_len >> 24) & 0xFF),
    };

#if ENABLE_ESPNOW
    if (output_is_espnow()) {
        perabots::wireless::send_frame(magic, hdr,
                                       reinterpret_cast<const uint8_t *>(meta),
                                       static_cast<size_t>(meta_len), jpg, jpg_len);
        return;
    }
#endif
#if ENABLE_BT
    if (output_is_bt()) {
        g_bt.write(magic, 4);
        g_bt.write(hdr, 6);
        g_bt.write(reinterpret_cast<const uint8_t *>(meta), static_cast<size_t>(meta_len));
        if (jpg && jpg_len > 0) g_bt.write(jpg, jpg_len);
        return;
    }
#endif

    Serial.write(magic, 4);
    Serial.write(hdr, 6);
    Serial.write(reinterpret_cast<const uint8_t *>(meta), static_cast<size_t>(meta_len));
    if (jpg && jpg_len > 0) Serial.write(jpg, jpg_len);
}

// 5 Hz STM32 telemetry + camera state, sent on its own (not inside video frames), so the
// sensor panel keeps updating while video is frozen and Studio can confirm commands.
// ESP-NOW: kPktTelem packet (dongle prints it as "@T{...}"); USB: "@T{...}\n" text line.
void send_telemetry() {
    char js[232];
    const uint32_t now = millis();
    const bool ir_ok  = g_ir_live && (now - g_ir_ms) < kTelemStaleMs;
    const bool tof_ok = g_tof_live && (now - g_tof_ms) < kTelemStaleMs;
    const int n = snprintf(js, sizeof(js),
        "{\"up\":%lu,\"iron\":%d,\"irlive\":%s,\"irpos\":%d,\"ir\":\"%d,%d,%d,%d,%d,%d,%d,%d\","
        "\"toflive\":%s,\"tofmask\":%u,\"tof\":\"%d,%d,%d,%d,%d,%d,%d,%d\",\"flash\":%d,\"rmode\":%d}",
        static_cast<unsigned long>(now / 1000UL), g_ir_on, ir_ok ? "true" : "false", g_ir_pos,
        g_ir_vals[0], g_ir_vals[1], g_ir_vals[2], g_ir_vals[3], g_ir_vals[4], g_ir_vals[5], g_ir_vals[6], g_ir_vals[7],
        tof_ok ? "true" : "false", static_cast<unsigned>(g_tof_mask),
        g_tof_mm[0], g_tof_mm[1], g_tof_mm[2], g_tof_mm[3], g_tof_mm[4], g_tof_mm[5], g_tof_mm[6], g_tof_mm[7],
        g_flash_lvl, g_res_mode);
    if (n <= 0 || n >= static_cast<int>(sizeof(js))) return;
#if ENABLE_ESPNOW
    if (output_is_espnow()) {
        perabots::wireless::send_telem(js, static_cast<size_t>(n));
        return;
    }
#endif
#if ENABLE_BT
    if (output_is_bt()) {
        g_bt.write(reinterpret_cast<const uint8_t *>("@T"), 2);
        g_bt.write(reinterpret_cast<const uint8_t *>(js), static_cast<size_t>(n));
        g_bt.write('\n');
        return;
    }
#endif
    Serial.write(reinterpret_cast<const uint8_t *>("@T"), 2);
    Serial.write(reinterpret_cast<const uint8_t *>(js), static_cast<size_t>(n));
    Serial.write('\n');
}

// Drive-train telemetry: one small @T{"enc":...} per $ENC from the STM32 (20 Hz) - separate from the
// 5 Hz sensor line, which has no room left in a 240-byte ESP-NOW packet
// Raw "$ENC," payload as sent by the STM32 (ticks, PWM, robot pose, gyro...): forwarded verbatim so
// new fields need no camera change. Studio parses it.
struct EncSample { char txt[100]; };
EncSample g_enc_q[8];                 // $ENC lines parsed during one long loop pass (frame send) queue
int       g_enc_qn = 0;               // up here instead of overwriting each other (kept the 20 Hz rate)
bool send_enc_telemetry(const EncSample &e) {
    char js[120];
    const int n = snprintf(js, sizeof(js), "{\"enc\":\"%s\"}", e.txt);
    if (n <= 0 || n >= static_cast<int>(sizeof(js))) return true;   // Unsendable: drop
#if ENABLE_ESPNOW
    if (output_is_espnow()) return perabots::wireless::send_telem(js, static_cast<size_t>(n));
#endif
#if ENABLE_BT
    if (output_is_bt()) {
        g_bt.write(reinterpret_cast<const uint8_t *>("@T"), 2);
        g_bt.write(reinterpret_cast<const uint8_t *>(js), static_cast<size_t>(n));
        g_bt.write('\n');
        return true;
    }
#endif
    Serial.write(reinterpret_cast<const uint8_t *>("@T"), 2);
    Serial.write(reinterpret_cast<const uint8_t *>(js), static_cast<size_t>(n));
    Serial.write('\n');
    return true;
}

void vision_task_core0(void *) {
    int null_streak = 0;
    int init_fails  = 0;
    for (;;) {
        const int req = g_req_res_mode;
        if (req >= 0) {
            g_req_res_mode = -1;
            init_camera_for_mode(req);
            null_streak = 0;
        }

        if (!g_cam_ok) {
            // Back off 100 ms -> 3.2 s between failed inits: a dead/unplugged sensor must not
            // turn into a tight init loop that starves everything else (no reboot, keep running).
            const int shift = init_fails < 5 ? init_fails : 5;
            vTaskDelay(pdMS_TO_TICKS(100U << shift));
            if (init_camera_for_mode(g_res_mode)) init_fails = 0;
            else if (init_fails < 100) ++init_fails;
            continue;
        }

        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            g_dg_fb_null = g_dg_fb_null + 1;
            // Sensor self-heal after 3 empty grabs (each can wait the driver's multi-second
            // timeout; 15 meant up to a minute of frozen video before re-init).
            if (++null_streak >= 3) {
                null_streak = 0;
                init_camera_for_mode(g_res_mode);
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        null_streak = 0;
        g_dg_captured = g_dg_captured + 1;

        bool did_wb = false;
        const uint32_t t_cv = micros();
        const auto r = perabots::vision::run_classical_cv(
            fb->buf, fb->width, fb->height, millis(), g_wb, g_req_wb_cal, did_wb);
        g_dg_cv_us = micros() - t_cv;
        if (did_wb) set_msg("WB Calibrated!");

        // Real-time vision packet to STM32H743 over Serial2 (paused during OTA!)
#if ENABLE_ESPNOW
        if (!perabots::wireless::ota_active())
#endif
        {
            Serial2.printf("$PB,%s,%d,%d,%s,%d,%d,%s,%d,%d,%d,%d,%d\n",
                           r.stage, static_cast<int>(r.obj_dx), static_cast<int>(r.obj_dist_cm),
                           r.path_state, static_cast<int>(r.line_err), static_cast<int>(r.line_angle),
                           r.floor_color, static_cast<int>(r.gap_deg), static_cast<int>(r.gap_cm),
                           static_cast<int>(r.wall_a10[0]), static_cast<int>(r.wall_a10[1]), static_cast<int>(r.wall_a10[2]));
        }

        if (g_mb_rgb565 && fb->len <= g_buf_cap &&
            xSemaphoreTake(g_mb_mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
            memcpy(g_mb_rgb565, fb->buf, fb->len);
            g_mb_len = fb->len;
            g_mb_res = r;
            g_mb_seq++;
            xSemaphoreGive(g_mb_mtx);
        }

        esp_camera_fb_return(fb);
        vTaskDelay(1);
    }
}

void handle_cmd(char c, bool from_stm32) {
    if (!from_stm32) {
        if (g_pass_len >= 0) {                    // Capturing a passthrough line
            if (c == '\n' || c == '\r') {
                g_pass[g_pass_len] = '\0';
                Serial2.printf("$%s\n", g_pass);  // e.g. "!MOT,w" -> "$MOT,w" (motor commands)
                g_pass_len = -1;
            } else if (g_pass_len < static_cast<int>(sizeof(g_pass)) - 1) {
                g_pass[g_pass_len++] = c;
            } else {
                g_pass_len = -1;                  // Overlong: drop
            }
            return;
        }
        if (c == '!') { g_pass_len = 0; return; }
    }
    if (c == 'F' || c == 'f')      apply_flash_level(g_flash_lvl == 0 ? 1 : 0); // OFF <-> LOW only
    else if (c == 'W' || c == 'w') { g_req_wb_cal = true; if (from_stm32) Serial2.println("$ACK,WB"); }
    else if (c == 'I' || c == 'i') { if (!from_stm32) Serial2.println("$IRTOG"); }
    else if (c == 'O' || c == 'o') { if (!from_stm32) Serial2.println("$IRON"); }
    else if (c == 'X' || c == 'x') { if (!from_stm32) Serial2.println("$IROFF"); }
    else if (c == 'T' || c == 't') { if (!from_stm32) Serial2.println("$TOFSCAN"); }
    else if (c == 'C' || c == 'c') { if (!from_stm32) Serial2.println("$CAL"); }
    else if (c == 'R' || c == 'r') g_req_res_mode = (g_res_mode + 1) % 3;
    else if (c == '1')             g_req_res_mode = 0;
    else if (c == '2')             g_req_res_mode = 1;
    else if (c == '3')             g_req_res_mode = 2;
    else if (c >= '4' && c <= '6') apply_flash_level(c - '4'); // Direct set: 4=OFF 5=LOW 6=FULL
    else if (c == '?' && from_stm32) Serial2.println("$ACK,OK");
    else if (c == 'U' && !from_stm32) { g_usb_hold_until = millis() + kUsbHoldMs; g_usb_hold = true; }
    else if (c == 'N' && !from_stm32) g_usb_hold = false;
}

} // namespace

void setup() {
    Serial.setTxBufferSize(4096);
    Serial.begin(kUsbBaud);
    delay(150);

    pinMode(kStatusPin, OUTPUT);
    digitalWrite(kStatusPin, HIGH);

    // Both buffers must share one capacity: loop() copies g_mb_len bytes from one into the other
    g_mb_rgb565 = static_cast<uint8_t *>(ps_malloc(kMaxFrameBytes));
    g_c1_rgb565 = static_cast<uint8_t *>(ps_malloc(kMaxFrameBytes));
    g_buf_cap   = kMaxFrameBytes;
    if (!g_mb_rgb565 || !g_c1_rgb565) {
        free(g_mb_rgb565);
        free(g_c1_rgb565);
        g_buf_cap   = 160 * 120 * 2; // No PSRAM: only 160x120 frames fit
        g_mb_rgb565 = static_cast<uint8_t *>(malloc(g_buf_cap));
        g_c1_rgb565 = static_cast<uint8_t *>(malloc(g_buf_cap));
    }

    g_mb_mtx = xSemaphoreCreateMutex();
    init_camera_for_mode(0);

    // 2 KB RX buffer (default 256): the STM32 streams ~4 KB/s of $IR/$TOF/$ENC, and a boot or a long
    // frame send must not overflow it (measured in the simulator: 1452 bytes lost at boot)
    Serial2.setRxBufferSize(2048);
    Serial2.begin(kStm32Baud, SERIAL_8N1, kStm32RxPin, kStm32TxPin);

    // Brownout guard: after a brownout reset, start with lower Wi-Fi TX power (current peaks
    // are what drag a weak supply down), stepping further down on repeated brownouts.
    const bool brownout = (esp_reset_reason() == ESP_RST_BROWNOUT);
    if (g_bo_magic != kBoMagic) { g_bo_magic = kBoMagic; g_bo_count = 0; }
    g_bo_count = brownout ? g_bo_count + 1 : 0;
    g_dg_txp_qdbm = (g_bo_count == 0) ? 60 : (g_bo_count == 1 ? 52 : 44); // 15 / 13 / 11 dBm

#if ENABLE_ESPNOW
    perabots::wireless::init(set_msg, g_dg_txp_qdbm);
#endif
#if ENABLE_BT
    g_bt.begin("KATI-BOT");
#endif

    ledcAttach(kFlashPin, 5000, 8);
    apply_flash_level(0);
    set_msg("Classical CV | C++ Ready");
    g_dg_rst = reset_reason_str();

    xTaskCreatePinnedToCore(vision_task_core0, "vision_c0", 8192, nullptr, 2, nullptr, 0);
}

void loop() {
    static uint32_t last_seq = 0;

    static uint32_t last_telem_ms = 0;

    for (int n = 0; n < 32 && Serial.available(); ++n) {
        handle_cmd(static_cast<char>(Serial.read()), false);
    }
#if ENABLE_BT
    for (int n = 0; n < 64 && g_bt.available(); ++n) {
        handle_cmd(static_cast<char>(g_bt.read()), false);
    }
#endif

#if ENABLE_ESPNOW
    for (int n = 0; n < 64; ++n) {             // Drain every queued command byte
        const char wcmd = perabots::wireless::poll();
        if (wcmd == 0) break;
        handle_cmd(wcmd, false);
    }
    if (perabots::wireless::ota_active()) {
        delay(1);
        return;
    }
#endif

    // Serial2 RX drain: everything waiting (cap 2 KB). It used to stop at 256 bytes per pass, but a pass
    // that sends a video frame takes 50-90 ms, so it drained only ~3 KB/s of the STM32's ~4 KB/s
    // ($IR/$TOF/$ENC) and the backlog overflowed: ~25 % of encoder samples were lost. Parsing is cheap.
    for (int n = 0; n < 2048 && Serial2.available(); ++n) {
        const char c = static_cast<char>(Serial2.read());
        if (g_s2_len == 0 && (c == 'W' || c == 'F' || c == 'R' || (c >= '1' && c <= '6') || c == '?')) {
            handle_cmd(c, true);
            continue;
        }
        if (c == '\r') continue;
        if (c == '\n') {
            g_s2_line[g_s2_len] = '\0';
            g_s2_len = 0;
            if (strncmp(g_s2_line, "$IR,", 4) == 0) {
                int on = 1, d[8] = {}, pos = 0;
                if (sscanf(g_s2_line + 4, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
                           &on, &d[0], &d[1], &d[2], &d[3], &d[4], &d[5], &d[6], &d[7], &pos) == 10) {
                    g_ir_on = on;
                    for (int i = 0; i < 8; ++i) g_ir_vals[i] = d[i];
                    g_ir_pos = pos;
                    g_ir_live = true;
                    g_ir_ms   = millis();
                }
            } else if (strncmp(g_s2_line, "$ENC,", 5) == 0) {
                // Only digits, '-', ',' allowed (it goes into a JSON string verbatim)
                const char *p = g_s2_line + 5;
                bool clean = (*p != '\0') && strlen(p) < sizeof(EncSample::txt);
                for (const char *q = p; clean && *q; ++q) clean = (*q == ',' || *q == '-' || (*q >= '0' && *q <= '9'));
                if (clean) {
                    g_enc_live = true;
                    g_enc_rx_ms = millis();
                    if (g_enc_qn == 8) {               // Full: drop the OLDEST (keep the newest data)
                        for (int i = 1; i < 8; ++i) g_enc_q[i - 1] = g_enc_q[i];
                        g_enc_qn = 7;
                    }
                    strncpy(g_enc_q[g_enc_qn].txt, p, sizeof(EncSample::txt) - 1);
                    g_enc_q[g_enc_qn].txt[sizeof(EncSample::txt) - 1] = '\0';
                    ++g_enc_qn;
                }
            } else if (strncmp(g_s2_line, "$TOF,", 5) == 0) {
                unsigned mask = 0;
                int d[8] = {};
                if (sscanf(g_s2_line + 5, "%u,%d,%d,%d,%d,%d,%d,%d,%d",
                           &mask, &d[0], &d[1], &d[2], &d[3], &d[4], &d[5], &d[6], &d[7]) == 9) {
                    g_tof_mask = static_cast<uint8_t>(mask);
                    for (int i = 0; i < 8; ++i) g_tof_mm[i] = d[i];
                    g_tof_live = true;
                    g_tof_ms   = millis();
                }
            }
        } else if (g_s2_len < sizeof(g_s2_line) - 1U) {
            g_s2_line[g_s2_len++] = c;
        } else {
            g_s2_len = 0;
        }
    }

    if (millis() - last_telem_ms >= 200U) {
        last_telem_ms = millis();
        send_telemetry();
    }
    // Send queued encoder samples in order; if the radio queue is full, keep the rest for next pass
    int sent = 0;
    while (sent < g_enc_qn && send_enc_telemetry(g_enc_q[sent])) ++sent;
    for (int i = sent; i < g_enc_qn; ++i) g_enc_q[i - sent] = g_enc_q[i];
    g_enc_qn -= sent;

    perabots::vision::Result res{};
    size_t len = 0;
    char msg_copy[64] = {};
    bool got_frame = false;

    if (g_c1_rgb565 && xSemaphoreTake(g_mb_mtx, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (g_mb_seq != last_seq && g_mb_len > 0) {
            memcpy(g_c1_rgb565, g_mb_rgb565, g_mb_len);
            len = g_mb_len;
            res = g_mb_res;
            last_seq = g_mb_seq;
            strncpy(msg_copy, g_last_msg, sizeof(msg_copy) - 1);
            got_frame = true;
        }
        xSemaphoreGive(g_mb_mtx);
    }

    if (!got_frame) { delay(2); return; }

    uint8_t *jpg_buf = nullptr;
    size_t   jpg_len = 0;
    const int quality = (res.width >= 320) ? 40 : 48;
    const uint32_t t_jpg = micros();
    if (!fmt2jpg(g_c1_rgb565, len, res.width, res.height, PIXFORMAT_RGB565, quality, &jpg_buf, &jpg_len)) {
        ++g_dg_jpg_fail;
        return;
    }
    g_dg_jpg_us = micros() - t_jpg;

    ++g_dg_frame_seq;
    const uint32_t t_send = micros();
    send_studio_frame(res, jpg_buf, jpg_len, msg_copy);
    g_dg_send_us = micros() - t_send;
    free(jpg_buf);
}
