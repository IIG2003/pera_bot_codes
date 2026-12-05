module;

#include <array>
#include <cstdint>
#include <string>
#include <vector>

export module perabots.protocol;

export namespace perabots {

inline constexpr std::array<uint8_t, 4> kFrameMagic{0xAA, 0x55, 0xFE, 0xED};

// ESP32-CAM self-diagnostics (the "d_*" fields of every frame's metadata)
struct CamDiag {
    bool     valid = false;
    uint32_t up_s = 0;            // Uptime; going DOWN between frames = the camera rebooted
    std::string reset_reason;     // POWERON / BROWNOUT / PANIC / TASK_WDT ...
    uint32_t heap = 0, heap_min = 0, psram = 0;
    uint32_t frame_seq = 0;       // Frames handed to the output (gaps = frames lost on the way)
    uint32_t captured = 0;        // Frames captured by the sensor task
    uint32_t fb_null = 0;         // Sensor returned no frame (OV3660 DMA stall)
    uint32_t cam_reinit = 0, cam_fail = 0;
    uint32_t cv_us = 0, jpg_us = 0, jpg_bytes = 0, send_us = 0, jpg_fail = 0;
    std::string out;              // "ESPNOW" / "USB"
    bool     usb_hold = false, paired = false;
    int      rssi = 0;            // dBm of the last packet the cam heard from the dongle
    uint32_t link_age_ms = 0;
    uint32_t frames_ok = 0, frames_fail = 0, chunk_retries = 0, chunk_timeouts = 0;
    uint32_t fail_streak = 0, pair_events = 0, beacons_rx = 0, cmds_rx = 0;
    uint32_t ir_age_ms = 0, tof_age_ms = 0;
    uint32_t brownouts = 0;       // Consecutive brownout resets (cam lowers TX power on these)
    int      tx_power_qdbm = 0;   // Wi-Fi TX power in 0.25 dBm units
};

// ESP32U dongle 1 Hz status line ("@D{...}")
struct DongleDiag {
    bool     valid = false;
    uint32_t up_s = 0;
    bool     paired = false;
    uint32_t rx_age_ms = 0;       // Since the last packet from the paired cam
    int      rssi = 0;
    uint32_t rx = 0, chunks = 0, frames_ok = 0, frames_incomplete = 0, frames_busy = 0, foreign = 0;
    uint32_t usb_frames = 0, usb_bytes = 0, usb_write_max_us = 0;
    uint32_t pairs = 0, beacons = 0, pair_acks = 0, heap = 0;
    uint32_t cmd_ok = 0, cmd_fail = 0, telem = 0;
};

// Camera telemetry line ("@T{...}", 5 Hz, independent of video frames)
struct Telemetry {
    bool     valid = false;
    double   age_s = 1e9;         // Filled in by SerialLink::telemetry()
    uint32_t up_s = 0;
    bool     ir_live = false, ir_on = true;
    int      ir_pos = 0;
    std::array<int, 8> ir_vals{};
    bool     tof_live = false;
    uint8_t  tof_mask = 0;
    std::array<int, 8> tof_mm{2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000};
    int      flash_level = 0, res_mode = 0;
};

// Host-side (Studio) link statistics
struct HostDiag {
    uint64_t bytes_rx = 0;        // Raw bytes read from the serial port
    uint64_t frames = 0;          // Frames parsed
    uint64_t resync_bytes = 0;    // Bytes discarded while hunting for a frame header
    uint64_t bad_headers = 0;     // Headers with impossible lengths
    uint64_t reconnects = 0;      // Port (re)opens
    double   last_frame_age_s = 0;
    double   dongle_diag_age_s = 1e9;
    double   max_gap_s = 0;       // Longest gap between frames in the last second
};

// Drive-train sample (STM32 $ENC: encoder ticks x4 + applied PWM), 20 Hz
struct MotorSample {
    uint32_t t_ms = 0;
    int32_t  left = 0, right = 0;
    int      left_pwm = 0, right_pwm = 0, base = 0;
    // The robot's own odometry (encoders + MPU-6050 gyro heading), when the firmware sends it
    bool     has_pose = false;
    int32_t  x_mm = 0, y_mm = 0, heading_cdeg = 9000, heading_enc_cdeg = 9000, gyro_cdps = 0;
    bool     gyro_ok = false;
};

struct MaturityMeta {
    uint64_t ms = 0;
    int width = 0;
    int height = 0;
    uint8_t r = 0, g = 0, b = 0;
    float hue = 0.0f, sat = 0.0f, val = 0.0f;
    float pct_green = 0.0f;
    float pct_yellow = 0.0f;
    float pct_red = 0.0f;
    float pct_blue = 0.0f;
    // Full-frame bounding box (0..1000 normalized)
    bool obj_found = false;
    int bx = 0, by = 0, bw = 0, bh = 0;
    int obj_dx = 0;
    int obj_dist_cm = 0;
    // 3-Row Look-Ahead Maze Path
    bool far_f = false, mid_f = false, near_f = false;
    int far_x = 0, mid_x = 0, near_x = 0;
    int line_err = 0;
    int line_angle = 0;
    std::string path_state = "STRAIGHT";
    // Live STM32 QTR-8RC + 8x VL53L0X ToF (forwarded wirelessly via ESP32 Serial2 -> ESP-NOW)
    bool ir_live = false;
    bool ir_on = true;
    int ir_pos = 0;
    std::array<int, 8> ir_vals{};
    bool tof_live = false;
    uint8_t tof_mask = 0;
    std::array<int, 8> tof_mm{2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000};
    bool sd_ok = false;
    int flash_level = 0; // 0=OFF (boot default), 1=LOW (dim signal), 2=FULL
    int res_mode = 0;    // 0=160x120, 1=240x240, 2=320x240
    std::string stage = "WAITING";
    std::string sd_dir;
    std::string msg = "Waiting for ESP32-CAM on USB...";
    CamDiag diag;
};

struct CameraPacket {
    uint64_t seq = 0;
    MaturityMeta meta;
    std::vector<uint8_t> jpeg;
};

} // namespace perabots
