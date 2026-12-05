module;

#include <array>
#include <cstdint>
#include <string>
#include <vector>

export module perabots.protocol;

export namespace perabots {

inline constexpr std::array<uint8_t, 4> kFrameMagic{0xAA, 0x55, 0xFE, 0xED};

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
    int flash_level = 1; // 0=OFF, 1=LOW (fill), 2=HIGH
    int res_mode = 0;    // 0=160x120, 1=240x240, 2=320x240
    std::string stage = "WAITING";
    std::string sd_dir;
    std::string msg = "Waiting for ESP32-CAM on USB...";
};

struct CameraPacket {
    uint64_t seq = 0;
    MaturityMeta meta;
    std::vector<uint8_t> jpeg;
};

} // namespace perabots
