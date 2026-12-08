#pragma once

#include <cstdint>

namespace perabots::vision {

inline constexpr int kGridW = 20;
inline constexpr int kGridH = 15;

struct ScanRow {
    bool    found = false;
    int16_t x     = 0; // normalized -80..+80
    int16_t w     = 0; // normalized 0..160
};

struct Result {
    uint32_t ms = 0;
    int16_t  width = 0, height = 0;
    uint8_t  avg_r = 0, avg_g = 0, avg_b = 0;
    float    avg_h = 0.0f, avg_s = 0.0f, avg_v = 0.0f;
    float    pct_green = 0.0f, pct_yellow = 0.0f, pct_red = 0.0f, pct_blue = 0.0f;

    // Largest contiguous colored object bounding box (0..1000 normalized)
    bool     obj_found = false;
    int16_t  bx = 0, by = 0, bw = 0, bh = 0;
    int16_t  obj_dx = 0;      // -80..+80
    int16_t  obj_dist_cm = 0; // pinhole estimate for 5 cm PeraBots cube/cylinder
    char     stage[24] = "NONE";

    // 3-Row Look-Ahead Path & Maze Junction Detector
    ScanRow  row_far{}, row_mid{}, row_near{};
    int16_t  line_err = 0;   // -80..+80
    int16_t  line_angle = 0; // far.x - near.x
    char     path_state[20] = "STRAIGHT";

    // Dedicated Lower-Center Floor Tile ROI Classifier (Trials 1 & 2: RED / BLUE / GREEN / BLACK / WHITE / UNKNOWN)
    char     floor_color[12] = "UNKNOWN";

    // Perspective & Barrel-Curvature-Corrected Free-Space Gap Finder (Trial 1: fits >= 18 cm robot width!)
    int16_t  gap_deg = 0;  // Best steering angle (-35..+35 deg, + = Left CCW, - = Right CW)
    int16_t  gap_cm  = 0;  // Bottleneck clear depth along best >= 18 cm corridor (0..90 cm; 0 = blocked)
    // Wall boundary per sector (left / centre / right third of the image): where the floor ends and a wall begins,
    // as the angle BELOW the image centre in 0.1 deg (+ = lower in the image). The STM32 turns it into a distance
    // with the mast's actual tilt (H = 158.5 mm): d = H / tan(tilt + angle). kWallClear = floor all the way to the
    // top of the view in that sector, kWallUnknown = no usable floor reference (e.g. a wall as dark as the floor).
    static constexpr int16_t kWallClear = 9999, kWallUnknown = -9999;
    int16_t  wall_a10[3] = {kWallUnknown, kWallUnknown, kWallUnknown};
};

struct WbGains {
    volatile float r = 1.14f;
    volatile float g = 0.88f; // Compensates OV3660 slight green bias
    volatile float b = 1.05f;
};

// Pure-integer HSV classical CV (< 2 ms per frame on ESP32 Core 0!)
Result run_classical_cv(const uint8_t *rgb565, int w, int h,
                        uint32_t now_ms, WbGains &wb, volatile bool &req_wb_cal,
                        bool &did_wb_cal);

} // namespace perabots::vision
