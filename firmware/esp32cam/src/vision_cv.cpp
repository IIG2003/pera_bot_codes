#include "vision_cv.hpp"
#include "vision_mlp.hpp"   // TinyML colour classifier (tools/tinyml/train_vision_mlp.py; retrain on venue photos)

#include <cmath>
#include <cstring>

namespace perabots::vision {

namespace {

inline uint8_t clamp_u8_int(int32_t v) {
    return (v < 0) ? 0U : (v > 255 ? 255U : static_cast<uint8_t>(v));
}

// Pure integer RGB -> color ID (zero float, zero fmodf -> 20x faster on Xtensa LX6!)
// Color IDs: 0=BG, 1=RED, 2=GREEN, 3=YELLOW, 4=BLUE
inline uint8_t classify_pixel_int(uint8_t r, uint8_t g, uint8_t b) {
    const int32_t cmax = (r > g) ? ((r > b) ? r : b) : ((g > b) ? g : b);
    const int32_t cmin = (r < g) ? ((r < b) ? r : b) : ((g < b) ? g : b);
    const int32_t diff = cmax - cmin;

    // Flight-safe false-green killer:
    // Require brightness >= 64 (~25% V), real chroma >= 35, and saturation >= 40%!
    if (cmax < 64 || diff < 35 || (diff * 100) < (cmax * 40)) {
        return 0U;
    }

    int32_t hue = 0; // 0..359 degrees
    if (cmax == r) {
        hue = (60 * (static_cast<int32_t>(g) - static_cast<int32_t>(b))) / diff;
        if (hue < 0) hue += 360;
    } else if (cmax == g) {
        hue = 120 + (60 * (static_cast<int32_t>(b) - static_cast<int32_t>(r))) / diff;
    } else {
        hue = 240 + (60 * (static_cast<int32_t>(r) - static_cast<int32_t>(g))) / diff;
    }

    if (hue < 18 || hue >= 338) return 1U; // RED (Start / End / Red markers)
    if (hue >= 85 && hue <= 150) return 2U; // GREEN (Green tile / Green cube)
    if (hue >= 22 && hue < 70)   return 3U; // YELLOW
    if (hue >= 195 && hue <= 250) return 4U; // BLUE (Blue tile / Blue cylinder)
    return 0U;
}

// TinyML colour lookup: the MLP is run ONCE per 12-bit colour (4096 entries, ~5 ms at the first frame), so each pixel
// costs one table read - no frame-rate cost. Below 70 % confidence the entry says "use the HSV rules" (0xFF), so an
// MLP trained on synthetic colours can't make a real frame worse than the old rules. VISION_USE_MLP 0 = HSV only.
#ifndef VISION_USE_MLP
#define VISION_USE_MLP 1
#endif
inline uint8_t g_mlp_lut[4096];
inline bool g_mlp_lut_ready = false;
inline void build_mlp_lut() {
    // vision_ml classes Floor, Blue, Green, Red, Yellow -> classify_pixel_int ids 0 BG, 4 BLUE, 2 GREEN, 1 RED, 3 YELLOW
    static constexpr uint8_t kMap[5] = {0U, 4U, 2U, 1U, 3U};
    for (int i = 0; i < 4096; ++i) {
        const uint8_t r = static_cast<uint8_t>(((i >> 8) & 15) * 17), g = static_cast<uint8_t>(((i >> 4) & 15) * 17),
                      b = static_cast<uint8_t>((i & 15) * 17);
        const auto p = vision_ml::classify_rgb(r, g, b);
        g_mlp_lut[i] = p.conf >= 0.70f ? kMap[static_cast<uint8_t>(p.cls)] : 0xFFU;
    }
    g_mlp_lut_ready = true;
}
inline uint8_t classify_pixel(uint8_t r, uint8_t g, uint8_t b) {
#if VISION_USE_MLP
    const uint8_t v = g_mlp_lut[((r >> 4) << 8) | ((g >> 4) << 4) | (b >> 4)];
    if (v != 0xFFU) return v;
#endif
    return classify_pixel_int(r, g, b);
}

inline void rgb_to_hsv_summary(uint8_t r, uint8_t g, uint8_t b,
                               float &h_deg, float &s_pct, float &v_pct) {
    const float rf = r / 255.0f, gf = g / 255.0f, bf = b / 255.0f;
    const float cmax = fmaxf(rf, fmaxf(gf, bf));
    const float cmin = fminf(rf, fminf(gf, bf));
    const float d = cmax - cmin;
    v_pct = cmax * 100.0f;
    s_pct = (cmax > 0.0001f) ? (d / cmax) * 100.0f : 0.0f;
    if (d < 0.0001f)     h_deg = 0.0f;
    else if (cmax == rf) h_deg = 60.0f * fmodf(((gf - bf) / d), 6.0f);
    else if (cmax == gf) h_deg = 60.0f * (((bf - rf) / d) + 2.0f);
    else                 h_deg = 60.0f * (((rf - gf) / d) + 4.0f);
    if (h_deg < 0.0f) h_deg += 360.0f;
}

ScanRow scan_dark_line_row(const uint8_t *buf, int w, int y) {
    ScanRow out{};
    uint32_t luma_sum = 0;
    uint32_t luma_min = 63, luma_max = 0;

    for (int x = 0; x < w; ++x) {
        const size_t idx = static_cast<size_t>(y * w + x) * 2U;
        const uint16_t px = (static_cast<uint16_t>(buf[idx]) << 8) | buf[idx + 1];
        const uint32_t l = (px >> 5) & 0x3FU;
        luma_sum += l;
        if (l < luma_min) luma_min = l;
        if (l > luma_max) luma_max = l;
    }

    if ((luma_max - luma_min) < 12U) return out;

    const uint32_t thresh = (luma_sum / static_cast<uint32_t>(w)) * 62U / 100U;
    int32_t sum_x = 0, cnt = 0;
    for (int x = 0; x < w; ++x) {
        const size_t idx = static_cast<size_t>(y * w + x) * 2U;
        const uint16_t px = (static_cast<uint16_t>(buf[idx]) << 8) | buf[idx + 1];
        if (((px >> 5) & 0x3FU) < thresh) {
            sum_x += ((x - w / 2) * 160) / w;
            ++cnt;
        }
    }
    const int norm_w = (cnt * 160) / w;
    if (norm_w >= 6 && norm_w <= 145 && cnt > 0) {
        out.found = true;
        out.w = static_cast<int16_t>(norm_w);
        out.x = static_cast<int16_t>(sum_x / cnt);
    }
    return out;
}

} // namespace

Result run_classical_cv(const uint8_t *buf, int w, int h,
                        uint32_t now_ms, WbGains &wb, volatile bool &req_wb_cal,
                        bool &did_wb_cal) {
    Result res{};
    res.ms     = now_ms;
    res.width  = static_cast<int16_t>(w);
    res.height = static_cast<int16_t>(h);
    did_wb_cal = false;
#if VISION_USE_MLP
    if (!g_mlp_lut_ready) build_mlp_lut();
#endif

    // Fixed-point Q8 white-balance gains (zero floats in pixel loop!)
    const int32_t wb_r_q8 = static_cast<int32_t>(wb.r * 256.0f);
    const int32_t wb_g_q8 = static_cast<int32_t>(wb.g * 256.0f);
    const int32_t wb_b_q8 = static_cast<int32_t>(wb.b * 256.0f);

    // 2x2 subsampling on 160x120 (4,800 samples) or 3x3 on 320x240 -> < 2 ms/frame!
    const int step = (w >= 240) ? 3 : 2;

    uint8_t  grid[kGridH][kGridW] = {};
    uint8_t  dark_grid[kGridH][kGridW] = {}; // 1 = matte-black obstacle / dark cell (for 20-ray IPM gap finder)
    uint8_t  lum_grid[kGridH][kGridW] = {};  // mean brightness per cell (maze wall finder)
    uint32_t total_px = 0;
    uint32_t tot_c[5] = {};
    uint32_t raw_r = 0, raw_g = 0, raw_b = 0, roi_cnt = 0;
    uint32_t sum_r = 0, sum_g = 0, sum_b = 0;
    // Lower-center floor-tile ROI counters (gy=10..14, gx=6..13 -> floor patch directly ahead of wheels)
    uint32_t fl_total = 0, fl_red = 0, fl_green = 0, fl_blue = 0, fl_black = 0, fl_white = 0;

    for (int gy = 0; gy < kGridH; ++gy) {
        const int y0 = (gy * h) / kGridH;
        const int y1 = ((gy + 1) * h) / kGridH;
        for (int gx = 0; gx < kGridW; ++gx) {
            const int x0 = (gx * w) / kGridW;
            const int x1 = ((gx + 1) * w) / kGridW;

            uint16_t cc[5] = {};
            uint16_t cell_n = 0;
            uint32_t cell_lum = 0;
            uint16_t cell_dark = 0;
            const bool in_center = (gx >= 5 && gx < 15 && gy >= 4 && gy < 11);
            const bool in_floor  = (gx >= 6 && gx < 14 && gy >= 10 && gy < kGridH);

            for (int y = y0; y < y1; y += step) {
                for (int x = x0; x < x1; x += step) {
                    const size_t idx = static_cast<size_t>(y * w + x) * 2U;
                    const uint16_t px = (static_cast<uint16_t>(buf[idx]) << 8) | buf[idx + 1];
                    const int32_t rr = ((px >> 11) & 0x1F) * 255 / 31;
                    const int32_t gg = ((px >> 5)  & 0x3F) * 255 / 63;
                    const int32_t bb = ( px        & 0x1F) * 255 / 31;

                    const uint8_t r = clamp_u8_int((rr * wb_r_q8) >> 8);
                    const uint8_t g = clamp_u8_int((gg * wb_g_q8) >> 8);
                    const uint8_t b = clamp_u8_int((bb * wb_b_q8) >> 8);

                    if (in_center) {
                        raw_r += static_cast<uint32_t>(rr);
                        raw_g += static_cast<uint32_t>(gg);
                        raw_b += static_cast<uint32_t>(bb);
                        sum_r += r; sum_g += g; sum_b += b;
                        ++roi_cnt;
                    }

                    const uint8_t cid = classify_pixel(r, g, b);
                    const uint8_t mx = (r > g) ? ((r > b) ? r : b) : ((g > b) ? g : b);
                    const uint8_t mn = (r < g) ? ((r < b) ? r : b) : ((g < b) ? g : b);
                    if (mx < 75U) ++cell_dark;
                    cell_lum += (static_cast<uint32_t>(r) * 77U + static_cast<uint32_t>(g) * 150U + static_cast<uint32_t>(b) * 29U) >> 8;
                    if (in_floor) {
                        ++fl_total;
                        if (cid == 1U)      ++fl_red;
                        else if (cid == 2U) ++fl_green;
                        else if (cid == 4U) ++fl_blue;
                        else {
                            if (mx < 52U) ++fl_black;
                            else if (mn > 130U && static_cast<uint8_t>(mx - mn) < 48U) ++fl_white;
                        }
                    }
                    cc[cid]++;
                    tot_c[cid]++;
                    ++cell_n;
                    ++total_px;
                }
            }

            uint8_t  best_id = 0;
            uint16_t best_cnt = 0;
            for (uint8_t k = 1; k <= 4; ++k) {
                if (cc[k] > best_cnt) { best_cnt = cc[k]; best_id = k; }
            }
            if (cell_n > 0 && (best_cnt * 100U >= cell_n * 40U)) {
                grid[gy][gx] = best_id;
            }
            if (cell_n > 0 && (cell_dark * 100U >= cell_n * 38U)) {
                dark_grid[gy][gx] = 1U;
            }
            lum_grid[gy][gx] = cell_n ? static_cast<uint8_t>(cell_lum / cell_n) : 0U;
        }
    }

    if (req_wb_cal && roi_cnt > 0) {
        req_wb_cal = false;
        const float mr = static_cast<float>(raw_r) / roi_cnt;
        const float mg = static_cast<float>(raw_g) / roi_cnt;
        const float mb = static_cast<float>(raw_b) / roi_cnt;
        const float gray = (mr + mg + mb) / 3.0f;
        if (mr > 10.0f && mg > 10.0f && mb > 10.0f) {
            wb.r = fminf(1.6f, fmaxf(0.6f, gray / mr));
            wb.g = fminf(1.6f, fmaxf(0.6f, gray / mg));
            wb.b = fminf(1.6f, fmaxf(0.6f, gray / mb));
            did_wb_cal = true;
        }
    }

    if (roi_cnt > 0) {
        res.avg_r = static_cast<uint8_t>(sum_r / roi_cnt);
        res.avg_g = static_cast<uint8_t>(sum_g / roi_cnt);
        res.avg_b = static_cast<uint8_t>(sum_b / roi_cnt);
        rgb_to_hsv_summary(res.avg_r, res.avg_g, res.avg_b, res.avg_h, res.avg_s, res.avg_v);
    }
    if (total_px > 0) {
        res.pct_red    = 100.0f * tot_c[1] / total_px;
        res.pct_green  = 100.0f * tot_c[2] / total_px;
        res.pct_yellow = 100.0f * tot_c[3] / total_px;
        res.pct_blue   = 100.0f * tot_c[4] / total_px;
    }

    // Strictly bounded 4-connected BFS (max 300 iterations — cannot infinite-loop!)
    constexpr int kMaxCells = kGridW * kGridH;
    bool vis[kGridH][kGridW] = {};
    uint8_t qx[kMaxCells], qy[kMaxCells];
    int best_area = 0;
    uint8_t best_col = 0;
    int b_minx = 0, b_maxx = 0, b_miny = 0, b_maxy = 0;

    for (int sy = 0; sy < kGridH; ++sy) {
        for (int sx = 0; sx < kGridW; ++sx) {
            const uint8_t col = grid[sy][sx];
            if (col == 0 || vis[sy][sx]) continue;

            int head = 0, tail = 0;
            qx[tail] = static_cast<uint8_t>(sx);
            qy[tail] = static_cast<uint8_t>(sy);
            ++tail;
            vis[sy][sx] = true;
            int minx = sx, maxx = sx, miny = sy, maxy = sy;

            while (head < tail && head < kMaxCells) {
                const int cx = qx[head], cy = qy[head];
                ++head;
                if (cx < minx) minx = cx;
                if (cx > maxx) maxx = cx;
                if (cy < miny) miny = cy;
                if (cy > maxy) maxy = cy;

                static constexpr int dx4[4] = {-1, 1, 0, 0};
                static constexpr int dy4[4] = {0, 0, -1, 1};
                for (int d = 0; d < 4; ++d) {
                    const int nx = cx + dx4[d], ny = cy + dy4[d];
                    if (nx >= 0 && nx < kGridW && ny >= 0 && ny < kGridH &&
                        !vis[ny][nx] && grid[ny][nx] == col && tail < kMaxCells) {
                        vis[ny][nx] = true;
                        qx[tail] = static_cast<uint8_t>(nx);
                        qy[tail] = static_cast<uint8_t>(ny);
                        ++tail;
                    }
                }
            }

            if (tail > best_area) {
                best_area = tail;
                best_col  = col;
                b_minx = minx; b_maxx = maxx; b_miny = miny; b_maxy = maxy;
            }
        }
    }

    static constexpr const char *kNames[5] = {
        "NONE", "RED_OBJECT", "GREEN_OBJECT", "YELLOW_OBJECT", "BLUE_OBJECT"
    };

    if (best_area >= 4) {
        res.obj_found = true;
        res.bx = static_cast<int16_t>((b_minx * 1000) / kGridW);
        res.by = static_cast<int16_t>((b_miny * 1000) / kGridH);
        res.bw = static_cast<int16_t>(((b_maxx - b_minx + 1) * 1000) / kGridW);
        res.bh = static_cast<int16_t>(((b_maxy - b_miny + 1) * 1000) / kGridH);
        const int cx_norm = res.bx + res.bw / 2;
        res.obj_dx = static_cast<int16_t>(((cx_norm - 500) * 160) / 1000);
        // Pinhole distance for 5 cm PeraBots cube/cylinder (OV3660 ~65 deg HFOV)
        const int span = (res.bw > res.bh) ? res.bw : res.bh;
        res.obj_dist_cm = (span > 20) ? static_cast<int16_t>(3900 / span) : 120;
        if (res.obj_dist_cm > 150) res.obj_dist_cm = 150;
        strncpy(res.stage, kNames[best_col], sizeof(res.stage) - 1);
    } else {
        strncpy(res.stage, "NONE", sizeof(res.stage) - 1);
    }

    // 3-Row Look-Ahead Maze Path & Junction Detector
    res.row_far  = scan_dark_line_row(buf, w, (h * 50) / 100);
    res.row_mid  = scan_dark_line_row(buf, w, (h * 68) / 100);
    res.row_near = scan_dark_line_row(buf, w, (h * 85) / 100);

    if (res.row_near.found)      res.line_err = res.row_near.x;
    else if (res.row_mid.found)  res.line_err = res.row_mid.x;
    else if (res.row_far.found)  res.line_err = res.row_far.x;

    if (res.row_far.found && res.row_near.found) {
        res.line_angle = static_cast<int16_t>(res.row_far.x - res.row_near.x);
    }

    const char *pstate = "STRAIGHT";
    if (!res.row_near.found && !res.row_mid.found && !res.row_far.found) {
        pstate = "DEAD_END";
    } else if ((res.row_mid.found && res.row_mid.w > 95) ||
               (res.row_near.found && res.row_near.w > 95)) {
        pstate = res.row_far.found ? "CROSS" : "T_JUNCTION";
    } else if (!res.row_far.found && res.row_mid.found) {
        pstate = (res.row_mid.x < -12) ? "LEFT_TURN" :
                 (res.row_mid.x >  12) ? "RIGHT_TURN" : "DEAD_END";
    } else if (res.line_angle < -18) {
        pstate = "CURVE_LEFT";
    } else if (res.line_angle > 18) {
        pstate = "CURVE_RIGHT";
    }
    strncpy(res.path_state, pstate, sizeof(res.path_state) - 1);

    // Lower-center floor-tile majority vote (Trials 1 & 2: Red markers, Blue/Green tiles, Black/White floor)
    const char *fcol = "UNKNOWN";
    if (fl_total > 0U) {
        if (fl_red * 100U >= fl_total * 28U)        fcol = "RED";
        else if (fl_blue * 100U >= fl_total * 28U)  fcol = "BLUE";
        else if (fl_green * 100U >= fl_total * 28U) fcol = "GREEN";
        else if (fl_black * 100U >= fl_total * 45U) fcol = "BLACK";
        else if (fl_white * 100U >= fl_total * 45U) fcol = "WHITE";
    }
    strncpy(res.floor_color, fcol, sizeof(res.floor_color) - 1);

    // 20-Ray Perspective + OV3660 Barrel-Curvature (k1=-0.15) Free-Space Gap & Best-Angle Finder
    // Calibrated for Design 3/4 Mars Rover Mast (H = 158.5 mm, tilt = 34 deg, 66 deg HFOV / 51.9 deg VFOV).
    // Scans each column bottom-up to the first dark obstacle and finds the best corridor >= 14 cm wide!
    static constexpr uint8_t kRowDistCm[kGridH] = {
        95, 71, 56, 46, 38, 32, 27, 23, 20, 18, 16, 14, 12, 11, 10
    };
    static constexpr int8_t kColAngDeg[kGridW] = {
        35, 31, 28, 24, 20, 17, 13, 9, 6, 2, -2, -6, -9, -13, -17, -20, -24, -28, -31, -35
    };
    uint8_t ray_cm[kGridW];
    for (int gx = 0; gx < kGridW; ++gx) {
        uint8_t clear_cm = 95U;
        for (int gy = kGridH - 1; gy >= 0; --gy) {
            if (dark_grid[gy][gx]) {
                clear_cm = (gy < kGridH - 1) ? kRowDistCm[gy + 1] : 6U;
                break;
            }
        }
        ray_cm[gx] = clear_cm;
    }

    int32_t best_score = -100000;
    int16_t best_deg   = 0;
    int16_t best_cm    = 0;
    for (int gx0 = 0; gx0 < kGridW; ++gx0) {
        uint8_t d_min = 95U;
        for (int gx1 = gx0; gx1 < kGridW; ++gx1) {
            if (ray_cm[gx1] < d_min) d_min = ray_cm[gx1];
            const int d_ang = static_cast<int>(kColAngDeg[gx0]) - static_cast<int>(kColAngDeg[gx1]) + 4;
            // Real chord width (cm) at bottleneck distance d_min (rad = deg * 174 / 10000)
            const int width_cm = (static_cast<int>(d_min) * d_ang * 174) / 10000;
            if (width_cm >= 14 && d_min >= 12U) { // >= 14 cm fits 10.8 cm Design 4 Pocket (and 12.4 cm D3) cleanly!
                const int mid_ang = (static_cast<int>(kColAngDeg[gx0]) + static_cast<int>(kColAngDeg[gx1])) / 2;
                const int abs_ang = (mid_ang < 0) ? -mid_ang : mid_ang;
                const int32_t score = static_cast<int32_t>(d_min) * 12
                                    + static_cast<int32_t>(width_cm) * 3
                                    - static_cast<int32_t>(abs_ang) * 4;
                if (score > best_score) {
                    best_score = score;
                    best_deg   = static_cast<int16_t>(mid_ang);
                    best_cm    = static_cast<int16_t>(d_min);
                }
            }
        }
    }
    res.gap_deg = best_deg;
    res.gap_cm  = best_cm;

    // Maze wall finder: the floor right ahead (bottom-centre cells, not a coloured tile) is the reference; walking up
    // each column, the first two cells in a row that differ from it by > 55 in brightness (and are no tile colour)
    // are a wall: its foot is that cell's lower edge. Per sector the median foot of the columns that found one, when
    // at least half did; none found = clear to the top of the view. Works for walls lighter OR darker than the floor.
    {
        uint32_t ref = 0, nref = 0;
        for (int gy = kGridH - 2; gy < kGridH; ++gy)
            for (int gx = 8; gx < 12; ++gx)
                if (grid[gy][gx] == 0U) { ref += lum_grid[gy][gx]; ++nref; }
        static constexpr int kSec[4] = {0, 7, 13, kGridW};
        for (int s = 0; s < 3; ++s) {
            if (nref < 3U) { res.wall_a10[s] = Result::kWallUnknown; continue; }
            const int fl = static_cast<int>(ref / nref);
            int foot[kGridW]; int nf = 0, ncol = 0;
            for (int gx = kSec[s]; gx < kSec[s + 1]; ++gx) {
                ++ncol;
                for (int gy = kGridH - 2; gy >= 1; --gy) {
                    auto wallish = [&](int yy) {
                        const int d = static_cast<int>(lum_grid[yy][gx]) - fl;
                        const uint8_t id = grid[yy][gx];
                        return (d > 55 || d < -55) && id != 1U && id != 2U && id != 4U;
                    };
                    if (wallish(gy) && wallish(gy - 1)) { foot[nf++] = gy; break; }
                }
            }
            if (nf * 2 < ncol) { res.wall_a10[s] = Result::kWallClear; continue; }
            for (int i = 1; i < nf; ++i) for (int j = i; j > 0 && foot[j] < foot[j - 1]; --j) { const int q = foot[j]; foot[j] = foot[j - 1]; foot[j - 1] = q; }
            const int gy = foot[nf / 2];
            // lower edge of that cell, as an angle below the image centre (51.9 deg vertical field of view)
            const float yfrac = static_cast<float>(gy + 1) / static_cast<float>(kGridH);
            res.wall_a10[s] = static_cast<int16_t>((yfrac - 0.5f) * 519.0f);
        }
    }
    return res;
}

} // namespace perabots::vision
