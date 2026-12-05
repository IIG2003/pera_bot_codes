#include <algorithm>
#include <csignal>
#include <cstdio>
#include <deque>
#include <raylib.h>
#include <string>
#include <vector>

import perabots.protocol;
import perabots.serial_link;
import perabots.stm32_link;
import perabots.jpeg;
import perabots.ui;
import perabots.diag_monitor;
import perabots.motor_panel;

struct CmdEntry {
    const char *cmd;
    const char *desc;
};

static constexpr CmdEntry kCommands[] = {
    {"help",       "List all available console commands"},
    {"tof",        "Print all 8 VL53L0X ToF distances (mm) & online mask"},
    {"tof scan",   "Re-run VL53L0X XSHUT bus scan on STM32H743"},
    {"qtr",        "Print all 8 QTR-8RC raw (us), normalized, & line pos"},
    {"ir on",      "Turn STM32 QTR-8RC IR emitters (PE6) ON"},
    {"ir off",     "Turn STM32 QTR-8RC IR emitters (PE6) OFF"},
    {"ir toggle",  "Toggle STM32 QTR-8RC IR emitters (PE6)"},
    {"wb",         "Calibrate ESP32-CAM White Balance (aim at white paper)"},
    {"cal",        "Full arena calibration (QTR-8RC reset + ESP32 WB cal)"},
    {"flash",      "Toggle ESP32-CAM Flash LED OFF / LOW (dim signal)"},
    {"flash off",  "ESP32-CAM Flash LED OFF"},
    {"flash low",  "ESP32-CAM Flash LED LOW (dim PWM signal, battery-safe)"},
    {"flash high", "ESP32-CAM Flash LED FULL (competition lighting, drains battery)"},
    {"res 160",    "Switch ESP32-CAM to 160x120 (Fast)"},
    {"res 240",    "Switch ESP32-CAM to 240x240 (Balanced)"},
    {"res 320",    "Switch ESP32-CAM to 320x240 (Sharp)"},
    {"mode espnow","Force wireless ESP-NOW dongle mode (921600 baud)"},
    {"mode usb",   "Force wired ESP32-CAM USB mode (115200 baud)"},
    {"diag",       "Toggle link diagnostics overlay (also key D)"},
    {"sd",         "STM32 microSD logger status (file, size, errors) via ST-Link"},
    {"motor",      "Drive-train panel: W/A/S/D drive, speed, odometry map (also key M)"},
    {"clear",      "Clear console output"},
};

int main(int argc, char **argv) {
    // Prevent SIGPIPE from killing Studio when ST-Link / OpenOCD TCP socket closes on unplug
    std::signal(SIGPIPE, SIG_IGN);
    const std::string port_hint = (argc > 1) ? argv[1] : "/dev/cu.usbserial-0001";

    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT | FLAG_WINDOW_HIGHDPI);
    InitWindow(1180, 750, "PeraBots Studio — Vision + 8x ToF + QTR-8RC + Console");
    SetTargetFPS(60);
    SetExitKey(KEY_NULL); // Esc leaves the console search bar; it must not quit Studio

    perabots::ui::Theme theme;
    theme.load();

    perabots::SerialLink link(port_hint, 115200);
    link.start();

    perabots::Stm32Link stm32;
    stm32.start();

    Texture2D cam_tex{};
    bool has_tex = false;
    uint64_t last_seq = 0;

    // Command confirmation (Resolution / Flash dropdowns)
    struct Pending { int want = -1; double t = 0.0; int tries = 0; char base = '1'; };
    Pending pend_res{}, pend_flash{};

    // Dropdowns: link mode (top bar, opens down) + resolution / flash (bottom row, open up)
    perabots::ui::Dropdown dd_link{};
    perabots::ui::Dropdown dd_res{};
    perabots::ui::Dropdown dd_flash{};
    dd_res.up = dd_flash.up = true;
    // Link is chosen only here (default ESP-NOW); index == LinkMode
    static constexpr const char *kLinkItems[]  = {"ESP-NOW dongle (default)", "CAM USB (wired)"};
    static constexpr const char *kLinkShort[]  = {"ESP-NOW", "CAM USB"};
    static constexpr const char *kResItems[]   = {"160x120  Fast", "240x240  Balanced", "320x240  Sharp"};
    static constexpr const char *kResShort[]   = {"160x120", "240x240", "320x240"};
    static constexpr const char *kFlashItems[] = {"Flash OFF", "Flash LOW (dim signal)", "Flash FULL (competition)"};
    static constexpr const char *kFlashShort[] = {"Flash OFF", "Flash LOW", "Flash FULL"};
    perabots::MaturityMeta meta{};

    // Interactive searchable console state
    bool console_focused = false;
    std::string input_buf;
    std::deque<std::string> console_lines;
    auto log_line = [&](const std::string &s) {
        console_lines.push_front(s);
        if (console_lines.size() > 30) console_lines.pop_back();
    };
    log_line("PeraBots Studio Console ready - click bar or press '/' to search commands (type 'help').");

    // Link monitor: CSV + 0-FPS drop events with likely cause (overlay: key D / 'diag')
    perabots::LinkMonitor monitor;
    monitor.start_logs();
    bool show_diag = false;

    // Drive-train panel (port of the motor_ui.py dashboard). Commands go over ST-Link when it is
    // connected (direct memory write), otherwise through the camera relay ("!MOT,c" -> "$MOT,c").
    perabots::MotorPanel motor;
    bool show_motor = false;
    uint64_t last_mot_seq = 0;
    motor.send_cmd = [&](char c) {
        if (stm32.snapshot().connected) stm32.motor_cmd(c);
        else link.send_text(std::string("!MOT,") + c + "\n");
    };
    motor.send_speed = [&](int v) {
        if (stm32.snapshot().connected) stm32.motor_speed(v);
        else link.send_text("!SPD," + std::to_string(v) + "\n");
    };
    log_line("[DIAG] Link log -> " + monitor.log_dir() + "  (press D for diagnostics)");

    // Helper: route ESP32 commands directly over ESP-NOW/USB when streaming, else STM32 PD5 -> IO14
    auto send_esp = [&](char c) {
        if (link.streaming() || !stm32.snapshot().connected) link.send_command(c);
        else stm32.send_esp_cmd(c);
    };

    auto execute_cmd = [&](const std::string &raw_cmd, const perabots::Stm32Telemetry &stm) {
        std::string c = raw_cmd;
        while (!c.empty() && c.front() == ' ') c.erase(c.begin());
        while (!c.empty() && c.back()  == ' ') c.pop_back();
        if (c.empty()) return;
        log_line("> " + c);

        if (c == "help") {
            log_line("Commands: tof | tof scan | qtr | ir on/off/toggle | cal | wb | flash [off/low/high] | res 160/240/320 | mode espnow/usb | diag | clear");
        } else if (c == "sd") {
            if (!stm.connected) {
                log_line("[SD] Connect the ST-Link to read the STM32 microSD logger status");
            } else if (!stm.sd_valid) {
                log_line("[SD] STM32 firmware has no SD logger (flash the latest stm32h7 build)");
            } else {
                static constexpr const char *kSt[] = {"NO CARD", "LOGGING", "ERROR (retrying)", "PAUSED"};
                static constexpr const char *kRst[] = {"POWERON", "NRST", "SW", "IWDG", "BROWNOUT", "OTHER"};
                char b[220];
                std::snprintf(b, sizeof(b),
                              "[SD] %s  file LOG%05d.CSV  %.1f KB  errors %d  dropped %d  slowest write %.1f ms  | last reset: %s",
                              kSt[std::clamp(stm.sd_state, 0, 3)], stm.sd_file, stm.sd_bytes / 1024.0,
                              stm.sd_errors, stm.sd_dropped, stm.sd_max_write_us / 1000.0,
                              kRst[std::clamp(stm.reset_cause, 0, 5)]);
                log_line(b);
            }
        } else if (c == "motor") {
            show_motor = !show_motor;
            if (!show_motor) motor.stop_if_moving();
        } else if (c == "diag") {
            show_diag = !show_diag;
        } else if (c == "clear") {
            console_lines.clear();
        } else if (c == "ir on") {
            if (stm.connected) stm32.set_ir(true);
            link.send_command('O');
            log_line("[STM32] PE6 IR emitters -> ON");
        } else if (c == "ir off") {
            if (stm.connected) stm32.set_ir(false);
            link.send_command('X');
            log_line("[STM32] PE6 IR emitters -> OFF");
        } else if (c == "ir toggle") {
            // One path only: with ST-Link AND the cam link up, toggling via both flipped it twice
            if (stm.connected) stm32.toggle_ir(); else link.send_command('I');
            log_line("[STM32] Toggled PE6 IR emitters");
        } else if (c == "tof scan") {
            if (stm.connected) stm32.rescan_tof(); else link.send_command('T');
            log_line("[STM32] Triggered 8x VL53L0X XSHUT rescan (PB2..PB14)");
        } else if (c == "cal") {
            link.send_command('C');
            if (stm.connected) stm32.send_esp_cmd('W');
            log_line("[ROBOT] Full arena calibration (QTR + WB) sent");
        } else if (c == "tof") {
            const bool have_tof = stm.connected || meta.tof_live;
            if (!have_tof) {
                log_line("[STM32] No ToF data yet (connect ST-Link or ESP-NOW dongle)");
            } else {
                const uint8_t mask = stm.connected ? stm.tof_mask : meta.tof_mask;
                const auto &mm     = stm.connected ? stm.tof_mm   : meta.tof_mm;
                char buf[220];
                std::snprintf(buf, sizeof(buf),
                              "ToF (%s) mask=0x%02X | T1:%d T2:%d T3:%d T4:%d T5:%d T6:%d T7:%d T8:%d (mm)",
                              stm.connected ? "ST-LINK" : "WIRELESS", mask,
                              (mask & 0x01) ? mm[0] : -1, (mask & 0x02) ? mm[1] : -1,
                              (mask & 0x04) ? mm[2] : -1, (mask & 0x08) ? mm[3] : -1,
                              (mask & 0x10) ? mm[4] : -1, (mask & 0x20) ? mm[5] : -1,
                              (mask & 0x40) ? mm[6] : -1, (mask & 0x80) ? mm[7] : -1);
                log_line(buf);
            }
        } else if (c == "qtr") {
            if (!stm.connected && !meta.ir_live) {
                log_line("[STM32] No QTR data yet (connect ST-Link or ESP-NOW dongle)");
            } else if (stm.connected) {
                char buf[220];
                std::snprintf(buf, sizeof(buf),
                              "QTR (ST-LINK) IR=%s pos=%+d | raw(us): [%d,%d,%d,%d,%d,%d,%d,%d]",
                              stm.ir_on ? "ON" : "OFF", stm.ir_pos,
                              stm.ir_raw[0], stm.ir_raw[1], stm.ir_raw[2], stm.ir_raw[3],
                              stm.ir_raw[4], stm.ir_raw[5], stm.ir_raw[6], stm.ir_raw[7]);
                log_line(buf);
            } else {
                char buf[220];
                std::snprintf(buf, sizeof(buf),
                              "QTR (WIRELESS) IR=%s pos=%+d | norm: [%d,%d,%d,%d,%d,%d,%d,%d]",
                              meta.ir_on ? "ON" : "OFF", meta.ir_pos,
                              meta.ir_vals[0], meta.ir_vals[1], meta.ir_vals[2], meta.ir_vals[3],
                              meta.ir_vals[4], meta.ir_vals[5], meta.ir_vals[6], meta.ir_vals[7]);
                log_line(buf);
            }
        } else if (c == "wb")      { send_esp('W'); log_line("[STM32->ESP32] White Balance Calibrate sent"); }
        else if (c == "flash")     { send_esp('F'); log_line("[ESP32] Flash toggled OFF/LOW"); }
        else if (c == "res 160")   { send_esp('1'); log_line("[STM32->ESP32] Resolution -> 160x120"); }
        else if (c == "res 240")   { send_esp('2'); log_line("[STM32->ESP32] Resolution -> 240x240"); }
        else if (c == "res 320")   { send_esp('3'); log_line("[STM32->ESP32] Resolution -> 320x240"); }
        else if (c == "flash off")  { send_esp('4'); log_line("[ESP32] Flash -> OFF"); }
        else if (c == "flash low")  { send_esp('5'); log_line("[ESP32] Flash -> LOW"); }
        else if (c == "flash high") { send_esp('6'); log_line("[ESP32] Flash -> FULL"); }
        else if (c == "mode espnow") { link.set_mode(perabots::LinkMode::EspNow);   log_line("[LINK] Mode -> ESP-NOW DONGLE (921600)"); }
        else if (c == "mode usb")    { link.set_mode(perabots::LinkMode::WiredCam); log_line("[LINK] Mode -> CAM USB (115200)"); }
        else {
            log_line("Unknown command '" + c + "' — type 'help' or search with autocomplete.");
        }
    };

    while (!WindowShouldClose()) {
        const auto stm = stm32.snapshot();

        // Filter matching commands for live searchable autocomplete
        std::vector<const CmdEntry *> matches;
        for (const auto &e : kCommands) {
            if (input_buf.empty() || std::string(e.cmd).find(input_buf) != std::string::npos ||
                std::string(e.desc).find(input_buf) != std::string::npos) {
                matches.push_back(&e);
            }
        }

        // Console keyboard handling vs global single-key shortcuts
        if (console_focused) {
            int ch = GetCharPressed();
            while (ch > 0) {
                if (ch >= 32 && ch <= 125 && input_buf.size() < 48) {
                    input_buf.push_back(static_cast<char>(ch));
                }
                ch = GetCharPressed();
            }
            if (IsKeyPressed(KEY_BACKSPACE) && !input_buf.empty()) input_buf.pop_back();
            if (IsKeyPressed(KEY_TAB) && !matches.empty()) input_buf = matches[0]->cmd;
            if (IsKeyPressed(KEY_ESCAPE)) console_focused = false;
            if (IsKeyPressed(KEY_ENTER)) {
                std::string to_run = input_buf;
                if (!to_run.empty() && !matches.empty()) {
                    bool exact = false;
                    for (auto *m : matches) if (to_run == m->cmd) exact = true;
                    if (!exact && matches.size() == 1) to_run = matches[0]->cmd;
                }
                execute_cmd(to_run, stm);
                input_buf.clear();
            }
        } else {
            if (IsKeyPressed(KEY_SLASH)) { console_focused = true; input_buf.clear(); }
            if (IsKeyPressed(KEY_M)) {
                show_motor = !show_motor;
                if (!show_motor) motor.stop_if_moving();   // Never leave the robot driving
            }
        }
        if (!console_focused && show_motor) {
            motor.handle_input();                            // W/A/S/D drive here, not shortcuts
        } else if (!console_focused) {
            if (IsKeyPressed(KEY_D)) show_diag = !show_diag;
            if (IsKeyPressed(KEY_F)) { send_esp('F'); log_line("[ESP32] Flash toggled OFF/LOW"); }
            if (IsKeyPressed(KEY_W)) { send_esp('W'); log_line("[STM32->ESP32] WB Calibrate"); }
            if (IsKeyPressed(KEY_I)) {
                if (stm.connected) stm32.toggle_ir(); else link.send_command('I');
                log_line("[STM32] IR Toggle");
            }
            if (IsKeyPressed(KEY_R)) { send_esp('R'); log_line("[STM32->ESP32] Resolution cycle"); }
            if (IsKeyPressed(KEY_ONE))   send_esp('1');
            if (IsKeyPressed(KEY_TWO))   send_esp('2');
            if (IsKeyPressed(KEY_THREE)) send_esp('3');
        }

        bool new_packet = false;
        if (auto pkt = link.take_latest_if_newer(last_seq)) {
            new_packet = true;
            last_seq = pkt->seq;
            meta = pkt->meta;
            if (!pkt->jpeg.empty()) {
                auto dec = perabots::decode_jpeg_rgba(pkt->jpeg.data(), pkt->jpeg.size());
                if (!dec.rgba.empty()) {
                    if (has_tex && cam_tex.width == dec.width && cam_tex.height == dec.height) {
                        UpdateTexture(cam_tex, dec.rgba.data());
                    } else {
                        if (has_tex) UnloadTexture(cam_tex);
                        Image img{
                            .data = dec.rgba.data(), .width = dec.width, .height = dec.height,
                            .mipmaps = 1, .format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8
                        };
                        cam_tex = LoadTextureFromImage(img);
                        SetTextureFilter(cam_tex, TEXTURE_FILTER_BILINEAR);
                        has_tex = true;
                    }
                }
            }
        }

        monitor.update(link, meta, new_packet, log_line);
        for (const auto &ms : link.take_motor_samples()) motor.add_sample(ms);   // Wireless $ENC (20 Hz)
        if (stm.connected && stm.mot_valid && stm.mot_seq != last_mot_seq) {    // ST-Link (~10 Hz)
            last_mot_seq = stm.mot_seq;
            perabots::MotorSample ms{stm.mot_t_ms, stm.enc_left, stm.enc_right, stm.pwm_left, stm.pwm_right, stm.mot_base};
            if (stm.pose_valid) {
                ms.has_pose = true;
                ms.x_mm = stm.pose_x_mm; ms.y_mm = stm.pose_y_mm; ms.heading_cdeg = stm.heading_cdeg;
                ms.heading_enc_cdeg = stm.heading_enc_cdeg; ms.gyro_cdps = stm.gyro_cdps; ms.gyro_ok = stm.gyro_ok;
            }
            motor.add_sample(ms);
        }

        const bool cam_live = link.streaming();
        const auto ltype    = link.link_type();

        // Keep STM32 (ST-Link) and ESP-NOW telemetry cleanly separated (no stale flags on unplug)
        // Wireless STM32 telemetry comes from the camera's 5 Hz "@T" line, independent of video,
        // so the sensor panel keeps updating (and shows WAIT when stale) even if video freezes.
        const auto tel = link.telemetry();
        const bool tel_fresh = tel.valid && tel.age_s < 1.0;
        const bool cur_ir_live   = stm.connected ? true        : (tel_fresh ? tel.ir_live  : (cam_live && meta.ir_live));
        const bool cur_ir_on     = stm.connected ? stm.ir_on   : (tel_fresh ? tel.ir_on    : meta.ir_on);
        const int  cur_ir_pos    = stm.connected ? stm.ir_pos  : (tel_fresh ? tel.ir_pos   : meta.ir_pos);
        const auto &cur_ir_vals  = stm.connected ? stm.ir_norm : (tel_fresh ? tel.ir_vals  : meta.ir_vals);
        const bool cur_tof_live  = stm.connected ? true        : (tel_fresh ? tel.tof_live : (cam_live && meta.tof_live));
        const uint8_t cur_tof_mask = stm.connected ? stm.tof_mask :
                                     (tel_fresh ? (tel.tof_live ? tel.tof_mask : 0) : (cam_live ? meta.tof_mask : 0));
        const auto   &cur_tof_mm   = stm.connected ? stm.tof_mm   : (tel_fresh ? tel.tof_mm : meta.tof_mm);

        // Camera state as last reported (telemetry is fresher than video metadata)
        const int cam_res   = std::clamp(tel_fresh ? tel.res_mode    : meta.res_mode, 0, 2);
        const int cam_flash = std::clamp(tel_fresh ? tel.flash_level : meta.flash_level, 0, 2);

        // Confirm Resolution / Flash changes: re-send until the camera reports the new value
        // (up to 3 tries, 1.5 s apart), then warn instead of silently showing the old state.
        auto confirm = [&](Pending &pd, int actual, const char *what) {
            if (pd.want < 0) return;
            if (actual == pd.want && (tel_fresh || cam_live)) { pd.want = -1; return; }
            if (GetTime() - pd.t < 1.5) return;
            if (pd.tries < 3) {
                send_esp(static_cast<char>(pd.base + pd.want));
                pd.t = GetTime();
                ++pd.tries;
            } else {
                log_line(std::string("[WARN] Camera did not confirm ") + what + " change (weak link? press D)");
                pd.want = -1;
            }
        };
        confirm(pend_res, cam_res, "resolution");
        confirm(pend_flash, cam_flash, "flash");

        BeginDrawing();
        ClearBackground(perabots::ui::kBg);

        const Vector2 mpos = GetMousePosition();

        // Helper for compact clickable icon + status pill
        auto draw_link_pill = [&](float x, float y, float w, int icon_cp, const char *lbl,
                                  Color fg, Color bg, bool clickable = false, bool selected = false) -> bool {
            Rectangle r{x, y, w, 26};
            const bool hov = clickable && CheckCollisionPointRec(mpos, r);
            DrawRectangleRounded(r, 0.45f, 8, hov ? perabots::ui::kSlateH : bg);
            const Color bcol = selected ? Color{56, 189, 248, 255}
                                        : ColorAlpha(fg, hov ? 0.85f : 0.45f);
            DrawRectangleRoundedLinesEx(r, 0.45f, 8, selected ? 2.0f : 1.0f, bcol);
            const Vector2 ts = MeasureTextEx(theme.mono, lbl, 11.5f, 0.3f);
            const float tot = 14.0f + 5.0f + ts.x;
            const float sx = r.x + (r.width - tot) * 0.5f;
            perabots::ui::draw_icon(theme, icon_cp, sx, r.y + 6.0f, 14.0f, fg);
            perabots::ui::draw_text(theme.mono, lbl, sx + 19.0f, r.y + (r.height - ts.y) * 0.5f, 11.5f, fg);
            return hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
        };

        const int link_idx  = static_cast<int>(link.mode());
        const int res_idx   = cam_res;
        const int flash_idx = cam_flash;

        if (!show_diag && !show_motor) {
        // ===== Top-Left Card: Live ESP32-CAM Vision =====
        perabots::ui::draw_card({16, 16, 668, 540});

        perabots::ui::draw_icon(theme, perabots::ui::icons::kCamera, 34, 29, 20, {56, 189, 248, 255});
        perabots::ui::draw_text(theme.sans, "ESP32-CAM Vision", 62, 28, 20, perabots::ui::kText);

        // Link 1: ESP-NOW Wireless Dongle status pill
        const auto cur_mode  = link.mode();
        const bool is_dongle = (ltype == perabots::LinkType::Dongle);
        const bool is_wired  = (ltype == perabots::LinkType::WiredCam);
        const bool esp_sel   = (cur_mode == perabots::LinkMode::EspNow);
        const bool usb_sel   = (cur_mode == perabots::LinkMode::WiredCam);

        // Link status pills (status only; the mode is chosen in the Link dropdown)
        if (is_dongle && link.usb_error()) {
            draw_link_pill(240, 25, 96, perabots::ui::icons::kWifi, "REPLUG!", {248, 113, 113, 255}, {69, 10, 10, 255}, false, esp_sel);
        } else if (is_dongle && cam_live) {
            draw_link_pill(240, 25, 96, perabots::ui::icons::kWifi, "ESP-NOW", {74, 222, 128, 255}, {20, 83, 45, 220}, false, esp_sel);
        } else if (is_dongle && link.connected()) {
            draw_link_pill(240, 25, 96, perabots::ui::icons::kWifi, "DONGLE", {251, 191, 36, 255}, {66, 32, 6, 220}, false, esp_sel);
        } else {
            draw_link_pill(240, 25, 96, perabots::ui::icons::kWifi, "ESP-NOW", perabots::ui::kMuted, perabots::ui::kCardHi, false, esp_sel);
        }

        if (is_wired && link.usb_error()) {
            draw_link_pill(344, 25, 96, perabots::ui::icons::kUsb, "USB ERR", {248, 113, 113, 255}, {69, 10, 10, 255}, false, usb_sel);
        } else if (is_wired && cam_live) {
            draw_link_pill(344, 25, 96, perabots::ui::icons::kUsb, "CAM USB", {74, 222, 128, 255}, {20, 83, 45, 220}, false, usb_sel);
        } else if (is_wired && link.connected()) {
            draw_link_pill(344, 25, 96, perabots::ui::icons::kUsb, "CAM USB", {251, 191, 36, 255}, {66, 32, 6, 220}, false, usb_sel);
        } else {
            draw_link_pill(344, 25, 96, perabots::ui::icons::kUsb, "CAM USB", perabots::ui::kMuted, perabots::ui::kCardHi, false, usb_sel);
        }

        // Link mode dropdown (replaces click-to-lock on the pills)
        perabots::ui::dropdown_header(theme, dd_link, {450, 24, 128, 28}, perabots::ui::icons::kBroadcast,
                                      kLinkShort[link_idx], 13.0f);

        char fps_buf[24];
        std::snprintf(fps_buf, sizeof(fps_buf), "%.1f FPS", link.fps());
        Rectangle fps_pill{592, 24, 74, 28};
        DrawRectangleRounded(fps_pill, 0.45f, 8, perabots::ui::kCardHi);
        DrawRectangleRoundedLinesEx(fps_pill, 0.45f, 8, 1.0f, perabots::ui::kBorder);
        const Vector2 fs = MeasureTextEx(theme.mono, fps_buf, 13.0f, 0.3f);
        perabots::ui::draw_text(theme.mono, fps_buf,
                                fps_pill.x + (fps_pill.width - fs.x) * 0.5f,
                                fps_pill.y + (fps_pill.height - fs.y) * 0.5f,
                                13.0f, {56, 189, 248, 255});

        Rectangle cam_rect{34, 64, 632, 424};
        DrawRectangleRec(cam_rect, perabots::ui::kWell);
        if (has_tex) {
            Rectangle src{0, 0, static_cast<float>(cam_tex.width), static_cast<float>(cam_tex.height)};
            DrawTexturePro(cam_tex, src, cam_rect, {0, 0}, 0.0f, WHITE);

            if (meta.obj_found && meta.bw > 0 && meta.bh > 0) {
                Color box_col = {56, 189, 248, 255};
                if (meta.stage.find("RED") != std::string::npos)         box_col = {239, 68, 68, 255};
                else if (meta.stage.find("GREEN") != std::string::npos)  box_col = {34, 197, 94, 255};
                else if (meta.stage.find("YELLOW") != std::string::npos) box_col = {234, 179, 8, 255};
                else if (meta.stage.find("BLUE") != std::string::npos)   box_col = {59, 130, 246, 255};

                Rectangle bb{
                    cam_rect.x + cam_rect.width  * (meta.bx / 1000.0f),
                    cam_rect.y + cam_rect.height * (meta.by / 1000.0f),
                    cam_rect.width  * (meta.bw / 1000.0f),
                    cam_rect.height * (meta.bh / 1000.0f)
                };
                DrawRectangleLinesEx(bb, 2.5f, box_col);
                char tag_txt[64];
                std::snprintf(tag_txt, sizeof(tag_txt), "%s ~%dcm", meta.stage.c_str(), meta.obj_dist_cm);
                const Vector2 ts = MeasureTextEx(theme.mono, tag_txt, 12.0f, 0.3f);
                const float ty = (bb.y > cam_rect.y + 24.0f) ? (bb.y - 22.0f) : (bb.y + 4.0f);
                DrawRectangleRounded({bb.x, ty, ts.x + 12.0f, 20.0f}, 0.25f, 6, ColorAlpha(box_col, 0.88f));
                perabots::ui::draw_text(theme.mono, tag_txt, bb.x + 6.0f, ty + 3.0f, 12.0f, WHITE);
            }

            const float fy = cam_rect.y + cam_rect.height * 0.50f;
            const float my = cam_rect.y + cam_rect.height * 0.68f;
            const float ny = cam_rect.y + cam_rect.height * 0.85f;
            DrawLineEx({cam_rect.x, fy}, {cam_rect.x + cam_rect.width, fy}, 1.0f, {250, 204, 21, 70});
            DrawLineEx({cam_rect.x, my}, {cam_rect.x + cam_rect.width, my}, 1.0f, {250, 204, 21, 90});
            DrawLineEx({cam_rect.x, ny}, {cam_rect.x + cam_rect.width, ny}, 1.2f, {250, 204, 21, 120});
            const Vector2 fp{cam_rect.x + cam_rect.width * (0.5f + meta.far_x  / 160.0f), fy};
            const Vector2 mp{cam_rect.x + cam_rect.width * (0.5f + meta.mid_x  / 160.0f), my};
            const Vector2 np{cam_rect.x + cam_rect.width * (0.5f + meta.near_x / 160.0f), ny};
            if (meta.near_f && meta.mid_f) DrawLineEx(np, mp, 2.5f, {250, 204, 21, 220});
            if (meta.mid_f  && meta.far_f) DrawLineEx(mp, fp, 2.5f, {250, 204, 21, 220});
            if (meta.far_f)  DrawCircleV(fp, 5.5f, {250, 204, 21, 235});
            if (meta.mid_f)  DrawCircleV(mp, 6.0f, {250, 204, 21, 235});
            if (meta.near_f) DrawCircleV(np, 6.5f, { 74, 222, 128, 245});
        } else {
            perabots::ui::draw_icon(theme, perabots::ui::icons::kCamera,
                                    cam_rect.x + cam_rect.width * 0.5f - 18.0f,
                                    cam_rect.y + cam_rect.height * 0.5f - 36.0f, 36.0f, {64, 70, 84, 255});
            const char *wait =
                link.usb_error() ? "USB Dongle error - unplug & replug ESP32U dongle (or swap cable)!" :
                (is_dongle && link.connected()) ? "ESP32U Dongle ready - waiting for ESP32-CAM wireless stream..." :
                (is_wired && link.connected())  ? "ESP32-CAM USB connected - waiting for frames..." :
                "No ESP32-CAM or Dongle plugged in (STM32 sensors work standalone!)";
            const Color wcol = link.usb_error() ? Color{248, 113, 113, 255} : perabots::ui::kMuted;
            const Vector2 ws = MeasureTextEx(theme.sans, wait, 15.0f, 0.3f);
            perabots::ui::draw_text(theme.sans, wait,
                                    cam_rect.x + (cam_rect.width - ws.x) * 0.5f,
                                    cam_rect.y + cam_rect.height * 0.5f + 8.0f, 15.0f, wcol);
        }
        DrawRectangleLinesEx(cam_rect, 1.2f, perabots::ui::kBorder);

        // Bottom row: Resolution + Flash dropdowns (open upward over the video) + WB calibrate
        perabots::ui::dropdown_header(theme, dd_res,   {34, 502, 202, 38}, perabots::ui::icons::kAperture, kResShort[res_idx]);
        perabots::ui::dropdown_header(theme, dd_flash, {249, 502, 202, 38}, perabots::ui::icons::kBolt, kFlashShort[flash_idx]);
        if (perabots::ui::draw_button(theme, {464, 502, 202, 38}, perabots::ui::icons::kPalette,
                                      "WB Cal [W]", perabots::ui::kSlate, perabots::ui::kSlateH)) {
            send_esp('W'); log_line("[STM32->ESP32] WB Calibrate");
        }

        // ===== Top-Right Card: STM32H743 8x VL53L0X ToF + QTR-8RC + Vision Summary =====
        perabots::ui::draw_card({700, 16, 464, 540});

        perabots::ui::draw_icon(theme, perabots::ui::icons::kChip, 718, 29, 20, {167, 139, 250, 255});
        perabots::ui::draw_text(theme.sans, "STM32H743 Live Sensors", 746, 28, 20, perabots::ui::kText);

        // Link 3: STM32H743 ST-Link USB / ESP-NOW Wireless pill
        const bool wireless_stm = !stm.connected && (cur_tof_live || cur_ir_live);
        if (stm.connected) {
            draw_link_pill(1036, 25, 110, perabots::ui::icons::kUsb, "ST-LINK", {74, 222, 128, 255}, {20, 83, 45, 220});
        } else if (wireless_stm) {
            draw_link_pill(1036, 25, 110, perabots::ui::icons::kWifi, "ESP-NOW", {56, 189, 248, 255}, {12, 74, 110, 220});
        } else {
            draw_link_pill(1036, 25, 110, perabots::ui::icons::kUsb, "ST-LINK", perabots::ui::kMuted, perabots::ui::kCardHi);
        }

        // 1) 8x VL53L0X ToF Distance Panel (2 columns x 4 rows — ST-Link OR Wireless ESP-NOW!)
        Rectangle tof_box{718, 64, 428, 200};
        DrawRectangleRounded(tof_box, 0.06f, 8, perabots::ui::kWell);
        DrawRectangleRoundedLinesEx(tof_box, 0.06f, 8, 1.0f, perabots::ui::kBorder);

        int online_cnt = 0;
        for (int i = 0; i < 8; ++i) if (cur_tof_mask & (1u << i)) online_cnt++;
        char tof_hdr[64];
        std::snprintf(tof_hdr, sizeof(tof_hdr), "8x VL53L0X ToF  (%d/8 online)", online_cnt);
        perabots::ui::draw_text(theme.sans, tof_hdr, 732, 74, 14.5f,
                                online_cnt > 0 ? Color{74, 222, 128, 255} : perabots::ui::kMuted);

        Rectangle scan_btn{1048, 71, 86, 22};
        const bool scan_hov = CheckCollisionPointRec(mpos, scan_btn);
        if (scan_hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            if (stm.connected) stm32.rescan_tof(); else link.send_command('T');
            log_line("[STM32] Rescanning 8x VL53L0X...");
        }
        DrawRectangleRounded(scan_btn, 0.45f, 6, scan_hov ? perabots::ui::kSlateH : perabots::ui::kCardHi);
        perabots::ui::draw_text(theme.mono, "Rescan", 1068, 76, 11.5f, perabots::ui::kText);

        static constexpr const char *kTofLabels[8] = {
            "T1 PB2", "T2 PE8", "T3 PE10", "T4 PE12",
            "T5 PE14", "T6 PB10", "T7 PB12", "T8 PB14"
        };
        for (int i = 0; i < 8; ++i) {
            const int col = i / 4;
            const int row = i % 4;
            const float x = 732.0f + col * 208.0f;
            const float y = 104.0f + row * 38.0f;
            const bool on = (cur_tof_mask & (1u << i)) != 0;
            const int mm  = cur_tof_mm[i];

            char val[24];
            if (!on) std::snprintf(val, sizeof(val), "OFF");
            else if (mm >= 2000) std::snprintf(val, sizeof(val), ">2.0m");
            else std::snprintf(val, sizeof(val), "%4d mm", mm);

            perabots::ui::draw_text(theme.mono, kTofLabels[i], x, y, 12.0f, on ? perabots::ui::kText : perabots::ui::kMuted);
            const Vector2 vs = MeasureTextEx(theme.mono, val, 12.0f, 0.3f);
            const Color vc = !on ? perabots::ui::kMuted :
                             (mm < 150 ? Color{239, 68, 68, 255} :
                             (mm < 350 ? Color{234, 179, 8, 255} : Color{74, 222, 128, 255}));
            perabots::ui::draw_text(theme.mono, val, x + 192.0f - vs.x, y, 12.0f, vc);

            Rectangle tr{x, y + 17.0f, 192.0f, 7.0f};
            DrawRectangleRounded(tr, 0.5f, 6, perabots::ui::kCardHi);
            if (on) {
                const float frac = std::clamp(mm / 1000.0f, 0.02f, 1.0f);
                DrawRectangleRounded({tr.x, tr.y, tr.width * frac, tr.height}, 0.5f, 6, vc);
            }
        }

        // 2) 8-Channel QTR-8RC Reflectance Meter + PE6 IR Toggle
        Rectangle ir_box{718, 276, 428, 134};
        DrawRectangleRounded(ir_box, 0.08f, 8, perabots::ui::kWell);
        DrawRectangleRoundedLinesEx(ir_box, 0.08f, 8, 1.0f, perabots::ui::kBorder);

        char ir_hdr[64];
        std::snprintf(ir_hdr, sizeof(ir_hdr), "QTR-8RC Line Array (%s)  pos=%+d",
                      cur_ir_live ? "LIVE" : "WAIT", cur_ir_pos);
        perabots::ui::draw_text(theme.sans, ir_hdr, 732, 286, 14.0f,
                                cur_ir_live ? Color{56, 189, 248, 255} : perabots::ui::kMuted);

        Rectangle ir_btn{1044, 283, 90, 22};
        const bool ir_hov = CheckCollisionPointRec(mpos, ir_btn);
        if (ir_hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            if (stm.connected) stm32.toggle_ir(); else link.send_command('I');
            log_line("[CMD] IR Toggle");
        }
        const Color ir_bg = cur_ir_on ? Color{22, 101, 52, 255} : perabots::ui::kSlate;
        DrawRectangleRounded(ir_btn, 0.45f, 6, ir_hov ? perabots::ui::kSlateH : ir_bg);
        const char *ir_lbl = cur_ir_on ? "IR: ON [I]" : "IR: OFF [I]";
        const Vector2 irs = MeasureTextEx(theme.mono, ir_lbl, 11.0f, 0.3f);
        perabots::ui::draw_text(theme.mono, ir_lbl,
                                ir_btn.x + (ir_btn.width - irs.x) * 0.5f,
                                ir_btn.y + (ir_btn.height - irs.y) * 0.5f, 11.0f, WHITE);

        for (int i = 0; i < 8; ++i) {
            const float bx = 736.0f + i * 50.0f;
            const float by = 316.0f;
            const float bw = 38.0f;
            const float bh = 52.0f;
            DrawRectangleRounded({bx, by, bw, bh}, 0.18f, 4, perabots::ui::kCardHi);
            const float frac = cur_ir_live ? std::clamp(cur_ir_vals[i] / 1000.0f, 0.0f, 1.0f) : 0.0f;
            if (frac > 0.02f) {
                const float fh = bh * frac;
                const Color bar_col = (frac > 0.55f) ? Color{56, 189, 248, 255} : Color{148, 163, 184, 220};
                DrawRectangleRounded({bx, by + bh - fh, bw, fh}, 0.18f, 4, bar_col);
            }
            char dlbl[16];
            std::snprintf(dlbl, sizeof(dlbl), "D%d", i + 1);
            perabots::ui::draw_text(theme.mono, dlbl, bx + 11.0f, by + bh + 3.0f, 11.0f, perabots::ui::kMuted);
        }
        const float dot_x = 755.0f + ((cur_ir_pos + 3500.0f) / 7000.0f) * (7.0f * 50.0f);
        DrawCircle(static_cast<int>(dot_x), 396, 5.0f, {250, 204, 21, 240});

        // 3) Compact ESP32 Vision Summary (Stage + Maze + RGB/HSV)
        perabots::ui::draw_stage_badge(theme, {718, 424, 428, 40}, meta.stage);
        Rectangle vsum{718, 474, 428, 66};
        DrawRectangleRounded(vsum, 0.12f, 8, perabots::ui::kCardHi);
        DrawRectangleRoundedLinesEx(vsum, 0.12f, 8, 1.0f, perabots::ui::kBorder);
        DrawRectangleRounded({730, 488, 36, 36}, 0.22f, 6, {meta.r, meta.g, meta.b, 255});
        char vs1[80], vs2[80];
        std::snprintf(vs1, sizeof(vs1), "RGB(%u,%u,%u)  Obj dX:%+d  ~%dcm",
                      meta.r, meta.g, meta.b, meta.obj_dx, meta.obj_dist_cm);
        std::snprintf(vs2, sizeof(vs2), "Maze: %s (err=%+d, ang=%+d)",
                      meta.path_state.c_str(), meta.line_err, meta.line_angle);
        perabots::ui::draw_text(theme.mono, vs1, 778, 488, 12.5f, perabots::ui::kText);
        perabots::ui::draw_text(theme.mono, vs2, 778, 510, 12.5f, {250, 204, 21, 255});

        } // !show_diag
        if (show_diag && !show_motor) monitor.draw(theme, {16, 16, 1148, 540});
        if (show_motor) {
            const bool st_link = stm.connected && stm.mot_valid;
            const double age = motor.sample_age();
            const char *src = st_link ? "telemetry: ST-Link" :
                              (age < 1.0 ? "telemetry: wireless via ESP32-CAM" : "no drive telemetry (connect ST-Link or the robot link)");
            motor.draw(theme, {16, 16, 1148, 540}, src, st_link || age < 1.0);
        }

        // ===== Bottom Full-Width Card: Searchable Interactive Console =====
        perabots::ui::draw_card({16, 570, 1148, 164});
        perabots::ui::draw_icon(theme, perabots::ui::icons::kTerminal, 32, 582, 16, {56, 189, 248, 255});
        perabots::ui::draw_text(theme.sans, "Command Console", 56, 581, 15.5f, perabots::ui::kText);
        perabots::ui::draw_text(theme.mono, "Press '/' to search | Tab to autocomplete | Enter to run | Esc to exit",
                                200, 583, 12.0f, perabots::ui::kMuted);

        // Searchable Command Input Bar
        Rectangle in_box{32, 606, 1116, 30};
        Rectangle out_box{32, 642, 1116, 82};
        // Clicks in the suggestion list keep focus; otherwise the list vanished on mouse-down
        // and its rows could never be clicked.
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) &&
            !(console_focused && !input_buf.empty() && CheckCollisionPointRec(mpos, out_box))) {
            console_focused = CheckCollisionPointRec(mpos, in_box);
        }
        DrawRectangleRounded(in_box, 0.2f, 6, perabots::ui::kWell);
        DrawRectangleRoundedLinesEx(in_box, 0.2f, 6, 1.4f,
                                    console_focused ? Color{56, 189, 248, 255} : perabots::ui::kBorder);

        std::string prompt = "> " + input_buf + (console_focused && (static_cast<int>(GetTime() * 2.0) % 2 == 0) ? "_" : "");
        perabots::ui::draw_text(theme.mono,
                                input_buf.empty() && !console_focused ? "> Type a command (tof, tof scan, qtr, ir off, wb, res 320...)" : prompt.c_str(),
                                42, 614, 13.0f,
                                (input_buf.empty() && !console_focused) ? perabots::ui::kMuted : perabots::ui::kText);

        // Console Log Area (or Live Searchable Command Suggestions when typing!)
        DrawRectangleRounded(out_box, 0.08f, 6, perabots::ui::kWell);
        DrawRectangleRoundedLinesEx(out_box, 0.08f, 6, 1.0f, perabots::ui::kBorder);

        if (console_focused && !input_buf.empty()) {
            float sy = 648.0f;
            int shown = 0;
            for (auto *m : matches) {
                if (shown >= 4) break;
                Rectangle row{38, sy, 1104, 18};
                const bool rh = CheckCollisionPointRec(mpos, row);
                if (rh) DrawRectangleRounded(row, 0.2f, 4, perabots::ui::kCardHi);
                if (rh && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                    execute_cmd(m->cmd, stm);
                    input_buf.clear();
                }
                perabots::ui::draw_text(theme.mono, m->cmd, 46, sy + 2, 12.5f, {56, 189, 248, 255});
                perabots::ui::draw_text(theme.sans, m->desc, 175, sy + 2, 12.5f, perabots::ui::kMuted);
                sy += 19.0f;
                shown++;
            }
            if (shown == 0) {
                perabots::ui::draw_text(theme.mono, "No matching command (try 'help')", 46, 652, 12.5f, perabots::ui::kMuted);
            }
        } else {
            float ly = 648.0f;
            int shown = 0;
            for (const auto &line : console_lines) {
                if (shown >= 4) break;
                const Color lc = (line.rfind("> ", 0) == 0) ? Color{56, 189, 248, 255} : perabots::ui::kMuted;
                perabots::ui::draw_text(theme.mono, line.c_str(), 44, ly, 12.5f, lc);
                ly += 19.0f;
                shown++;
            }
        }

        // Open dropdown lists last so they paint over everything else
        if (!show_diag && !show_motor) {
        if (const int pick = perabots::ui::dropdown_list(theme, dd_link, kLinkItems, 2, link_idx); pick >= 0) {
            link.set_mode(static_cast<perabots::LinkMode>(pick));
            log_line(std::string("[LINK] Mode -> ") + kLinkItems[pick]);
        }
        if (const int pick = perabots::ui::dropdown_list(theme, dd_res, kResItems, 3, res_idx); pick >= 0) {
            send_esp(static_cast<char>('1' + pick));
            pend_res = {pick, GetTime(), 1, '1'};
            log_line(std::string("[ESP32] Resolution -> ") + kResShort[pick]);
        }
        if (const int pick = perabots::ui::dropdown_list(theme, dd_flash, kFlashItems, 3, flash_idx); pick >= 0) {
            send_esp(static_cast<char>('4' + pick));
            pend_flash = {pick, GetTime(), 1, '4'};
            log_line(std::string("[ESP32] ") + kFlashShort[pick]);
        }
        }

        EndDrawing();
    }

    stm32.stop();
    link.stop();
    if (has_tex) UnloadTexture(cam_tex);
    theme.unload();
    CloseWindow();
    return 0;
}
