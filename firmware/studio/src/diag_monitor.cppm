module;

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <functional>
#include <raylib.h>
#include <string>
#include <sys/stat.h>
#include <vector>

export module perabots.diag_monitor;

import perabots.protocol;
import perabots.serial_link;
import perabots.ui;

// =============================================================================================
// Link monitor: watches the ESP32-CAM, the ESP32U dongle and Studio's own parser, logs one CSV
// row per second, and when the stream drops to 0 FPS records a "drop" event with the most likely
// cause (camera reboot / brownout, RF loss, sensor stall, USB fallback, dongle or USB stall ...).
// Logs: ~/perabots_logs/link_<stamp>.csv and drops_<stamp>.log
// =============================================================================================

namespace perabots::diagdetail {

inline std::string clock_str() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    char b[16];
    std::strftime(b, sizeof(b), "%H:%M:%S", &tm);
    return b;
}

inline std::string stamp_str() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    char b[32];
    std::strftime(b, sizeof(b), "%Y%m%d_%H%M%S", &tm);
    return b;
}

inline long d(uint32_t now, uint32_t before) { return static_cast<long>(now) - static_cast<long>(before); }

} // namespace perabots::diagdetail

export namespace perabots {

struct DropEvent {
    std::string when;
    double      dur_s = 0.0;
    std::string cause;
    bool        open = true;
};

class LinkMonitor {
public:
    ~LinkMonitor() {
        if (csv_) std::fclose(csv_);
        if (ev_) std::fclose(ev_);
    }

    std::string log_dir() const { return dir_; }

    void start_logs() {
        const char *home = std::getenv("HOME");
        dir_ = std::string(home ? home : "/tmp") + "/perabots_logs";
        ::mkdir(dir_.c_str(), 0755);
        const std::string st = diagdetail::stamp_str();
        csv_path_ = dir_ + "/link_" + st + ".csv";
        csv_ = std::fopen(csv_path_.c_str(), "w");
        ev_  = std::fopen((dir_ + "/drops_" + st + ".log").c_str(), "w");
        if (csv_) {
            std::fputs("time,fps,link,mode,streaming,host_frames,host_bytes,host_resync,host_badhdr,host_reconn,"
                       "last_frame_age_s,max_gap_s,"
                       "cam_up,cam_rst,cam_heap,cam_heapmin,cam_fs,cam_cap,cam_fbnull,cam_reinit,cam_camfail,"
                       "cam_cvus,cam_jpgus,cam_jpgb,cam_sendus,cam_out,cam_hold,cam_paired,cam_rssi,cam_linkage,"
                       "cam_fok,cam_ffail,cam_retry,cam_tmo,cam_streak,cam_pairs,cam_bcn,cam_cmds,"
                       "dg_age_s,dg_up,dg_paired,dg_rxage,dg_rssi,dg_rx,dg_chunks,dg_fok,dg_finc,dg_fbusy,dg_foreign,"
                       "dg_usbf,dg_usbb,dg_usbmax_us,dg_pairs,dg_bcn,dg_cmdok,dg_cmdfail,dg_telem,cam_bo,cam_txp\n", csv_);
            std::fflush(csv_);
        }
    }

    // Call once per UI frame. new_packet = a frame was taken from the link this UI frame.
    void update(const SerialLink &link, const MaturityMeta &meta, bool new_packet,
                const std::function<void(const std::string &)> &log) {
        const double now = GetTime();
        if (new_packet && meta.diag.valid) {
            cam_ = meta.diag;
            cam_fresh_time_ = now;
        }
        dongle_ = link.dongle_diag();
        host_   = link.host_diag();
        link_type_ = link.link_type();

        // FPS history (4 Hz, 60 s)
        if (now - t_hist_ >= 0.25) {
            t_hist_ = now;
            fps_hist_.push_back(link.fps());
            drop_hist_.push_back(drop_open_);
            while (fps_hist_.size() > 240) { fps_hist_.pop_front(); drop_hist_.pop_front(); }
        }

        // Per-second rates + CSV row
        if (now - t_sec_ >= 1.0) {
            t_sec_ = now;
            rate_chunks_  = diagdetail::d(dongle_.chunks, prev_dongle_.chunks);
            rate_finc_    = diagdetail::d(dongle_.frames_incomplete, prev_dongle_.frames_incomplete);
            rate_retry_   = diagdetail::d(cam_.chunk_retries, prev_cam_.chunk_retries);
            rate_ffail_   = diagdetail::d(cam_.frames_fail, prev_cam_.frames_fail);
            rate_fbnull_  = diagdetail::d(cam_.fb_null, prev_cam_.fb_null);
            rate_bytes_   = static_cast<long>(host_.bytes_rx - prev_host_.bytes_rx);
            prev_dongle_ = dongle_;
            prev_cam_    = cam_;
            prev_host_   = host_;
            write_csv(link);
        }

        // ---- Drop detection -------------------------------------------------------------
        const bool had_stream = host_.frames > 0;
        const bool silent = link.connected() && had_stream && host_.last_frame_age_s > 1.2;
        if (!drop_open_ && silent) {
            drop_open_ = true;
            drop_start_ = now - host_.last_frame_age_s;
            pre_cam_ = cam_;
            pre_dongle_ = dongle_;
            pre_host_ = host_;
            interim_logged_ = false;
            events_.push_front({diagdetail::clock_str(), 0.0, "in progress...", true});
            if (events_.size() > 50) events_.pop_back();
            char b[200];
            std::snprintf(b, sizeof(b), "[DROP] 0 FPS at %s | link=%s cam_rssi=%d dongle_rssi=%d dongle_rxage=%ums",
                          events_.front().when.c_str(), link_name(), cam_.rssi, dongle_.rssi, dongle_.rx_age_ms);
            log(b);
        }
        if (drop_open_) {
            events_.front().dur_s = now - drop_start_;
            // Long outage: give a live verdict from what is still observable (dongle + host)
            if (!interim_logged_ && now - drop_start_ > 8.0) {
                interim_logged_ = true;
                const std::string c = classify(false);
                events_.front().cause = "(ongoing) " + c;
                log("[DROP] still down after 8 s: " + c);
            }
            // Recovered: a fresh frame with fresh camera diagnostics
            if (!silent && host_.last_frame_age_s < 0.5) {
                drop_open_ = false;
                DropEvent &e = events_.front();
                e.open = false;
                e.dur_s = now - drop_start_;
                e.cause = classify(cam_.valid && cam_fresh_time_ >= now - 0.5);
                char b[480];
                std::snprintf(b, sizeof(b), "[DROP] recovered after %.1f s -> %s", e.dur_s, e.cause.c_str());
                log(b);
                if (ev_) {
                    std::fprintf(ev_, "%s  %.1fs  %s\n", e.when.c_str(), e.dur_s, e.cause.c_str());
                    std::fflush(ev_);
                }
            }
        }
    }

    // ---- Overlay -------------------------------------------------------------------------
    void draw(const ui::Theme &th, Rectangle r) const {
        DrawRectangleRounded(r, 0.02f, 8, ColorAlpha(ui::kBg, 0.97f));
        DrawRectangleRoundedLinesEx(r, 0.02f, 8, 1.4f, {56, 189, 248, 200});
        ui::draw_text(th.sans, "Link Diagnostics", r.x + 18, r.y + 12, 19, ui::kText);
        const std::string sub = "[D] close   |   log: " + csv_path_;
        ui::draw_text(th.mono, sub.c_str(), r.x + 190, r.y + 16, 11.5f, ui::kMuted);

        // FPS sparkline (60 s), drop periods shaded red
        const Rectangle g{r.x + 18, r.y + 42, r.width - 36, 78};
        DrawRectangleRounded(g, 0.08f, 6, ui::kWell);
        float vmax = 20.0f;
        for (float v : fps_hist_) vmax = std::max(vmax, v);
        const size_t n = fps_hist_.size();
        const float dx = g.width / 239.0f;
        for (size_t i = 0; i < n; ++i) {
            const float x = g.x + g.width - static_cast<float>(n - 1 - i) * dx;
            if (drop_hist_[i]) DrawRectangle(static_cast<int>(x - dx), static_cast<int>(g.y), static_cast<int>(dx + 1), static_cast<int>(g.height), {127, 29, 29, 140});
        }
        for (size_t i = 1; i < n; ++i) {
            const float x0 = g.x + g.width - static_cast<float>(n - i) * dx;
            const float x1 = x0 + dx;
            const float y0 = g.y + g.height - 4 - (fps_hist_[i - 1] / vmax) * (g.height - 10);
            const float y1 = g.y + g.height - 4 - (fps_hist_[i] / vmax) * (g.height - 10);
            DrawLineEx({x0, y0}, {x1, y1}, 1.8f, {56, 189, 248, 255});
        }
        char lb[64];
        std::snprintf(lb, sizeof(lb), "FPS (60 s)  max %.0f", static_cast<double>(vmax));
        ui::draw_text(th.mono, lb, g.x + 8, g.y + 5, 11.5f, ui::kMuted);

        // Four columns of key/value rows
        const float top = g.y + g.height + 12;
        const float cw = (r.width - 36) / 4.0f;
        float y = 0;
        auto col = [&](int c, const char *title) {
            y = top;
            ui::draw_text(th.sans, title, r.x + 18 + cw * c, y, 14.5f, {56, 189, 248, 255});
            y += 22;
        };
        auto row = [&](int c, const char *k, const std::string &v, Color vc = ui::kText) {
            const float x = r.x + 18 + cw * c;
            ui::draw_text(th.mono, k, x, y, 12.0f, ui::kMuted);
            ui::draw_text(th.mono, v.c_str(), x + 118, y, 12.0f, vc);
            y += 16.5f;
        };
        auto num = [](long v) { return std::to_string(v); };
        const Color kGood{74, 222, 128, 255}, kWarn{251, 191, 36, 255}, kBad{248, 113, 113, 255};
        auto rssi_col = [&](int rssi) { return rssi == 0 ? ui::kMuted : (rssi > -70 ? kGood : (rssi > -82 ? kWarn : kBad)); };

        const bool camv = cam_.valid;
        col(0, "ESP32-CAM");
        if (!camv) {
            row(0, "status", "no diag yet (flash new fw)", ui::kMuted);
        } else {
            row(0, "uptime", num(cam_.up_s) + " s");
            row(0, "reset reason", cam_.reset_reason, cam_.reset_reason == "BROWNOUT" ? kBad :
                                   (cam_.reset_reason == "POWERON" || cam_.reset_reason == "EXT" || cam_.reset_reason == "SW") ? kGood : kWarn);
            row(0, "output", cam_.out + (cam_.usb_hold ? " (USB hold)" : ""));
            row(0, "free heap", num(cam_.heap / 1024) + " KB (min " + num(cam_.heap_min / 1024) + ")",
                cam_.heap_min < 40000 ? kWarn : ui::kText);
            row(0, "captured", num(cam_.captured));
            row(0, "sent (seq)", num(cam_.frame_seq));
            row(0, "fb NULL", num(cam_.fb_null) + "  (+" + num(rate_fbnull_) + "/s)", rate_fbnull_ > 0 ? kWarn : ui::kText);
            row(0, "cam re-init", num(cam_.cam_reinit) + "  fail " + num(cam_.cam_fail), cam_.cam_fail ? kBad : ui::kText);
            row(0, "CV / JPEG", num(cam_.cv_us / 1000) + " / " + num(cam_.jpg_us / 1000) + " ms");
            row(0, "JPEG size", num(cam_.jpg_bytes / 1024) + "." + num((cam_.jpg_bytes % 1024) / 103) + " KB");
            row(0, "send time", num(cam_.send_us / 1000) + " ms", cam_.send_us > 120000 ? kWarn : ui::kText);
            row(0, "brownouts", num(cam_.brownouts) + "  TX " + num(cam_.tx_power_qdbm / 4) + " dBm",
                cam_.brownouts ? kBad : ui::kText);
            row(0, "STM32 telem", (cam_.ir_age_ms < 1000 ? std::string("live") : std::string("none")),
                cam_.ir_age_ms < 1000 ? kGood : ui::kMuted);
        }

        col(1, "ESP-NOW (camera side)");
        if (camv) {
            row(1, "paired", cam_.paired ? "yes" : "no", cam_.paired ? kGood : kWarn);
            row(1, "RSSI", cam_.rssi ? num(cam_.rssi) + " dBm" : "-", rssi_col(cam_.rssi));
            row(1, "link age", num(cam_.link_age_ms) + " ms", cam_.link_age_ms > 1500 ? kWarn : ui::kText);
            row(1, "frames ok", num(cam_.frames_ok));
            row(1, "frames FAILED", num(cam_.frames_fail) + "  (+" + num(rate_ffail_) + "/s)", rate_ffail_ > 0 ? kBad : ui::kText);
            row(1, "chunk retries", num(cam_.chunk_retries) + "  (+" + num(rate_retry_) + "/s)", rate_retry_ > 20 ? kWarn : ui::kText);
            row(1, "ACK timeouts", num(cam_.chunk_timeouts), cam_.chunk_timeouts ? kWarn : ui::kText);
            row(1, "fail streak", num(cam_.fail_streak), cam_.fail_streak ? kWarn : ui::kText);
            row(1, "re-pairs", num(cam_.pair_events));
            row(1, "beacons heard", num(cam_.beacons_rx));
            row(1, "cmds heard", num(cam_.cmds_rx));
        }

        col(2, "ESP32U Dongle");
        if (!dongle_.valid) {
            row(2, "status", link_type_ == LinkType::WiredCam ? "n/a (wired mode)" : "no @D status yet", ui::kMuted);
        } else {
            const bool stale = host_.dongle_diag_age_s > 2.5;
            row(2, "status age", std::to_string(static_cast<int>(host_.dongle_diag_age_s * 1000)) + " ms", stale ? kBad : kGood);
            row(2, "uptime", num(dongle_.up_s) + " s");
            row(2, "paired", dongle_.paired ? "yes" : "no", dongle_.paired ? kGood : kWarn);
            row(2, "RSSI", dongle_.rssi ? num(dongle_.rssi) + " dBm" : "-", rssi_col(dongle_.rssi));
            row(2, "cam rx age", num(dongle_.rx_age_ms) + " ms", dongle_.rx_age_ms > 1000 ? kBad : ui::kText);
            row(2, "chunks", num(dongle_.chunks) + "  (" + num(rate_chunks_) + "/s)");
            row(2, "frames ok", num(dongle_.frames_ok));
            row(2, "incomplete", num(dongle_.frames_incomplete) + "  (+" + num(rate_finc_) + "/s)", rate_finc_ > 0 ? kWarn : ui::kText);
            row(2, "busy drops", num(dongle_.frames_busy));
            row(2, "USB frames", num(dongle_.usb_frames));
            row(2, "USB write max", num(dongle_.usb_write_max_us / 1000) + " ms");
            row(2, "re-pairs/bcn", num(dongle_.pairs) + " / " + num(dongle_.beacons));
            row(2, "cmds ok/LOST", num(dongle_.cmd_ok) + " / " + num(dongle_.cmd_fail), dongle_.cmd_fail ? kWarn : ui::kText);
            row(2, "telemetry rx", num(dongle_.telem));
        }

        col(3, "Studio (Mac)");
        row(3, "link", link_name());
        row(3, "frames", std::to_string(host_.frames));
        row(3, "bytes/s", num(rate_bytes_));
        row(3, "last frame", std::to_string(static_cast<int>(std::min(host_.last_frame_age_s, 999.0) * 1000)) + " ms",
            host_.last_frame_age_s > 1.0 ? kBad : kGood);
        row(3, "max gap (1s)", std::to_string(static_cast<int>(host_.max_gap_s * 1000)) + " ms",
            host_.max_gap_s > 0.5 ? kWarn : ui::kText);
        row(3, "resync bytes", std::to_string(host_.resync_bytes));
        row(3, "bad headers", std::to_string(host_.bad_headers), host_.bad_headers ? kWarn : ui::kText);
        row(3, "port opens", std::to_string(host_.reconnects));
        row(3, "drops", std::to_string(events_.size()), events_.empty() ? kGood : kWarn);

        // Drop events
        const float ey = r.y + r.height - 104;
        DrawLineEx({r.x + 18, ey - 8}, {r.x + r.width - 18, ey - 8}, 1.0f, ui::kBorder);
        ui::draw_text(th.sans, "0-FPS drops (newest first)", r.x + 18, ey, 14.5f, {56, 189, 248, 255});
        float yy = ey + 22;
        int shown = 0;
        for (const auto &e : events_) {
            if (shown++ >= 4) break;
            char b[400];
            std::snprintf(b, sizeof(b), "%s  %5.1fs  %s", e.when.c_str(), e.dur_s, e.cause.c_str());
            ui::draw_text(th.mono, b, r.x + 18, yy, 12.0f, e.open ? kBad : ui::kText);
            yy += 17;
        }
        if (events_.empty()) ui::draw_text(th.mono, "none yet", r.x + 18, yy, 12.0f, ui::kMuted);
    }

private:
    const char *link_name() const {
        return link_type_ == LinkType::Dongle ? "ESP-NOW dongle" :
               link_type_ == LinkType::WiredCam ? "CAM USB" : "none";
    }

    // Most likely cause of the drop, from counter deltas across it.
    std::string classify(bool have_post_cam) const {
        using diagdetail::d;
        char b[400];
        const bool dongle_link = (link_type_ == LinkType::Dongle);

        if (have_post_cam && pre_cam_.valid) {
            if (cam_.up_s + 2 < pre_cam_.up_s || cam_.captured < pre_cam_.captured) {
                const std::string &rr = cam_.reset_reason;
                std::snprintf(b, sizeof(b), "ESP32-CAM REBOOTED (reset=%s)%s", rr.c_str(),
                              rr == "BROWNOUT" ? " - supply sagged: battery/5V regulator can't hold Wi-Fi TX peaks" :
                              (rr == "PANIC" || rr.find("WDT") != std::string::npos) ? " - firmware crash/watchdog" : "");
                return b;
            }
            if (d(cam_.cam_reinit, pre_cam_.cam_reinit) > 0 || d(cam_.fb_null, pre_cam_.fb_null) > 5) {
                std::snprintf(b, sizeof(b), "Camera sensor stall: fb NULL +%ld, re-init +%ld (OV3660 DMA/XCLK, power noise)",
                              d(cam_.fb_null, pre_cam_.fb_null), d(cam_.cam_reinit, pre_cam_.cam_reinit));
                return b;
            }
        }

        if (dongle_link) {
            if (host_.dongle_diag_age_s > 3.0)
                return "Dongle silent on USB (no @D status): dongle reset / USB cable / macOS driver";
            if (dongle_.valid && pre_dongle_.valid && dongle_.up_s + 2 < pre_dongle_.up_s)
                return "Dongle REBOOTED (USB power / cable)";
            const long chunks = d(dongle_.chunks, pre_dongle_.chunks);
            const long fok    = d(dongle_.frames_ok, pre_dongle_.frames_ok);
            const long finc   = d(dongle_.frames_incomplete, pre_dongle_.frames_incomplete);
            const long usbf   = d(dongle_.usb_frames, pre_dongle_.usb_frames);
            if (chunks < 8) { // A handful of stray chunks is still "nothing usable on air"
                if (have_post_cam && cam_.out == "USB")
                    return "Camera switched to USB output (ESP-NOW unpaired / failing) - nothing sent over the air";
                if (have_post_cam && d(cam_.frames_fail, pre_cam_.frames_fail) > 0) {
                    std::snprintf(b, sizeof(b), "RF link lost: camera sends got no ACK (frames failed +%ld, cam RSSI %d dBm, dongle RSSI %d dBm) - range/antenna/interference",
                                  d(cam_.frames_fail, pre_cam_.frames_fail), cam_.rssi, dongle_.rssi);
                    return b;
                }
                if (have_post_cam && d(cam_.pair_events, pre_cam_.pair_events) > 0)
                    return "Link re-paired during the gap (camera or dongle lost pairing)";
                std::snprintf(b, sizeof(b), "No radio packets reached the dongle (dongle RSSI %d dBm): camera stopped or RF lost%s",
                              dongle_.rssi, have_post_cam ? "" : " - camera status unknown until it recovers");
                return b;
            }
            if (fok == 0 && finc > 0) {
                std::snprintf(b, sizeof(b), "RF packet loss: %ld chunks but every frame incomplete (+%ld), RSSI %d dBm",
                              chunks, finc, dongle_.rssi);
                return b;
            }
            if (fok > 0 && usbf == 0) return "Dongle reassembled frames but its USB write stalled";
            if (usbf > 0) {
                std::snprintf(b, sizeof(b), "Frames reached the Mac but Studio could not parse them (resync +%llu B, bad headers +%llu)",
                              static_cast<unsigned long long>(host_.resync_bytes - pre_host_.resync_bytes),
                              static_cast<unsigned long long>(host_.bad_headers - pre_host_.bad_headers));
                return b;
            }
        } else {
            const uint64_t bytes = host_.bytes_rx - pre_host_.bytes_rx;
            if (have_post_cam && cam_.out == "ESPNOW")
                return "Camera was sending over ESP-NOW instead of USB (USB hold lapsed)";
            if (bytes < 64) return "No bytes on CAM USB: camera stopped/reset or USB cable";
            std::snprintf(b, sizeof(b), "Bytes arrived (%llu) but no complete frames: corrupt stream / baud",
                          static_cast<unsigned long long>(bytes));
            return b;
        }
        return "Unknown (see CSV log around this time)";
    }

    void write_csv(const SerialLink &link) {
        if (!csv_) return;
        std::fprintf(csv_,
            "%s,%.2f,%s,%d,%d,%llu,%llu,%llu,%llu,%llu,%.3f,%.3f,"
            "%u,%s,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%s,%d,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,"
            "%.2f,%u,%d,%u,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d\n",
            diagdetail::clock_str().c_str(), static_cast<double>(link.fps()), link_name(),
            static_cast<int>(link.mode()), link.streaming() ? 1 : 0,
            static_cast<unsigned long long>(host_.frames), static_cast<unsigned long long>(host_.bytes_rx),
            static_cast<unsigned long long>(host_.resync_bytes), static_cast<unsigned long long>(host_.bad_headers),
            static_cast<unsigned long long>(host_.reconnects), std::min(host_.last_frame_age_s, 9999.0), host_.max_gap_s,
            cam_.up_s, cam_.reset_reason.empty() ? "-" : cam_.reset_reason.c_str(), cam_.heap, cam_.heap_min,
            cam_.frame_seq, cam_.captured, cam_.fb_null, cam_.cam_reinit, cam_.cam_fail,
            cam_.cv_us, cam_.jpg_us, cam_.jpg_bytes, cam_.send_us, cam_.out.empty() ? "-" : cam_.out.c_str(),
            cam_.usb_hold ? 1 : 0, cam_.paired ? 1 : 0, cam_.rssi, cam_.link_age_ms,
            cam_.frames_ok, cam_.frames_fail, cam_.chunk_retries, cam_.chunk_timeouts, cam_.fail_streak,
            cam_.pair_events, cam_.beacons_rx, cam_.cmds_rx,
            std::min(host_.dongle_diag_age_s, 9999.0), dongle_.up_s, dongle_.paired ? 1 : 0, dongle_.rx_age_ms,
            dongle_.rssi, dongle_.rx, dongle_.chunks, dongle_.frames_ok, dongle_.frames_incomplete,
            dongle_.frames_busy, dongle_.foreign, dongle_.usb_frames, dongle_.usb_bytes,
            dongle_.usb_write_max_us, dongle_.pairs, dongle_.beacons,
            dongle_.cmd_ok, dongle_.cmd_fail, dongle_.telem, cam_.brownouts, cam_.tx_power_qdbm);
        std::fflush(csv_);
    }

    std::string dir_, csv_path_;
    std::FILE *csv_ = nullptr;
    std::FILE *ev_  = nullptr;

    CamDiag    cam_{}, pre_cam_{}, prev_cam_{};
    DongleDiag dongle_{}, pre_dongle_{}, prev_dongle_{};
    HostDiag   host_{}, pre_host_{}, prev_host_{};
    LinkType   link_type_ = LinkType::None;
    double     cam_fresh_time_ = -1.0;

    std::deque<float> fps_hist_;
    std::deque<bool>  drop_hist_;
    double t_hist_ = 0.0, t_sec_ = 0.0;
    long rate_chunks_ = 0, rate_finc_ = 0, rate_retry_ = 0, rate_ffail_ = 0, rate_fbnull_ = 0, rate_bytes_ = 0;

    bool   drop_open_ = false;
    bool   interim_logged_ = false;
    double drop_start_ = 0.0;
    std::deque<DropEvent> events_;
};

} // namespace perabots
