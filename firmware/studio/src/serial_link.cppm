module;

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <fcntl.h>
#include <glob.h>
#include <mutex>
#include <cerrno>
#include <cstdio>
#include <optional>
#include <queue>
#include <string>
#include <string_view>
#include <sys/event.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

#ifdef __APPLE__
#include <IOKit/serial/ioss.h>
#endif

export module perabots.serial_link;

import perabots.protocol;

namespace perabots::detail {

std::string json_get_string(const std::string &s, const char *key) {
    const std::string pat = std::string("\"") + key + "\":\"";
    auto p = s.find(pat);
    if (p == std::string::npos) return {};
    p += pat.size();
    auto e = s.find('"', p);
    if (e == std::string::npos) return {};
    return s.substr(p, e - p);
}

double json_get_number(const std::string &s, const char *key, double def = 0.0) {
    const std::string pat = std::string("\"") + key + "\":";
    auto p = s.find(pat);
    if (p == std::string::npos) return def;
    p += pat.size();
    try {
        return std::stod(s.substr(p));
    } catch (...) {
        return def;
    }
}

bool json_get_bool(const std::string &s, const char *key) {
    const std::string pat = std::string("\"") + key + "\":true";
    return s.find(pat) != std::string::npos;
}

} // namespace perabots::detail

export namespace perabots {

enum class LinkType : int { None = 0, Dongle = 1, WiredCam = 2 };
// Link is chosen ONLY by the user (Studio's Link dropdown). Default = ESP-NOW wireless.
// No auto-detection, baud probing or failover between links.
enum class LinkMode : int { EspNow = 0, WiredCam = 1 };

class SerialLink {
public:
    explicit SerialLink(std::string port_hint = "/dev/cu.usbserial-110", int baud = 460800)
        : port_hint_(std::move(port_hint)) { (void)baud; }

    ~SerialLink() { stop(); }

    void start() {
        thread_ = std::jthread([this](std::stop_token st) { worker(st); });
    }

    void stop() {
        if (thread_.joinable()) {
            thread_.request_stop();
            thread_.join();
        }
    }

    void set_mode(LinkMode m) {
        if (mode_.exchange(static_cast<int>(m), std::memory_order_relaxed) != static_cast<int>(m)) {
            reconnect_req_.store(true, std::memory_order_relaxed);
        }
    }
    LinkMode mode() const { return static_cast<LinkMode>(mode_.load(std::memory_order_relaxed)); }

    void send_command(char cmd) {
        std::scoped_lock lk(mtx_);
        cmd_queue_.push(cmd);
    }

    // Whole line, queued atomically (e.g. "!MOT,w\n": relayed by the camera to the STM32)
    void send_text(const std::string &s) {
        std::scoped_lock lk(mtx_);
        for (char c : s) cmd_queue_.push(c);
    }

    std::vector<MotorSample> take_motor_samples() {
        std::scoped_lock lk(mtx_);
        std::vector<MotorSample> v;
        v.swap(motor_q_);
        return v;
    }

    std::optional<CameraPacket> take_latest_if_newer(uint64_t last_seq) {
        std::scoped_lock lk(mtx_);
        if (latest_.seq == 0 || latest_.seq == last_seq) return std::nullopt;
        return latest_;
    }

    float fps() const { return fps_.load(std::memory_order_relaxed); }
    bool connected() const { return connected_.load(std::memory_order_relaxed); }
    bool streaming() const { return streaming_.load(std::memory_order_relaxed); }
    bool usb_error() const { return usb_error_.load(std::memory_order_relaxed); }
    LinkType link_type() const { return static_cast<LinkType>(link_type_.load(std::memory_order_relaxed)); }

    DongleDiag dongle_diag() const {
        std::scoped_lock lk(mtx_);
        return dongle_;
    }

    Telemetry telemetry() const {
        std::scoped_lock lk(mtx_);
        Telemetry t = telem_;
        if (t.valid) t.age_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - telem_time_).count();
        return t;
    }

    HostDiag host_diag() const {
        std::scoped_lock lk(mtx_);
        HostDiag h = host_;
        const auto now = std::chrono::steady_clock::now();
        h.last_frame_age_s  = host_has_frame_ ? std::chrono::duration<double>(now - host_last_frame_).count() : 1e9;
        h.dongle_diag_age_s = dongle_.valid ? std::chrono::duration<double>(now - dongle_time_).count() : 1e9;
        return h;
    }

    std::string status_text() const {
        std::scoped_lock lk(mtx_);
        return status_;
    }

private:
    // macOS names: CP2102 dongle -> cu.SLAB_USBtoUART* or cu.usbserial-<USB serial no.> ("0001");
    // CH340 cam (ESP32-CAM-MB) -> cu.wchusbserial* or cu.usbserial-<USB location id> (e.g. 10, 110,
    // 1420 — depends on which socket/hub it is in). Location ids never start with '0'.
    static bool is_wired_cam_port(const std::string &p) {
        if (p.find("wchusbserial") != std::string::npos) return true;
        static constexpr std::string_view kPfx = "usbserial-";
        const auto at = p.find(kPfx);
        if (at == std::string::npos) return false;
        const std::string_view id = std::string_view(p).substr(at + kPfx.size());
        if (id.empty() || id.front() < '1' || id.front() > '9') return false;
        return std::all_of(id.begin(), id.end(), [](char c) { return c >= '0' && c <= '9'; });
    }

    static std::vector<std::string> resolve_ports(const std::string &hint) {
        std::vector<std::string> ports;
        auto add_unique = [&](const std::string &p) {
            if (p.empty()) return;
            if (std::find(ports.begin(), ports.end(), p) == ports.end()) ports.push_back(p);
        };
        // Support CP2102 dongle, CH340/WCH cam, FTDI, and native USB CDC adapters on macOS
        static constexpr const char *kPatterns[] = {
            "/dev/cu.SLAB_USBtoUART*",
            "/dev/cu.usbserial-*",
            "/dev/cu.wchusbserial*",
            "/dev/cu.usbmodem*",
        };
        // An explicit port (CLI argument) comes first: e.g. the SIL simulator's virtual dongle
        if (!hint.empty() && ::access(hint.c_str(), F_OK) == 0) add_unique(hint);
        for (const char *pat : kPatterns) {
            glob_t g{};
            if (glob(pat, 0, nullptr, &g) == 0) {
                for (size_t i = 0; i < g.gl_pathc; ++i) add_unique(g.gl_pathv[i]);
            }
            globfree(&g);
        }
        // Prefer ESP32U wireless dongle ports ahead of wired CH340 cam ports when both are plugged in
        std::stable_sort(ports.begin(), ports.end(), [](const std::string &a, const std::string &b) {
            return !is_wired_cam_port(a) && is_wired_cam_port(b);
        });
        return ports;
    }

    // Kernel event-driven wait on /dev via macOS kqueue (0.0% CPU while idle, <1ms wakeup on USB plug-in!)
    static void wait_for_dev_change(std::stop_token st) {
        int dev_fd = ::open("/dev", O_RDONLY | O_EVTONLY);
        int kq = kqueue();
        if (dev_fd < 0 || kq < 0) {
            if (dev_fd >= 0) ::close(dev_fd);
            if (kq >= 0) ::close(kq);
            std::this_thread::sleep_for(std::chrono::milliseconds(400));
            return;
        }
        struct kevent ev{};
        EV_SET(&ev, dev_fd, EVFILT_VNODE, EV_ADD | EV_CLEAR, NOTE_WRITE | NOTE_EXTEND, 0, nullptr);
        kevent(kq, &ev, 1, nullptr, 0, nullptr);

        // Wait in 250ms slices solely to check stop_token cleanly on app exit (0% CPU)
        while (!st.stop_requested()) {
            struct kevent out{};
            timespec ts{0, 250000000}; // 250 ms
            int n = kevent(kq, nullptr, 0, &out, 1, &ts);
            if (n > 0) {
                // Give macOS USB driver ~150 ms to finish creating the tty node
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
                break;
            }
        }
        ::close(kq);
        ::close(dev_fd);
    }

    static int open_port(const std::string &port, int baud) {
        int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) return -1;

        termios attrs{};
        if (tcgetattr(fd, &attrs) != 0) {
            ::close(fd);
            return -1;
        }
        cfmakeraw(&attrs);
        attrs.c_cflag |= (CREAD | CLOCAL);
        if (tcsetattr(fd, TCSANOW, &attrs) != 0) {
            ::close(fd);
            return -2;
        }

#ifdef __APPLE__
        speed_t speed = static_cast<speed_t>(baud);
        if (ioctl(fd, IOSSIOSPEED, &speed) != 0 && port.rfind("/dev/cu.", 0) == 0) {
            ::close(fd); // Real USB serial adapter refusing the baud = stuck driver
            return -2;
        } // Pseudo-terminals (SIL simulator) have no baud rate: fine
#endif

        // Release DTR and RTS together (one ioctl): the board keeps running. No reset pulse on
        // open any more: every reconnect used to reboot the dongle (dropping the ESP-NOW pairing)
        // or the camera, so a brief USB hiccup became a multi-second freeze.
        int lines = TIOCM_DTR | TIOCM_RTS;
        ioctl(fd, TIOCMBIC, &lines);
        return fd;
    }

    static MaturityMeta parse_meta_json(const std::string &j) {
        MaturityMeta m;
        m.ms         = static_cast<uint64_t>(detail::json_get_number(j, "ms"));
        m.width      = static_cast<int>(detail::json_get_number(j, "w"));
        m.height     = static_cast<int>(detail::json_get_number(j, "h"));
        m.r          = static_cast<uint8_t>(detail::json_get_number(j, "r"));
        m.g          = static_cast<uint8_t>(detail::json_get_number(j, "g"));
        m.b          = static_cast<uint8_t>(detail::json_get_number(j, "b"));
        m.hue        = static_cast<float>(detail::json_get_number(j, "hue"));
        m.sat        = static_cast<float>(detail::json_get_number(j, "sat"));
        m.val        = static_cast<float>(detail::json_get_number(j, "val"));
        m.pct_green   = static_cast<float>(detail::json_get_number(j, "pg"));
        m.pct_yellow  = static_cast<float>(detail::json_get_number(j, "py"));
        m.pct_red     = static_cast<float>(detail::json_get_number(j, "pr"));
        m.pct_blue    = static_cast<float>(detail::json_get_number(j, "pd"));
        m.obj_found   = detail::json_get_bool(j, "of");
        m.bx          = static_cast<int>(detail::json_get_number(j, "bx"));
        m.by          = static_cast<int>(detail::json_get_number(j, "by"));
        m.bw          = static_cast<int>(detail::json_get_number(j, "bw"));
        m.bh          = static_cast<int>(detail::json_get_number(j, "bh"));
        m.obj_dx      = static_cast<int>(detail::json_get_number(j, "odx"));
        m.obj_dist_cm = static_cast<int>(detail::json_get_number(j, "dist"));
        m.far_f       = detail::json_get_bool(j, "ff");
        m.mid_f       = detail::json_get_bool(j, "mf");
        m.near_f      = detail::json_get_bool(j, "nf");
        m.far_x       = static_cast<int>(detail::json_get_number(j, "fx"));
        m.mid_x       = static_cast<int>(detail::json_get_number(j, "mx"));
        m.near_x      = static_cast<int>(detail::json_get_number(j, "nx"));
        m.line_err    = static_cast<int>(detail::json_get_number(j, "lerr"));
        m.line_angle  = static_cast<int>(detail::json_get_number(j, "lang"));
        m.path_state  = detail::json_get_string(j, "pstate");
        if (m.path_state.empty()) m.path_state = "STRAIGHT";
        m.ir_live     = detail::json_get_bool(j, "irlive");
        m.ir_on       = static_cast<int>(detail::json_get_number(j, "iron", 1.0)) != 0;
        m.ir_pos      = static_cast<int>(detail::json_get_number(j, "irpos"));
        {
            const std::string irs = detail::json_get_string(j, "ir");
            if (!irs.empty()) {
                size_t p = 0;
                for (int i = 0; i < 8 && p < irs.size(); ++i) {
                    size_t c = irs.find(',', p);
                    try {
                        m.ir_vals[i] = std::stoi(irs.substr(p, c == std::string::npos ? c : c - p));
                    } catch (...) {}
                    if (c == std::string::npos) break;
                    p = c + 1;
                }
            }
        }
        m.tof_live    = detail::json_get_bool(j, "toflive");
        m.tof_mask    = static_cast<uint8_t>(detail::json_get_number(j, "tofmask"));
        {
            const std::string tofs = detail::json_get_string(j, "tof");
            if (!tofs.empty()) {
                size_t p = 0;
                for (int i = 0; i < 8 && p < tofs.size(); ++i) {
                    size_t c = tofs.find(',', p);
                    try {
                        m.tof_mm[i] = std::stoi(tofs.substr(p, c == std::string::npos ? c : c - p));
                    } catch (...) {}
                    if (c == std::string::npos) break;
                    p = c + 1;
                }
            }
        }
        m.sd_ok       = detail::json_get_bool(j, "sd");
        m.flash_level = static_cast<int>(detail::json_get_number(j, "flash"));
        m.res_mode    = static_cast<int>(detail::json_get_number(j, "rmode"));
        m.stage       = detail::json_get_string(j, "stage");
        m.sd_dir     = detail::json_get_string(j, "dir");
        m.msg        = detail::json_get_string(j, "msg");
        if (m.stage.empty()) m.stage = "NEUTRAL";

        // ESP32-CAM self-diagnostics ("d_*" fields; absent on older camera firmware)
        auto u = [&](const char *k) { return static_cast<uint32_t>(detail::json_get_number(j, k)); };
        CamDiag &d = m.diag;
        d.valid = j.find("\"d_up\":") != std::string::npos;
        if (d.valid) {
            d.up_s = u("d_up");           d.reset_reason = detail::json_get_string(j, "d_rst");
            d.heap = u("d_heap");         d.heap_min = u("d_heapmin");   d.psram = u("d_psram");
            d.frame_seq = u("d_fs");      d.captured = u("d_cap");       d.fb_null = u("d_fbnull");
            d.cam_reinit = u("d_reinit"); d.cam_fail = u("d_camfail");
            d.cv_us = u("d_cvus");        d.jpg_us = u("d_jpgus");       d.jpg_bytes = u("d_jpgb");
            d.send_us = u("d_sendus");    d.jpg_fail = u("d_jpgfail");
            d.out = detail::json_get_string(j, "d_out");
            d.usb_hold = detail::json_get_bool(j, "d_hold");
            d.paired = detail::json_get_bool(j, "d_paired");
            d.rssi = static_cast<int>(detail::json_get_number(j, "d_rssi"));
            d.link_age_ms = u("d_linkage");
            d.frames_ok = u("d_fok");     d.frames_fail = u("d_ffail");
            d.chunk_retries = u("d_retry"); d.chunk_timeouts = u("d_tmo");
            d.fail_streak = u("d_streak"); d.pair_events = u("d_pairs");
            d.beacons_rx = u("d_bcn");    d.cmds_rx = u("d_cmds");
            d.ir_age_ms = u("d_irage");   d.tof_age_ms = u("d_tofage");
            d.brownouts = u("d_bo");      d.tx_power_qdbm = static_cast<int>(detail::json_get_number(j, "d_txp"));
        }
        return m;
    }

    static DongleDiag parse_dongle_json(const std::string &j) {
        auto u = [&](const char *k) { return static_cast<uint32_t>(detail::json_get_number(j, k)); };
        DongleDiag d;
        d.cmd_ok = u("cmdok");        d.cmd_fail = u("cmdfail");    d.telem = u("telem");
        d.valid = true;
        d.up_s = u("up");             d.paired = u("paired") != 0;  d.rx_age_ms = u("rxage");
        d.rssi = static_cast<int>(detail::json_get_number(j, "rssi"));
        d.rx = u("rx");               d.chunks = u("chunks");       d.frames_ok = u("fok");
        d.frames_incomplete = u("finc"); d.frames_busy = u("fbusy"); d.foreign = u("foreign");
        d.usb_frames = u("usbf");     d.usb_bytes = u("usbb");      d.usb_write_max_us = u("usbmax");
        d.pairs = u("pairs");         d.beacons = u("bcn");         d.pair_acks = u("packs");
        d.heap = u("heap");
        return d;
    }

    static Telemetry parse_telem_json(const std::string &j) {
        Telemetry t;
        t.valid    = true;
        t.up_s     = static_cast<uint32_t>(detail::json_get_number(j, "up"));
        t.ir_on    = static_cast<int>(detail::json_get_number(j, "iron", 1.0)) != 0;
        t.ir_live  = detail::json_get_bool(j, "irlive");
        t.ir_pos   = static_cast<int>(detail::json_get_number(j, "irpos"));
        t.tof_live = detail::json_get_bool(j, "toflive");
        t.tof_mask = static_cast<uint8_t>(detail::json_get_number(j, "tofmask"));
        t.flash_level = static_cast<int>(detail::json_get_number(j, "flash"));
        t.res_mode    = static_cast<int>(detail::json_get_number(j, "rmode"));
        auto csv8 = [&](const char *key, std::array<int, 8> &out) {
            const std::string v = detail::json_get_string(j, key);
            size_t p = 0;
            for (int i = 0; i < 8 && p < v.size(); ++i) {
                const size_t c = v.find(',', p);
                try { out[i] = std::stoi(v.substr(p, c == std::string::npos ? c : c - p)); } catch (...) {}
                if (c == std::string::npos) break;
                p = c + 1;
            }
        };
        csv8("ir", t.ir_vals);
        csv8("tof", t.tof_mm);
        return t;
    }

    // Extracts complete "@D{...}\n" (dongle status) and "@T{...}\n" (camera telemetry) lines
    // from non-frame bytes [b, e). Returns the offset of an incomplete trailing line (to keep
    // for the next read) or npos.
    size_t consume_text(const uint8_t *b, const uint8_t *e) {
        const uint8_t *p = b;
        while (true) {
            const uint8_t *t = p;
            for (;; ++t) {
                t = std::find(t, e, static_cast<uint8_t>('@'));
                if (t == e || (e - t) < 3) break;
                if ((t[1] == 'D' || t[1] == 'T') && t[2] == '{') break;
            }
            if (t == e) return std::string::npos;
            if ((e - t) < 3) return static_cast<size_t>(t - b);
            const uint8_t *nl = std::find(t, e, static_cast<uint8_t>('\n'));
            if (nl == e) return (e - t) < 1024 ? static_cast<size_t>(t - b) : std::string::npos;
            const std::string js(reinterpret_cast<const char *>(t + 2), static_cast<size_t>(nl - t - 2));
            {
                std::scoped_lock lk(mtx_);
                if (t[1] == 'D') {
                    dongle_ = parse_dongle_json(js);
                    dongle_time_ = std::chrono::steady_clock::now();
                } else if (js.find("\"enc\":") != std::string::npos && js.find("\"up\":") == std::string::npos) {
                    // Drive-train sample: {"enc":"ms,left,right,lpwm,rpwm,base"}
                    const std::string v = detail::json_get_string(js, "enc");
                    unsigned long t = 0;
                    long l = 0, r = 0, x = 0, y = 0, hd = 9000, gz = 0, hde = 9000;
                    int lp = 0, rp = 0, b = 0;
                    unsigned g = 0;
                    const int n = std::sscanf(v.c_str(), "%lu,%ld,%ld,%d,%d,%d,%ld,%ld,%ld,%u,%ld,%ld",
                                              &t, &l, &r, &lp, &rp, &b, &x, &y, &hd, &g, &gz, &hde);
                    if (n >= 6 && motor_q_.size() < 4000) {
                        MotorSample m{static_cast<uint32_t>(t), static_cast<int32_t>(l), static_cast<int32_t>(r), lp, rp, b};
                        if (n >= 12) {
                            m.has_pose = true;
                            m.x_mm = static_cast<int32_t>(x); m.y_mm = static_cast<int32_t>(y);
                            m.heading_cdeg = static_cast<int32_t>(hd); m.gyro_ok = g != 0;
                            m.gyro_cdps = static_cast<int32_t>(gz); m.heading_enc_cdeg = static_cast<int32_t>(hde);
                        }
                        motor_q_.push_back(m);
                    }
                } else {
                    telem_ = parse_telem_json(js);
                    telem_time_ = std::chrono::steady_clock::now();
                }
            }
            parsed_text_bytes_ += static_cast<uint64_t>(nl - t + 1);
            p = nl + 1;
        }
    }

    void note_discard(size_t n) {
        // Bytes thrown away while hunting for a frame header, minus dongle status lines
        const uint64_t text = std::min<uint64_t>(parsed_text_bytes_, n);
        parsed_text_bytes_ -= text;
        std::scoped_lock lk(mtx_);
        host_.resync_bytes += n - text;
    }

    void worker(std::stop_token st) {
        std::vector<uint8_t> buf;
        buf.reserve(65536);

        uint64_t seq = 0;
        int n_fps = 0;
        auto t_fps = std::chrono::steady_clock::now();

        while (!st.stop_requested()) {
            reconnect_req_.store(false, std::memory_order_relaxed);
            const LinkMode cur_mode = mode();
            auto ports = resolve_ports(port_hint_);
            const bool want_dongle = (cur_mode == LinkMode::EspNow);
            if (want_dongle) {
                // Dongle = CP2102 (SLAB / usbserial-<serial no.>). Never a wired cam or a
                // usbmodem (ST-Link / USB-CDC) port.
                std::erase_if(ports, [](const std::string &p) {
                    return is_wired_cam_port(p) || p.find("usbmodem") != std::string::npos;
                });
            } else {
                std::erase_if(ports, [](const std::string &p) { return !is_wired_cam_port(p); });
            }
            if (ports.empty()) {
                connected_.store(false);
                streaming_.store(false);
                usb_error_.store(false);
                link_type_.store(static_cast<int>(LinkType::None));
                fps_.store(0.0f);
                {
                    std::scoped_lock lk(mtx_);
                    status_ = want_dongle ? "Waiting for ESP32U dongle on USB..."
                                          : "Waiting for ESP32-CAM USB (CH340)...";
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(250));
                continue;
            }

            // Open the device for the selected link (fixed baud per link type)
            std::string port;
            int fd = -1;
            const int active_baud = want_dongle ? 921600 : 115200;
            bool saw_usb_err = false;
            for (const auto &cand : ports) {
                const int try_fd = open_port(cand, active_baud);
                if (try_fd >= 0) {
                    port = cand;
                    fd = try_fd;
                    break;
                }
                if (try_fd == -2) saw_usb_err = true;
            }

            if (fd < 0) {
                connected_.store(false);
                streaming_.store(false);
                usb_error_.store(saw_usb_err);
                link_type_.store(static_cast<int>(want_dongle ? LinkType::Dongle : LinkType::WiredCam));
                fps_.store(0.0f);
                {
                    std::scoped_lock lk(mtx_);
                    status_ = saw_usb_err ? "USB Error (unplug & replug)"
                                          : "Failed to open USB port";
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(800));
                continue;
            }

            link_type_.store(static_cast<int>(want_dongle ? LinkType::Dongle : LinkType::WiredCam));
            usb_error_.store(false);
            connected_.store(true);
            {
                std::scoped_lock lk(mtx_);
                status_ = "Connected: " + port + " @ " + std::to_string(active_baud) + " baud";
            }
            buf.clear();
            {
                std::scoped_lock lk(mtx_);
                host_.reconnects++;
            }
            auto t_open = std::chrono::steady_clock::now();
            auto t_last_frame = t_open;
            bool got_any_frame = false;
            auto t_keepalive = t_open - std::chrono::seconds(10);

            while (!st.stop_requested()) {
                if (reconnect_req_.load(std::memory_order_relaxed)) break;
                const auto now_loop = std::chrono::steady_clock::now();
                if (got_any_frame) {
                    const float idle = std::chrono::duration<float>(now_loop - t_last_frame).count();
                    if (idle > 2.5f) {
                        streaming_.store(false);
                        fps_.store(0.0f);
                    }
                }
                // Output-select keepalive for the ESP32-CAM (1 Hz): 'N' through the dongle =
                // "send video over ESP-NOW" (also the cam's default); 'U' on the cam's own USB =
                // "send video on USB" (a ~4 s lease, so it lapses back to ESP-NOW once we stop).
                if (std::chrono::duration<float>(now_loop - t_keepalive).count() >= 1.0f) {
                    t_keepalive = now_loop;
                    const char sel = want_dongle ? 'N' : 'U';
                    [[maybe_unused]] auto wr = ::write(fd, &sel, 1);
                }
                {
                    std::scoped_lock lk(mtx_);
                    while (!cmd_queue_.empty()) {
                        char c = cmd_queue_.front();
                        cmd_queue_.pop();
                        [[maybe_unused]] auto wr = ::write(fd, &c, 1);
                    }
                }

                fd_set rfds;
                FD_ZERO(&rfds);
                FD_SET(fd, &rfds);
                timeval tv{0, 40000};
                int sel = select(fd + 1, &rfds, nullptr, nullptr, &tv);
                if (sel < 0) {
                    if (errno == EINTR || errno == EAGAIN) continue; // Transient: keep the port open
                    break;                                           // Real error: reconnect
                }

                if (sel > 0 && FD_ISSET(fd, &rfds)) {
                    uint8_t tmp[8192];
                    ssize_t n = ::read(fd, tmp, sizeof(tmp));
                    if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
                    if (n <= 0) break; // EOF / ENXIO / EIO: device unplugged or reset -> reconnect
                    buf.insert(buf.end(), tmp, tmp + n);
                    std::scoped_lock lk(mtx_);
                    host_.bytes_rx += static_cast<uint64_t>(n);
                }

                while (true) {
                    auto it = std::search(buf.begin(), buf.end(), kFrameMagic.begin(), kFrameMagic.end());
                    // Non-frame bytes before the next header: dongle "@D{...}" status lines live here
                    const size_t partial = consume_text(buf.data(), buf.data() + (it - buf.begin()));
                    if (it == buf.end()) {
                        size_t cut = (buf.size() > 4) ? buf.size() - 4 : 0;
                        if (partial != std::string::npos) cut = std::min(cut, partial);
                        if (cut > 0) { note_discard(cut); buf.erase(buf.begin(), buf.begin() + static_cast<long>(cut)); }
                        break;
                    }
                    if (it != buf.begin()) {
                        note_discard(static_cast<size_t>(it - buf.begin()));
                        buf.erase(buf.begin(), it);
                    }
                    if (buf.size() < 10) break;

                    const uint16_t meta_len = static_cast<uint16_t>(buf[4]) |
                                              (static_cast<uint16_t>(buf[5]) << 8);
                    const uint32_t jpg_len  = static_cast<uint32_t>(buf[6]) |
                                              (static_cast<uint32_t>(buf[7]) << 8) |
                                              (static_cast<uint32_t>(buf[8]) << 16) |
                                              (static_cast<uint32_t>(buf[9]) << 24);

                    if (meta_len > 2048 || jpg_len > 250000) {
                        {
                            std::scoped_lock lk(mtx_);
                            host_.bad_headers++;
                        }
                        note_discard(4);
                        buf.erase(buf.begin(), buf.begin() + 4);
                        continue;
                    }
                    const size_t total = 10u + meta_len + jpg_len;
                    if (buf.size() < total) break;

                    std::string meta_str(reinterpret_cast<const char *>(buf.data() + 10), meta_len);
                    std::vector<uint8_t> jpg(buf.begin() + 10 + meta_len, buf.begin() + total);
                    buf.erase(buf.begin(), buf.begin() + total);

                    n_fps++;
                    auto now = std::chrono::steady_clock::now();
                    float dt = std::chrono::duration<float>(now - t_fps).count();
                    if (dt >= 1.0f) {
                        fps_.store(static_cast<float>(n_fps) / dt);
                        n_fps = 0;
                        t_fps = now;
                    }

                    {
                        std::scoped_lock lk(mtx_);
                        const double gap = host_has_frame_ ? std::chrono::duration<double>(now - host_last_frame_).count() : 0.0;
                        if (gap > host_gap_acc_) host_gap_acc_ = gap;
                        if (std::chrono::duration<double>(now - host_gap_win_).count() >= 1.0) {
                            host_.max_gap_s = host_gap_acc_;
                            host_gap_acc_ = 0.0;
                            host_gap_win_ = now;
                        }
                        host_last_frame_ = now;
                        host_has_frame_ = true;
                        host_.frames++;
                    }
                    got_any_frame = true;
                    t_last_frame = now;
                    streaming_.store(true);
                    seq++;
                    {
                        std::scoped_lock lk(mtx_);
                        latest_.seq  = seq;
                        latest_.meta = parse_meta_json(meta_str);
                        latest_.jpeg = std::move(jpg);
                    }
                }
            }

            ::close(fd);
            connected_.store(false);
            streaming_.store(false);
            fps_.store(0.0f);
            // Back off between reconnects (250 ms -> 2 s) so a flapping port can't become a
            // tight open/close loop; reset once a session delivers frames.
            if (!st.stop_requested() && !reconnect_req_.load(std::memory_order_relaxed)) {
                reconnect_backoff_ms_ = got_any_frame ? 250 : std::min(2000, reconnect_backoff_ms_ * 2);
                std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_backoff_ms_));
            }
        }
    }

    std::string port_hint_;
    std::jthread thread_;

    mutable std::mutex mtx_;
    CameraPacket latest_;
    std::queue<char> cmd_queue_;
    std::string status_ = "Disconnected";

    // Diagnostics (guarded by mtx_, except parsed_text_bytes_ which only the worker touches)
    DongleDiag dongle_{};
    std::chrono::steady_clock::time_point dongle_time_{};
    Telemetry telem_{};
    std::vector<MotorSample> motor_q_;
    std::chrono::steady_clock::time_point telem_time_{};
    HostDiag host_{};
    std::chrono::steady_clock::time_point host_last_frame_{};
    std::chrono::steady_clock::time_point host_gap_win_{};
    double host_gap_acc_ = 0.0;
    bool host_has_frame_ = false;
    uint64_t parsed_text_bytes_ = 0;
    int reconnect_backoff_ms_ = 250;

    std::atomic<bool> connected_{false};
    std::atomic<bool> streaming_{false};
    std::atomic<bool> usb_error_{false};
    std::atomic<int>  link_type_{0};
    std::atomic<int>  mode_{0};
    std::atomic<bool> reconnect_req_{false};
    std::atomic<float> fps_{0.0f};
};

} // namespace perabots
