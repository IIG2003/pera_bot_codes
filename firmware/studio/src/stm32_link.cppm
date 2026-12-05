module;

#include <algorithm>
#include <arpa/inet.h>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <netinet/in.h>
#include <signal.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

export module perabots.stm32_link;

export namespace perabots {

struct Stm32Telemetry {
    bool connected = false;
    bool ir_on = true;
    int ir_pos = 0;
    std::array<int, 8> ir_raw{};
    std::array<int, 8> ir_norm{};
    uint8_t tof_mask = 0;
    std::array<int, 8> tof_mm{65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535};
    // microSD logger (g_sd_* in app_main.cpp); sd_valid = firmware has the logger
    bool sd_valid = false;
    int  sd_state = 0;   // 0 no card, 1 logging, 2 error, 3 paused
    int  sd_file = 0, sd_bytes = 0, sd_errors = 0, sd_dropped = 0, sd_max_write_us = 0;
    int  reset_cause = 0; // 0 POWERON 1 NRST 2 SW 3 IWDG 4 BROWNOUT 5 OTHER
    // Drive train (g_enc_* / g_pwm_* / g_mot_base)
    bool     mot_valid = false;
    uint64_t mot_seq = 0;
    int32_t  enc_left = 0, enc_right = 0;
    int      pwm_left = 0, pwm_right = 0, mot_base = 0;
    uint32_t mot_t_ms = 0;  // Host time of the sample
    bool     pose_valid = false;
    int32_t  pose_x_mm = 0, pose_y_mm = 0, heading_cdeg = 9000, heading_enc_cdeg = 9000, gyro_cdps = 0;
    bool     gyro_ok = false;
};

// Direct ST-Link V2 -> OpenOCD TCL live reader for QTR-8RC + 8x VL53L0X ToF sensors!
class Stm32Link {
public:
    explicit Stm32Link(std::string elf_path = "/Users/kenura/projects/perabots/stm32h7/build/perabots_stm32h7.elf")
        : elf_path_(std::move(elf_path)) {}

    ~Stm32Link() { stop(); }

    void start() {
        thread_ = std::jthread([this](std::stop_token st) { worker(st); });
    }

    void stop() {
        if (thread_.joinable()) {
            thread_.request_stop();
            thread_.join();
        }
    }

    void toggle_ir()       { ir_cmd_req_.store(2, std::memory_order_relaxed); }
    void set_ir(bool on)   { ir_cmd_req_.store(on ? 1 : 0, std::memory_order_relaxed); }
    void rescan_tof()      { tof_rescan_req_.store(true, std::memory_order_relaxed); }
    void send_esp_cmd(char c) { esp_cmd_req_.store(static_cast<int>(c), std::memory_order_relaxed); }
    void motor_cmd(char c)    { mot_cmd_req_.store(static_cast<int>(c), std::memory_order_relaxed); }
    void motor_speed(int v)   { mot_speed_req_.store(v, std::memory_order_relaxed); }

    Stm32Telemetry snapshot() const {
        std::scoped_lock lk(mtx_);
        return tel_;
    }

private:
    static std::string find_sym(const std::string &elf, const char *sym) {
        std::string cmd = "arm-none-eabi-nm \"" + elf + "\" 2>/dev/null";
        FILE *fp = popen(cmd.c_str(), "r");
        if (!fp) return {};
        char line[256];
        std::string res;
        while (fgets(line, sizeof(line), fp)) {
            char addr[32], type[8], name[128];
            if (std::sscanf(line, "%31s %7s %127s", addr, type, name) == 3 &&
                std::string(name) == sym) {
                res = std::string("0x") + addr;
                break;
            }
        }
        pclose(fp);
        return res;
    }

    static std::string tcl_cmd(int sock, const std::string &cmd) {
        std::string wire = cmd + '\x1a';
        if (::send(sock, wire.data(), wire.size(), 0) <= 0) return {};
        std::string out;
        char buf[1024];
        while (true) {
            ssize_t n = ::recv(sock, buf, sizeof(buf), 0);
            if (n <= 0) break;
            out.append(buf, static_cast<size_t>(n));
            auto pos = out.find('\x1a');
            if (pos != std::string::npos) {
                out.resize(pos);
                break;
            }
        }
        return out;
    }

    static bool parse_hex_list(const std::string &s, int *dst, int count) {
        std::istringstream iss(s);
        for (int i = 0; i < count; ++i) {
            std::string tok;
            if (!(iss >> tok) || tok.rfind("0x", 0) != 0) return false;
            try {
                dst[i] = static_cast<int>(std::stoul(tok, nullptr, 16));
            } catch (...) {
                return false;
            }
        }
        return true;
    }

    // Interruptible sleep (app exit stays instant during long back-offs)
    static void nap(std::stop_token &st, int ms) {
        for (int t = 0; t < ms && !st.stop_requested(); t += 100)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    void worker(std::stop_token st) {
        int backoff_ms = 1000; // Grows to 30 s while no ST-Link answers (no tight OpenOCD respawn loop)
        while (!st.stop_requested()) {
            const std::string a_raw    = find_sym(elf_path_, "g_qtr_raw");
            const std::string a_norm   = find_sym(elf_path_, "g_qtr_norm");
            const std::string a_pos    = find_sym(elf_path_, "g_qtr_pos");
            const std::string a_iron   = find_sym(elf_path_, "g_qtr_ir_on");
            const std::string a_ircmd  = find_sym(elf_path_, "g_qtr_ir_cmd");
            const std::string a_tmask  = find_sym(elf_path_, "g_tof_mask");
            const std::string a_tmm    = find_sym(elf_path_, "g_tof_mm");
            const std::string a_tscan  = find_sym(elf_path_, "g_tof_rescan_cmd");
            const std::string a_espcmd = find_sym(elf_path_, "g_esp_cmd");
            const std::string a_sdst   = find_sym(elf_path_, "g_sd_state");
            const std::string a_sdfile = find_sym(elf_path_, "g_sd_file");
            const std::string a_sdbyte = find_sym(elf_path_, "g_sd_bytes");
            const std::string a_sderr  = find_sym(elf_path_, "g_sd_errors");
            const std::string a_sddrop = find_sym(elf_path_, "g_sd_dropped");
            const std::string a_sdmax  = find_sym(elf_path_, "g_sd_max_write_us");
            const std::string a_rst    = find_sym(elf_path_, "g_reset_cause");
            const std::string a_mcmd   = find_sym(elf_path_, "g_mot_cmd");
            const std::string a_mspd   = find_sym(elf_path_, "g_mot_speed_req");
            const std::string a_encl   = find_sym(elf_path_, "g_enc_left");
            const std::string a_encr   = find_sym(elf_path_, "g_enc_right");
            const std::string a_pwml   = find_sym(elf_path_, "g_pwm_left");
            const std::string a_pwmr   = find_sym(elf_path_, "g_pwm_right");
            const std::string a_mbase  = find_sym(elf_path_, "g_mot_base");
            const std::string a_px     = find_sym(elf_path_, "g_pose_x_mm");
            const std::string a_py     = find_sym(elf_path_, "g_pose_y_mm");
            const std::string a_hd     = find_sym(elf_path_, "g_heading_cdeg");
            const std::string a_hde    = find_sym(elf_path_, "g_heading_enc_cdeg");
            const std::string a_gz     = find_sym(elf_path_, "g_gyro_rate_cdps");
            const std::string a_gok    = find_sym(elf_path_, "g_gyro_ok");

            if (a_raw.empty() || a_norm.empty() || a_iron.empty() || a_ircmd.empty()) {
                std::this_thread::sleep_for(std::chrono::seconds(2));
                continue;
            }

            pid_t pid = fork();
            if (pid == 0) {
                freopen("/dev/null", "w", stdout);
                freopen("/dev/null", "w", stderr);
                execlp("openocd", "openocd",
                       "-f", "interface/stlink.cfg",
                       "-f", "target/stm32h7x.cfg",
                       "-c", "tcl_port 6666",
                       "-c", "gdb_port disabled",
                       "-c", "telnet_port disabled",
                       nullptr);
                _exit(1);
            }
            if (pid < 0) {
                std::this_thread::sleep_for(std::chrono::seconds(2));
                continue;
            }

            int sock = -1;
            for (int i = 0; i < 25 && !st.stop_requested(); ++i) {
                int s = ::socket(AF_INET, SOCK_STREAM, 0);
                sockaddr_in addr{};
                addr.sin_family = AF_INET;
                addr.sin_port = htons(6666);
                inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
                if (::connect(s, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0) {
                    timeval tv{0, 400000};
                    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                    sock = s;
                    break;
                }
                ::close(s);
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }

            if (sock >= 0) {
                while (!st.stop_requested()) {
                    // No halt/resume: Cortex-M memory reads/writes work while the core runs (the
                    // telemetry lives in uncached DTCM). Halting 10x/s froze the control loop and
                    // let USART2 overrun, dropping ESP32-CAM bytes on every poll.

                    const int req_ir = ir_cmd_req_.exchange(-1, std::memory_order_relaxed);
                    if (req_ir >= 0) {
                        int nxt = req_ir;
                        if (req_ir == 2) {
                            int cur = 1;
                            if (parse_hex_list(tcl_cmd(sock, "read_memory " + a_iron + " 8 1"), &cur, 1)) {
                                nxt = cur ? 0 : 1;
                            } else {
                                nxt = 1;
                            }
                        }
                        char wcmd[96];
                        std::snprintf(wcmd, sizeof(wcmd), "write_memory %s 8 {0x%x}", a_ircmd.c_str(), nxt);
                        tcl_cmd(sock, wcmd);
                    }

                    if (!a_tscan.empty() && tof_rescan_req_.exchange(false, std::memory_order_relaxed)) {
                        char wcmd[96];
                        std::snprintf(wcmd, sizeof(wcmd), "write_memory %s 8 {0x1}", a_tscan.c_str());
                        tcl_cmd(sock, wcmd);
                    }

                    const int ecmd = esp_cmd_req_.exchange(0, std::memory_order_relaxed);
                    if (!a_espcmd.empty() && ecmd != 0) {
                        char wcmd[96];
                        std::snprintf(wcmd, sizeof(wcmd), "write_memory %s 8 {0x%x}", a_espcmd.c_str(), ecmd & 0xFF);
                        tcl_cmd(sock, wcmd);
                    }

                    int raw[8]{}, norm[8]{}, pos_u = 0, iron = 1;
                    int tmask = 0, tmm[8]{65535,65535,65535,65535,65535,65535,65535,65535};

                    bool ok =
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_raw + " 16 8"), raw, 8) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_norm + " 16 8"), norm, 8) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_pos + " 16 1"), &pos_u, 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_iron + " 8 1"), &iron, 1);

                    if (ok && !a_tmask.empty() && !a_tmm.empty()) {
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_tmask + " 8 1"), &tmask, 1);
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_tmm + " 16 8"), tmm, 8);
                    }

                    const int mc = mot_cmd_req_.exchange(0, std::memory_order_relaxed);
                    if (!a_mcmd.empty() && mc != 0) {
                        char wcmd[96];
                        std::snprintf(wcmd, sizeof(wcmd), "write_memory %s 8 {0x%x}", a_mcmd.c_str(), mc & 0xFF);
                        tcl_cmd(sock, wcmd);
                    }
                    const int ms = mot_speed_req_.exchange(-1, std::memory_order_relaxed);
                    if (!a_mspd.empty() && ms >= 0) {
                        char wcmd[96];
                        std::snprintf(wcmd, sizeof(wcmd), "write_memory %s 16 {0x%x}", a_mspd.c_str(), ms & 0xFFFF);
                        tcl_cmd(sock, wcmd);
                    }
                    int mv[5] = {};
                    const bool mot_ok = !a_encl.empty() && !a_mbase.empty() &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_encl + " 32 1"), &mv[0], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_encr + " 32 1"), &mv[1], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_pwml + " 16 1"), &mv[2], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_pwmr + " 16 1"), &mv[3], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_mbase + " 16 1"), &mv[4], 1);

                    int pv[6] = {};
                    const bool pose_ok = mot_ok && !a_px.empty() && !a_gok.empty() &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_px + " 32 1"), &pv[0], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_py + " 32 1"), &pv[1], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_hd + " 32 1"), &pv[2], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_hde + " 32 1"), &pv[3], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_gz + " 32 1"), &pv[4], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_gok + " 8 1"), &pv[5], 1);

                    int sd[7] = {};
                    const bool sd_ok = ok && !a_sdst.empty() && !a_rst.empty() &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_sdst + " 8 1"), &sd[0], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_sdfile + " 32 1"), &sd[1], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_sdbyte + " 32 1"), &sd[2], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_sderr + " 32 1"), &sd[3], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_sddrop + " 32 1"), &sd[4], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_sdmax + " 32 1"), &sd[5], 1) &&
                        parse_hex_list(tcl_cmd(sock, "read_memory " + a_rst + " 8 1"), &sd[6], 1);

                    if (!ok) break;

                    {
                        std::scoped_lock lk(mtx_);
                        tel_.connected = true;
                        tel_.ir_on = (iron != 0);
                        tel_.ir_pos = (pos_u >= 32768) ? (pos_u - 65536) : pos_u;
                        tel_.tof_mask = static_cast<uint8_t>(tmask & 0xFF);
                        tel_.mot_valid = mot_ok;
                        if (mot_ok) {
                            auto s16 = [](int v) { return (v & 0x8000) ? v - 0x10000 : v; };
                            tel_.enc_left = static_cast<int32_t>(static_cast<uint32_t>(mv[0]));
                            tel_.enc_right = static_cast<int32_t>(static_cast<uint32_t>(mv[1]));
                            tel_.pwm_left = s16(mv[2]); tel_.pwm_right = s16(mv[3]); tel_.mot_base = s16(mv[4]);
                            tel_.mot_t_ms = static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now().time_since_epoch()).count());
                            ++tel_.mot_seq;
                        }
                        tel_.pose_valid = pose_ok;
                        if (pose_ok) {
                            auto s32 = [](int v) { return static_cast<int32_t>(static_cast<uint32_t>(v)); };
                            tel_.pose_x_mm = s32(pv[0]); tel_.pose_y_mm = s32(pv[1]);
                            tel_.heading_cdeg = s32(pv[2]); tel_.heading_enc_cdeg = s32(pv[3]);
                            tel_.gyro_cdps = s32(pv[4]); tel_.gyro_ok = pv[5] != 0;
                        }
                        tel_.sd_valid = sd_ok;
                        if (sd_ok) {
                            tel_.sd_state = sd[0]; tel_.sd_file = sd[1]; tel_.sd_bytes = sd[2];
                            tel_.sd_errors = sd[3]; tel_.sd_dropped = sd[4]; tel_.sd_max_write_us = sd[5];
                            tel_.reset_cause = sd[6];
                        }
                        for (int i = 0; i < 8; ++i) {
                            tel_.ir_raw[i]  = raw[i];
                            tel_.ir_norm[i] = norm[i];
                            tel_.tof_mm[i]  = tmm[i];
                        }
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
                ::close(sock);
            }

            bool had_session = false;
            {
                std::scoped_lock lk(mtx_);
                had_session = tel_.connected;
                tel_.connected = false;
            }
            kill(pid, SIGTERM);
            waitpid(pid, nullptr, 0);
            backoff_ms = had_session ? 1000 : std::min(30000, backoff_ms * 2);
            nap(st, backoff_ms);
        }
    }

    std::string elf_path_;
    std::jthread thread_;
    mutable std::mutex mtx_;
    Stm32Telemetry tel_{};
    std::atomic<int>  ir_cmd_req_{-1}; // -1=none, 0=off, 1=on, 2=toggle
    std::atomic<bool> tof_rescan_req_{false};
    std::atomic<int>  esp_cmd_req_{0};
    std::atomic<int>  mot_cmd_req_{0};
    std::atomic<int>  mot_speed_req_{-1};
};

} // namespace perabots
