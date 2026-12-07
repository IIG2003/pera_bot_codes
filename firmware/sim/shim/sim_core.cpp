// PeraBots SIL shim implementation: runs real ESP32 firmware as a macOS process under the
// real board's constraints.
//
//   CPU      : per-thread CPU-time dilation (SIM_CPU_SLOWDOWN, default 20x = ESP32 @240 MHz vs M1);
//              JPEG encode charged at the ESP32's measured cost (~1.2 us/pixel).
//   Memory   : heap / PSRAM budgets (SIM_HEAP_KB / SIM_PSRAM_KB); allocations beyond fail.
//   Stacks   : tasks get their real stack size (macOS minimum 16 KB).
//   UART     : byte-paced at the configured baud by a 1 ms pump; TX FIFO/buffer blocks writers,
//              RX buffer (256 B default) drops on overflow. Serial = PTY (virtual USB port).
//   ESP-NOW  : UDP to the air simulator (simrun.py): airtime, MAC retries, loss, 8-deep TX queue.
//   Watchdog : core-0 task watchdog: a core-0 task that doesn't block for 5 s resets the board.
//   Resets   : brownout / restart / WDT / crash end the process with a code; the orchestrator
//              restarts it with SIM_RESET_REASON; RTC_NOINIT_ATTR memory persists (SIM_RTC_FILE).
//   millis() : SIM_MILLIS_OFFSET starts the clock anywhere (e.g. just before the 49.7-day wrap).

#include "Arduino.h"
#include "WiFi.h"
#include "Update.h"
#include "esp_camera.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "img_converters.h"

#include <CoreGraphics/CoreGraphics.h>
#include <ImageIO/ImageIO.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <mach-o/getsect.h>
#include <mach-o/ldsyms.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>
#include <util.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

static uint32_t g_flash_duty = 0;

// ============================================================================================
namespace sim {

using clk = std::chrono::steady_clock;
const clk::time_point t_start = clk::now();

std::string env(const char *k, const char *def = "") {
    const char *v = std::getenv(k);
    return v ? std::string(v) : std::string(def);
}
double env_d(const char *k, double def) {
    const char *v = std::getenv(k);
    return v ? std::atof(v) : def;
}

const std::string board = env("SIM_BOARD", "cam");
void log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void log(const char *fmt, ...) {
    const double t = std::chrono::duration<double>(clk::now() - t_start).count();
    std::fprintf(stderr, "[%8.3f %s] ", t, board.c_str());
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(stderr, fmt, ap);
    va_end(ap);
    std::fputc('\n', stderr);
}

// ---------------------------------------------------------------- resets + RTC no-init RAM
enum ExitCode { kExitBrownout = 70, kExitSwRestart = 71, kExitTaskWdt = 72, kExitPanic = 73 };

uint8_t *rtc_section(unsigned long &size) {
    return getsectiondata(&_mh_execute_header, "__DATA", "__rtc_noinit", &size);
}
void rtc_load() {
    unsigned long n = 0;
    uint8_t *p = rtc_section(n);
    const std::string f = env("SIM_RTC_FILE");
    if (!p || f.empty()) return;
    if (FILE *fp = std::fopen(f.c_str(), "rb")) {
        if (std::fread(p, 1, n, fp) != n) std::memset(p, 0xA5, n); // Power-on garbage
        std::fclose(fp);
    } else {
        std::memset(p, 0xA5, n); // RTC RAM holds garbage after power-on (magic check must fail)
    }
}
void rtc_save() {
    unsigned long n = 0;
    uint8_t *p = rtc_section(n);
    const std::string f = env("SIM_RTC_FILE");
    if (!p || f.empty()) return;
    if (FILE *fp = std::fopen(f.c_str(), "wb")) {
        std::fwrite(p, 1, n, fp);
        std::fclose(fp);
    }
}
[[noreturn]] void reset(int code, const char *why) {
    log("RESET: %s (exit %d)", why, code);
    rtc_save();
    std::fflush(stderr);
    _exit(code);
}

// ---------------------------------------------------------------- CPU dilation
const double cpu_slowdown = env_d("SIM_CPU_SLOWDOWN", 20.0);
thread_local int64_t tl_cpu_mark = -1;
thread_local int64_t tl_owed_ns = 0;

int64_t thread_cpu_ns() {
    timespec ts{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}
// Sleep for the time this thread's work would have taken on the ESP32
void cpu_settle(int64_t extra_ns = 0) {
    const int64_t now = thread_cpu_ns();
    if (tl_cpu_mark < 0) tl_cpu_mark = now;
    tl_owed_ns += static_cast<int64_t>(static_cast<double>(now - tl_cpu_mark) * (cpu_slowdown - 1.0)) + extra_ns;
    if (tl_owed_ns >= 200000) { // Batch tiny debts (sleep granularity)
        std::this_thread::sleep_for(std::chrono::nanoseconds(tl_owed_ns));
        tl_owed_ns = 0;
    }
    tl_cpu_mark = thread_cpu_ns();
}
// Work done by simulated *hardware* (sensor rendering, etc.) is not firmware CPU
void cpu_exclude() { tl_cpu_mark = thread_cpu_ns(); }

// ---------------------------------------------------------------- core-0 task watchdog
thread_local bool tl_core0 = false;
std::atomic<int64_t> core0_last_block_ms{0};
int64_t now_ms() { return std::chrono::duration_cast<std::chrono::milliseconds>(clk::now() - t_start).count(); }
void note_block() { if (tl_core0) core0_last_block_ms = now_ms(); }

// ---------------------------------------------------------------- memory budgets
std::atomic<int64_t> heap_used{0}, psram_used{0};
const int64_t heap_total  = static_cast<int64_t>(env_d("SIM_HEAP_KB", 160)) * 1024;
const int64_t psram_total = static_cast<int64_t>(env_d("SIM_PSRAM_KB", 4096)) * 1024;
int64_t heap_min_free = heap_total;

// ---------------------------------------------------------------- UART model
struct Uart {
    std::mutex m;
    std::condition_variable cv;
    std::deque<uint8_t> tx, rx;
    size_t tx_cap = 128, rx_cap = 256;
    double baud = 115200, tx_credit = 0, rx_credit = 0;
    int pty_master = -1;
    bool sink_only = false; // No host: bytes leave the pins and vanish
    uint64_t rx_dropped = 0, tx_dropped = 0;
    std::string name;
};
Uart uart0, uart2;

void open_pty(Uart &u) {
    int master = -1, slave = -1;
    char path[128]{};
    if (openpty(&master, &slave, path, nullptr, nullptr) != 0) { log("openpty failed"); return; }
    termios t{};
    tcgetattr(slave, &t);
    cfmakeraw(&t);
    tcsetattr(slave, TCSANOW, &t);
    fcntl(master, F_SETFL, fcntl(master, F_GETFL) | O_NONBLOCK);
    // Keep our slave fd open so writes never EIO while no host is attached
    u.pty_master = master;
    u.name = path;
    const std::string f = env("SIM_PTY_FILE");
    if (!f.empty()) {
        if (FILE *fp = std::fopen(f.c_str(), "w")) { std::fprintf(fp, "%s\n", path); std::fclose(fp); }
    }
    log("USB serial = %s", path);
    (void)slave;
}

// Fake STM32 on Serial2 (stage 1): emits $IR / $TOF at ~33 Hz, swallows $PB lines
struct FakeStm32 {
    bool ir_on = true;
    uint32_t pb_lines = 0;
    std::string line;
    void on_tx_byte(uint8_t b) {
        if (b == '\n') {
            if (line.rfind("$PB,", 0) == 0) ++pb_lines;
            else if (line.rfind("$IROFF", 0) == 0) ir_on = false;
            else if (line.rfind("$IRON", 0) == 0) ir_on = true;
            else if (line.rfind("$IRTOG", 0) == 0) ir_on = !ir_on;
            line.clear();
        } else if (b != '\r' && line.size() < 128) {
            line.push_back(static_cast<char>(b));
        }
    }
} fake_stm32;
const bool fake_stm32_on = env("SIM_STM32", "fake") == "fake";
// SIM_STM32=udp: Serial2 <-> the simulated STM32 (stm32_sim) over UDP, byte-paced both ways
const bool udp_stm32_on = env("SIM_STM32", "fake") == "udp";
int uart2_fd = -1;
sockaddr_in uart2_peer{};
std::mutex uart2_in_m;
std::deque<uint8_t> uart2_in; // Arrived on the wire, not yet clocked into the RX buffer
void uart2_udp_thread() {
    pthread_setname_np("uart2_udp");
    uint8_t b[2048];
    for (;;) {
        const ssize_t n = ::recv(uart2_fd, b, sizeof(b), 0);
        if (n <= 0) continue;
        std::lock_guard<std::mutex> lk(uart2_in_m);
        uart2_in.insert(uart2_in.end(), b, b + n);
    }
}
void uart2_udp_open() {
    uart2_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in me{};
    me.sin_family = AF_INET;
    me.sin_port = htons(static_cast<uint16_t>(env_d("SIM_UART2_PORT", 47010)));
    me.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::bind(uart2_fd, reinterpret_cast<sockaddr *>(&me), sizeof(me)) != 0) log("uart2 bind failed");
    uart2_peer.sin_family = AF_INET;
    uart2_peer.sin_port = htons(static_cast<uint16_t>(env_d("SIM_UART2_PEER", 47011)));
    uart2_peer.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    std::thread(uart2_udp_thread).detach();
}

void uart_pump() {
    pthread_setname_np("uart_pump");
    auto next = clk::now();
    int64_t last_stm_ms = 0;
    std::mt19937 rng(7);
    for (;;) {
        next += std::chrono::milliseconds(1);
        std::this_thread::sleep_until(next);
        for (Uart *u : {&uart0, &uart2}) {
            std::lock_guard<std::mutex> lk(u->m);
            // TX: drain at baud/10 bytes per second
            u->tx_credit = std::min(u->tx_credit + u->baud / 10.0 / 1000.0, 64.0);
            uint8_t out[128];
            size_t n = 0;
            while (!u->tx.empty() && u->tx_credit >= 1.0 && n < sizeof(out)) {
                out[n++] = u->tx.front();
                u->tx.pop_front();
                u->tx_credit -= 1.0;
            }
            if (u->tx.empty()) u->tx_credit = std::min(u->tx_credit, 1.0);
            if (n > 0) {
                if (u == &uart2 && fake_stm32_on) {
                    for (size_t i = 0; i < n; ++i) fake_stm32.on_tx_byte(out[i]);
                } else if (u == &uart2 && udp_stm32_on) {
                    ::sendto(uart2_fd, out, n, 0, reinterpret_cast<sockaddr *>(&uart2_peer), sizeof(uart2_peer));
                } else if (u->pty_master >= 0) {
                    const ssize_t w = ::write(u->pty_master, out, n);
                    if (w < static_cast<ssize_t>(n)) u->tx_dropped += n - (w > 0 ? w : 0); // No reader: lost
                }
                u->cv.notify_all();
            }
            // UART2 from the STM32: clock arrived bytes into the RX buffer at baud rate (overflow drops)
            if (u == &uart2 && udp_stm32_on) {
                std::lock_guard<std::mutex> lk2(uart2_in_m);
                double budget = u->baud / 10.0 / 1000.0 + u->rx_credit;
                while (!uart2_in.empty() && budget >= 1.0) {
                    if (u->rx.size() < u->rx_cap) u->rx.push_back(uart2_in.front()); else ++u->rx_dropped;
                    uart2_in.pop_front();
                    budget -= 1.0;
                }
                u->rx_credit = uart2_in.empty() ? 0.0 : budget;
            }
            // RX from the host side of the PTY (paced like the wire, dropped past rx_cap)
            if (u->pty_master >= 0) {
                uint8_t in[64];
                const size_t budget = static_cast<size_t>(std::max(1.0, u->baud / 10.0 / 1000.0));
                const ssize_t r = ::read(u->pty_master, in, std::min(sizeof(in), budget));
                for (ssize_t i = 0; i < r; ++i) {
                    if (u->rx.size() < u->rx_cap) u->rx.push_back(in[i]); else ++u->rx_dropped;
                }
            }
        }
        // Report RX-buffer overflows (bytes the firmware didn't read in time)
        static int64_t last_drop_log = 0;
        static uint64_t last_drops = 0;
        if (now_ms() - last_drop_log >= 5000) {
            last_drop_log = now_ms();
            uint64_t d;
            { std::lock_guard<std::mutex> lk(uart2.m); d = uart2.rx_dropped; }
            if (d != last_drops) { log("UART2 RX buffer overflow: %llu bytes dropped so far (cap %zu)", static_cast<unsigned long long>(d), uart2.rx_cap); last_drops = d; }
        }
        // Fake STM32 telemetry, 30 ms period (like app_main)
        if (fake_stm32_on && now_ms() - last_stm_ms >= 30) {
            last_stm_ms = now_ms();
            char b[200];
            const double t = now_ms() / 1000.0;
            int ir[8];
            for (int i = 0; i < 8; ++i) {
                const double c = 3.5 + 2.5 * std::sin(t * 0.6);
                ir[i] = static_cast<int>(1000.0 * std::exp(-0.5 * (i - c) * (i - c)));
            }
            int n = std::snprintf(b, sizeof(b), "$IR,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", fake_stm32.ir_on ? 1 : 0,
                                  ir[0], ir[1], ir[2], ir[3], ir[4], ir[5], ir[6], ir[7],
                                  static_cast<int>(2500 * std::sin(t * 0.6)));
            n += std::snprintf(b + n, sizeof(b) - static_cast<size_t>(n), "$TOF,255,%d,%d,%d,%d,2000,%d,2000,2000\n",
                               static_cast<int>(300 + 200 * std::sin(t)), 420, 380 + static_cast<int>(rng() % 20), 90, 600);
            std::lock_guard<std::mutex> lk(uart2.m);
            for (int i = 0; i < n; ++i) {
                if (uart2.rx.size() < uart2.rx_cap) uart2.rx.push_back(static_cast<uint8_t>(b[i]));
                else ++uart2.rx_dropped;
            }
        }
    }
}

// ---------------------------------------------------------------- ESP-NOW node <-> air (UDP)
uint8_t my_mac[6] = {0x24, 0x0A, 0xC4, 0x00, 0x00, 0x01};
int air_fd = -1;
sockaddr_in air_addr{};
std::atomic<bool> now_inited{false};
esp_now_recv_cb_t recv_cb = nullptr;
esp_now_send_cb_t send_cb = nullptr;
std::mutex peers_m;
std::vector<std::array<uint8_t, 6>> peers;
std::atomic<int> tx_inflight{0};
std::atomic<uint32_t> tx_seq{0};
int espnow_rate = 1;      // Mbps (default 1M basic rate until configured)
int tx_power_qdbm = 78;   // 19.5 dBm default
const int kTxQueueDepth = 8;

void parse_mac(const std::string &s) {
    unsigned m[6];
    if (std::sscanf(s.c_str(), "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6)
        for (int i = 0; i < 6; ++i) my_mac[i] = static_cast<uint8_t>(m[i]);
}

void handle_ctrl(const std::string &cmd);

void air_rx_loop() {
    pthread_setname_np("wifi");
    uint8_t buf[512];
    for (;;) {
        const ssize_t n = ::recv(air_fd, buf, sizeof(buf), 0);
        if (n <= 0) continue;
        if (buf[0] == 'R' && n >= 10) { // R src6 rssi len16 payload
            uint8_t src[6], dst[6];
            std::memcpy(src, buf + 1, 6);
            std::memcpy(dst, my_mac, 6);
            wifi_pkt_rx_ctrl_t rx{};
            rx.rssi = static_cast<int8_t>(buf[7]);
            const uint16_t len = static_cast<uint16_t>(buf[8] | (buf[9] << 8));
            if (10 + len > n || !now_inited || !recv_cb) continue;
            esp_now_recv_info_t info{src, dst, &rx};
            static const bool trace = env("SIM_TRACE_ESPNOW") == "1";
            if (trace && len >= 3 && buf[12] != 0x01) log("ESPNOW rx type=0x%02X len=%u wall=%.4f", buf[12], len, std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count());
            // Only the firmware callback's own CPU is dilated (not this thread's UDP/status
            // bookkeeping, which used to pile up into second-long "debt" sleeps)
            cpu_exclude();
            recv_cb(&info, buf + 10, len);
            cpu_settle();
        } else if (buf[0] == 'S' && n >= 6) { // S seq32 ok
            tx_inflight = std::max(0, tx_inflight.load() - 1);
            if (send_cb) {
                wifi_tx_info_t ti{nullptr};
                send_cb(&ti, buf[5] ? ESP_NOW_SEND_SUCCESS : ESP_NOW_SEND_FAIL);
            }
            cpu_exclude();
        } else if (buf[0] == 'C') {
            handle_ctrl(std::string(reinterpret_cast<char *>(buf + 1), static_cast<size_t>(n - 1)));
        }
    }
}

void air_connect() {
    if (air_fd >= 0) return;
    parse_mac(env("SIM_MAC", board == "dongle" ? "24:0A:C4:00:00:02" : "24:0A:C4:00:00:01"));
    air_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in me{};
    me.sin_family = AF_INET;
    me.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ::bind(air_fd, reinterpret_cast<sockaddr *>(&me), sizeof(me));
    air_addr.sin_family = AF_INET;
    air_addr.sin_port = htons(static_cast<uint16_t>(env_d("SIM_AIR_PORT", 47000)));
    air_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ::connect(air_fd, reinterpret_cast<sockaddr *>(&air_addr), sizeof(air_addr));
    uint8_t hello[64] = {'H'};
    std::memcpy(hello + 1, my_mac, 6);
    hello[7] = static_cast<uint8_t>(board.size());
    std::memcpy(hello + 8, board.data(), board.size());
    ::send(air_fd, hello, 8 + board.size(), 0);
    std::thread(air_rx_loop).detach();
}

// ---------------------------------------------------------------- camera sensor model
std::atomic<int64_t> cam_stall_until_ms{0};
std::atomic<int>     cam_init_fail_count{0};
std::atomic<bool>    cam_hang_core0{false};

void handle_ctrl(const std::string &cmd) {
    log("CTRL: %s", cmd.c_str());
    double a = 0;
    if (std::sscanf(cmd.c_str(), "stall %lf", &a) == 1) cam_stall_until_ms = now_ms() + static_cast<int64_t>(a * 1000);
    else if (std::sscanf(cmd.c_str(), "camfail %lf", &a) == 1) cam_init_fail_count = static_cast<int>(a);
    else if (cmd.rfind("brownout", 0) == 0) reset(kExitBrownout, "brownout detector triggered");
    else if (cmd.rfind("panic", 0) == 0) reset(kExitPanic, "Guru Meditation (injected)");
    else if (cmd.rfind("hang", 0) == 0) cam_hang_core0 = true;
}

void wdt_loop() {
    pthread_setname_np("task_wdt");
    for (;;) {
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        const int64_t last = core0_last_block_ms.load();
        if (last > 0 && now_ms() - last > 5000) reset(kExitTaskWdt, "task watchdog: IDLE0 starved > 5 s");
    }
}

} // namespace sim

using namespace sim;

// ============================================================================================
// Arduino core
uint32_t millis() {
    static const uint64_t off = static_cast<uint64_t>(env_d("SIM_MILLIS_OFFSET", 0));
    return static_cast<uint32_t>(off + static_cast<uint64_t>(now_ms()));
}
uint32_t micros() {
    static const uint64_t off = static_cast<uint64_t>(env_d("SIM_MILLIS_OFFSET", 0)) * 1000ULL;
    return static_cast<uint32_t>(off + static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(clk::now() - t_start).count()));
}
void delay(uint32_t ms) {
    cpu_settle();
    note_block();
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    cpu_exclude();
}
void delayMicroseconds(uint32_t us) {
    cpu_settle();
    std::this_thread::sleep_for(std::chrono::microseconds(us));
    cpu_exclude();
}

void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t) {}

bool ledcAttach(uint8_t, uint32_t, uint8_t) { return true; }
bool ledcWrite(uint8_t pin, uint32_t duty) {
    if (pin == 4 && duty != g_flash_duty) { g_flash_duty = duty; log("flash LED duty=%u/255", duty); }
    return true;
}

void *ps_malloc(size_t n) {
    if (psram_used + static_cast<int64_t>(n) > psram_total) { log("ps_malloc(%zu) FAILED: PSRAM full", n); return nullptr; }
    psram_used += static_cast<int64_t>(n);
    return std::malloc(n);
}
bool psramFound() { return psram_total > 0; }

esp_reset_reason_t esp_reset_reason() {
    const std::string r = env("SIM_RESET_REASON", "POWERON");
    if (r == "BROWNOUT") return ESP_RST_BROWNOUT;
    if (r == "SW") return ESP_RST_SW;
    if (r == "PANIC") return ESP_RST_PANIC;
    if (r == "TASK_WDT") return ESP_RST_TASK_WDT;
    if (r == "EXT") return ESP_RST_EXT;
    return ESP_RST_POWERON;
}

// ---------------------------------------------------------------- HardwareSerial
HardwareSerial Serial(0);
HardwareSerial Serial2(2);
static Uart &U(int idx) { return idx == 0 ? uart0 : uart2; }

void HardwareSerial::setRxBufferSize(size_t n) { std::lock_guard<std::mutex> lk(U(index_).m); U(index_).rx_cap = std::max<size_t>(n, 256); }
void HardwareSerial::setTxBufferSize(size_t n) { std::lock_guard<std::mutex> lk(U(index_).m); U(index_).tx_cap = std::max<size_t>(n, 128); }
void HardwareSerial::begin(unsigned long baud, uint32_t, int8_t, int8_t) {
    Uart &u = U(index_);
    { std::lock_guard<std::mutex> lk(u.m); u.baud = static_cast<double>(baud); }
    if (index_ == 0 && u.pty_master < 0 && env("SIM_USB", "pty") == "pty") open_pty(u);
}
int HardwareSerial::available() {
    Uart &u = U(index_);
    std::lock_guard<std::mutex> lk(u.m);
    return static_cast<int>(u.rx.size());
}
int HardwareSerial::read() {
    Uart &u = U(index_);
    std::lock_guard<std::mutex> lk(u.m);
    if (u.rx.empty()) return -1;
    const int b = u.rx.front();
    u.rx.pop_front();
    return b;
}
size_t HardwareSerial::write(uint8_t b) { return write(&b, 1); }
size_t HardwareSerial::write(const uint8_t *buf, size_t n) {
    Uart &u = U(index_);
    cpu_settle();
    std::unique_lock<std::mutex> lk(u.m);
    for (size_t i = 0; i < n; ++i) {
        // Full TX buffer: block like the Arduino driver does (the real throughput limit)
        while (u.tx.size() >= u.tx_cap) {
            note_block();
            u.cv.wait_for(lk, std::chrono::milliseconds(5));
        }
        u.tx.push_back(buf[i]);
    }
    lk.unlock();
    cpu_exclude();
    return n;
}
size_t HardwareSerial::printf(const char *fmt, ...) {
    char b[512];
    va_list ap;
    va_start(ap, fmt);
    const int n = std::vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    return n > 0 ? write(reinterpret_cast<const uint8_t *>(b), std::min<size_t>(static_cast<size_t>(n), sizeof(b) - 1)) : 0;
}
void HardwareSerial::flush() {
    Uart &u = U(index_);
    std::unique_lock<std::mutex> lk(u.m);
    while (!u.tx.empty()) u.cv.wait_for(lk, std::chrono::milliseconds(2));
}

// ---------------------------------------------------------------- ESP
EspClass ESP;
void EspClass::restart() { reset(kExitSwRestart, "ESP.restart()"); }
uint32_t EspClass::getFreeHeap() {
    const int64_t f = heap_total - heap_used.load();
    heap_min_free = std::min(heap_min_free, f);
    return static_cast<uint32_t>(std::max<int64_t>(f, 0));
}
uint32_t EspClass::getMinFreeHeap() { getFreeHeap(); return static_cast<uint32_t>(std::max<int64_t>(heap_min_free, 0)); }
uint32_t EspClass::getFreePsram() { return static_cast<uint32_t>(std::max<int64_t>(psram_total - psram_used.load(), 0)); }

// ---------------------------------------------------------------- FreeRTOS
void vTaskDelay(TickType_t ticks) {
    cpu_settle();
    note_block();
    std::this_thread::sleep_for(std::chrono::milliseconds(std::max<TickType_t>(ticks, 1)));
    note_block();
    cpu_exclude();
}

struct TaskStart { void (*fn)(void *); void *arg; int core; std::string name; };
static void *task_entry(void *p) {
    auto *ts = static_cast<TaskStart *>(p);
    pthread_setname_np(ts->name.c_str());
    tl_core0 = (ts->core == 0);
    if (tl_core0) core0_last_block_ms = now_ms();
    cpu_exclude();
    ts->fn(ts->arg);
    delete ts;
    return nullptr;
}
BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *name, uint32_t stack, void *arg,
                                   unsigned, TaskHandle_t *handle, int core) {
    pthread_attr_t at;
    pthread_attr_init(&at);
    // Real stack size (macOS minimum is 16 KB): an overflow crashes like the ESP32's canary panic
    pthread_attr_setstacksize(&at, std::max<size_t>(stack, PTHREAD_STACK_MIN));
    pthread_t th;
    auto *ts = new TaskStart{fn, arg, core, name ? name : "task"};
    const int rc = pthread_create(&th, &at, task_entry, ts);
    pthread_attr_destroy(&at);
    if (handle) *handle = reinterpret_cast<TaskHandle_t>(th);
    if (rc == 0) pthread_detach(th);
    return rc == 0 ? pdPASS : pdFALSE;
}
SemaphoreHandle_t xSemaphoreCreateMutex() { return new std::timed_mutex(); }
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t ticks) {
    cpu_settle();
    note_block();
    const bool ok = s->try_lock_for(std::chrono::milliseconds(ticks));
    cpu_exclude();
    return ok ? pdTRUE : pdFALSE;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t s) { s->unlock(); return pdTRUE; }

// ---------------------------------------------------------------- WiFi / esp_wifi
WiFiClass WiFi;
bool WiFiClass::mode(int) { air_connect(); return true; }
bool WiFiClass::setSleep(bool) { return true; }
bool WiFiClass::disconnect() { return true; }
bool WiFiClass::setTxPower(wifi_power_t p) { tx_power_qdbm = static_cast<int>(p); log("TX power %.1f dBm", p / 4.0); return true; }
esp_err_t esp_wifi_set_ps(wifi_ps_type_t) { return ESP_OK; }
esp_err_t esp_wifi_set_promiscuous(bool) { return ESP_OK; }
esp_err_t esp_wifi_set_channel(uint8_t, wifi_second_chan_t) { return ESP_OK; }
esp_err_t esp_wifi_config_espnow_rate(wifi_interface_t, wifi_phy_rate_t r) { espnow_rate = static_cast<int>(r); log("ESP-NOW rate %d Mbps", espnow_rate); return ESP_OK; }

// ---------------------------------------------------------------- ESP-NOW
esp_err_t esp_now_init() {
    air_connect();
    if (env_d("SIM_ESPNOW_INIT_FAIL", 0) > 0 && now_ms() < env_d("SIM_ESPNOW_INIT_FAIL", 0) * 1000) return ESP_FAIL;
    now_inited = true;
    return ESP_OK;
}
esp_err_t esp_now_deinit() { now_inited = false; return ESP_OK; }
esp_err_t esp_now_set_pmk(const uint8_t *) { return ESP_OK; }
esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb) { recv_cb = cb; return ESP_OK; }
esp_err_t esp_now_register_send_cb(esp_now_send_cb_t cb) { send_cb = cb; return ESP_OK; }
esp_err_t esp_now_add_peer(const esp_now_peer_info_t *p) {
    std::lock_guard<std::mutex> lk(peers_m);
    if (peers.size() >= 20) return ESP_ERR_ESPNOW_FULL;
    std::array<uint8_t, 6> a{};
    std::memcpy(a.data(), p->peer_addr, 6);
    peers.push_back(a);
    return ESP_OK;
}
esp_err_t esp_now_del_peer(const uint8_t *addr) {
    std::lock_guard<std::mutex> lk(peers_m);
    for (auto it = peers.begin(); it != peers.end(); ++it)
        if (std::memcmp(it->data(), addr, 6) == 0) { peers.erase(it); return ESP_OK; }
    return ESP_ERR_ESPNOW_NOT_FOUND;
}
bool esp_now_is_peer_exist(const uint8_t *addr) {
    std::lock_guard<std::mutex> lk(peers_m);
    for (auto &a : peers) if (std::memcmp(a.data(), addr, 6) == 0) return true;
    return false;
}
esp_err_t esp_now_send(const uint8_t *addr, const uint8_t *data, size_t len) {
    if (!now_inited) return ESP_ERR_ESPNOW_NOT_INIT;
    if (!addr || !data || len == 0 || len > ESP_NOW_MAX_DATA_LEN) return ESP_ERR_ESPNOW_ARG;
    if (!esp_now_is_peer_exist(addr)) return ESP_ERR_ESPNOW_NOT_FOUND;
    if (tx_inflight.load() >= kTxQueueDepth) return ESP_ERR_ESPNOW_NO_MEM; // Real 8-deep TX queue
    // Power model: a weak supply (SIM_SUPPLY=weak: long battery leads / no bulk capacitor) can't hold
    // 5 V when the flash LED at full power (~250 mA) coincides with a Wi-Fi TX peak (~300 mA)
    static const bool weak_supply = env("SIM_SUPPLY", "good") == "weak";
    if (weak_supply && g_flash_duty >= 200) reset(kExitBrownout, "brownout: flash LED FULL + TX peak on weak supply");
    uint8_t pkt[16 + ESP_NOW_MAX_DATA_LEN];
    const uint32_t seq = ++tx_seq;
    pkt[0] = 'T';
    std::memcpy(pkt + 1, &seq, 4);
    std::memcpy(pkt + 5, addr, 6);
    pkt[11] = static_cast<uint8_t>(espnow_rate);
    pkt[12] = static_cast<uint8_t>(static_cast<int8_t>(tx_power_qdbm / 4));
    pkt[13] = static_cast<uint8_t>(len & 0xFF);
    pkt[14] = static_cast<uint8_t>(len >> 8);
    std::memcpy(pkt + 15, data, len);
    ++tx_inflight;
    static const bool trace = env("SIM_TRACE_ESPNOW") == "1";
    if (trace && len >= 3 && data[2] != 0x01) log("ESPNOW tx type=0x%02X len=%zu wall=%.4f", data[2], len, std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count());
    ::send(air_fd, pkt, 15 + len, 0);
    return ESP_OK;
}

// ---------------------------------------------------------------- OTA (Update)
UpdateClass Update;
static FILE *g_ota_fp = nullptr;
static size_t g_ota_size = 0, g_ota_written = 0;
bool UpdateClass::begin(size_t size) {
    log("Update.begin(%zu)", size);
    if (size == 0 || size > 1966080) return false; // min_spiffs OTA slot (1.9 MB)
    const std::string f = env("SIM_OTA_FILE", "/tmp/perabots_sim_ota.bin");
    g_ota_fp = std::fopen(f.c_str(), "wb");
    g_ota_size = size;
    g_ota_written = 0;
    return g_ota_fp != nullptr;
}
size_t UpdateClass::write(uint8_t *data, size_t len) {
    if (!g_ota_fp) return 0;
    delay(static_cast<uint32_t>(len / 64)); // Flash write time
    g_ota_written += std::fwrite(data, 1, len, g_ota_fp);
    return len;
}
bool UpdateClass::end(bool) {
    if (!g_ota_fp) return false;
    std::fclose(g_ota_fp);
    g_ota_fp = nullptr;
    log("OTA image written: %zu / %zu bytes", g_ota_written, g_ota_size);
    return g_ota_written == g_ota_size;
}
void UpdateClass::abort() { if (g_ota_fp) { std::fclose(g_ota_fp); g_ota_fp = nullptr; } }

// ---------------------------------------------------------------- Camera (OV3660 model)
static int g_cam_w = 0, g_cam_h = 0;
static std::vector<uint8_t> g_fb_buf;
static camera_fb_t g_fb{};
static int64_t g_next_frame_ms = 0;
static sensor_t g_sensor{{OV3660_PID},
                         [](sensor_t *, int) { return 0; }, [](sensor_t *, int) { return 0; },
                         [](sensor_t *, int) { return 0; }, [](sensor_t *, int) { return 0; },
                         [](sensor_t *, int) { return 0; }};

esp_err_t esp_camera_init(const camera_config_t *c) {
    std::this_thread::sleep_for(std::chrono::milliseconds(180)); // Sensor reset + SCCB config
    if (cam_init_fail_count > 0) { --cam_init_fail_count; return ESP_FAIL; }
    switch (c->frame_size) {
        case FRAMESIZE_QQVGA:   g_cam_w = 160; g_cam_h = 120; break;
        case FRAMESIZE_240X240: g_cam_w = 240; g_cam_h = 240; break;
        default:                g_cam_w = 320; g_cam_h = 240; break;
    }
    g_fb_buf.assign(static_cast<size_t>(g_cam_w * g_cam_h * 2), 0);
    g_next_frame_ms = now_ms();
    return ESP_OK;
}
esp_err_t esp_camera_deinit() { g_cam_w = g_cam_h = 0; return ESP_OK; }
sensor_t *esp_camera_sensor_get() { return &g_sensor; }
void esp_camera_fb_return(camera_fb_t *) {}

static void put565(uint8_t *p, int r, int g, int b) {
    r = std::clamp(r, 0, 255); g = std::clamp(g, 0, 255); b = std::clamp(b, 0, 255);
    const uint16_t v = static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    p[0] = static_cast<uint8_t>(v >> 8); // Big-endian, as the ESP32 camera DMA delivers it
    p[1] = static_cast<uint8_t>(v & 0xFF);
}

// SIM_CAM_FRAMES=<udp port>: frames rendered from the robot's camera in the MuJoCo arena (sim/physics/cam_bridge.py)
// arrive as one datagram each: RGB565 big-endian, exactly the sensor's DMA format at the current frame size. The
// latest one is what the sensor "sees"; with none for 0.5 s the synthetic test picture comes back.
static std::mutex g_inj_m;
static std::vector<uint8_t> g_inj_buf;
static std::atomic<int64_t> g_inj_ms{-100000};
static void start_frame_injection() {
    static bool started = false;
    if (started) return;
    started = true;
    const char *p = std::getenv("SIM_CAM_FRAMES");
    if (!p || !*p) return;
    const int port = std::atoi(p);
    std::thread([port] {
        const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        int rcv = 1 << 20;
        setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcv, sizeof rcv);
        sockaddr_in a{};
        a.sin_family = AF_INET; a.sin_port = htons(static_cast<uint16_t>(port)); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof a) != 0) { std::fprintf(stderr, "[cam] frame port %d busy\n", port); return; }
        std::vector<uint8_t> b(70000);
        for (;;) {
            const ssize_t n = ::recv(fd, b.data(), b.size(), 0);
            if (n <= 0) continue;
            std::lock_guard<std::mutex> lk(g_inj_m);
            g_inj_buf.assign(b.begin(), b.begin() + n);
            g_inj_ms = now_ms();
        }
    }).detach();
    std::fprintf(stderr, "[cam] rendered frames from udp %d\n", port);
}

camera_fb_t *esp_camera_fb_get() {
    if (g_cam_w == 0) return nullptr;
    start_frame_injection();
    if (now_ms() < cam_stall_until_ms.load()) {
        // DMA stall: the driver waits its full frame timeout, then returns NULL
        cpu_settle();
        note_block();
        std::this_thread::sleep_for(std::chrono::milliseconds(4000));
        return nullptr;
    }
    if (cam_hang_core0) { for (volatile uint64_t spin = 0;; spin = spin + 1) {} } // Busy hang on core 0 -> task WDT
    // Sensor frame rate: 25 fps at 160x120, ~15 fps at 240/320
    const int period = (g_cam_w <= 160) ? 40 : 66;
    cpu_settle();
    note_block();
    const int64_t wait = g_next_frame_ms - now_ms();
    if (wait > 0) std::this_thread::sleep_for(std::chrono::milliseconds(wait));
    g_next_frame_ms = std::max(g_next_frame_ms + period, now_ms());

    {   // a rendered frame from the arena (cam_bridge.py), if fresh and the right size
        std::lock_guard<std::mutex> lk(g_inj_m);
        if (now_ms() - g_inj_ms.load() < 500 && g_inj_buf.size() == static_cast<size_t>(g_cam_w * g_cam_h * 2)) {
            std::copy(g_inj_buf.begin(), g_inj_buf.end(), g_fb_buf.begin());
            cpu_exclude();
            g_fb = {g_fb_buf.data(), g_fb_buf.size(), static_cast<size_t>(g_cam_w), static_cast<size_t>(g_cam_h), PIXFORMAT_RGB565};
            return &g_fb;
        }
    }
    // Render a synthetic arena view: light floor, dark line, a coloured block, sensor noise
    static std::mt19937 rng(42);
    std::uniform_int_distribution<int> noise(-10, 10);
    const double t = now_ms() / 1000.0;
    const int lx = static_cast<int>(g_cam_w / 2 + std::sin(t * 0.7) * g_cam_w * 0.25);
    const int lw = std::max(4, g_cam_w / 12);
    static const int cols[4][3] = {{200, 30, 30}, {30, 170, 60}, {40, 70, 200}, {220, 200, 40}};
    const int *bc = cols[static_cast<int>(t / 5.0) % 4];
    const int bs = g_cam_w / 6;
    const int bx = static_cast<int>((std::sin(t * 0.4) * 0.35 + 0.5) * (g_cam_w - bs));
    const int by = g_cam_h / 5;
    for (int y = 0; y < g_cam_h; ++y) {
        for (int x = 0; x < g_cam_w; ++x) {
            int r = 185, g = 182, b = 170;
            if (y > g_cam_h / 3 && std::abs(x - lx) < lw) { r = g = b = 25; }
            if (x >= bx && x < bx + bs && y >= by && y < by + bs) { r = bc[0]; g = bc[1]; b = bc[2]; }
            const int n = noise(rng);
            put565(&g_fb_buf[static_cast<size_t>((y * g_cam_w + x) * 2)], r + n, g + n, b + n);
        }
    }
    cpu_exclude(); // Rendering = sensor hardware, not firmware CPU
    g_fb = {g_fb_buf.data(), g_fb_buf.size(), static_cast<size_t>(g_cam_w), static_cast<size_t>(g_cam_h), PIXFORMAT_RGB565};
    return &g_fb;
}

// The macOS JPEG encoder is part of the simulated *hardware*: it runs on its own big-stack helper
// thread so it doesn't eat into the firmware task's real (8-16 KB) stack budget.
static bool encode_jpeg_host(uint8_t *src, uint16_t w, uint16_t h, uint8_t quality, uint8_t **out, size_t *out_len);

bool fmt2jpg(uint8_t *src, size_t src_len, uint16_t w, uint16_t h, pixformat_t, uint8_t quality,
             uint8_t **out, size_t *out_len) {
    cpu_settle();
    if (src_len < static_cast<size_t>(w) * h * 2) return false;
    bool ok = false;
    std::thread enc([&] { ok = encode_jpeg_host(src, w, h, quality, out, out_len); });
    enc.join();
    cpu_exclude();
    // The ESP32's software JPEG encoder: ~1.2 us per pixel (160x120 ~ 23 ms)
    cpu_settle(static_cast<int64_t>(static_cast<double>(w) * h * 1.2 * 1000.0 * env_d("SIM_JPEG_COST", 1.0)));
    return ok;
}

static bool encode_jpeg_host(uint8_t *src, uint16_t w, uint16_t h, uint8_t quality, uint8_t **out, size_t *out_len) {
    std::vector<uint8_t> rgbx(static_cast<size_t>(w) * h * 4);
    for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i) {
        const uint16_t v = static_cast<uint16_t>((src[i * 2] << 8) | src[i * 2 + 1]);
        rgbx[i * 4 + 0] = static_cast<uint8_t>(((v >> 11) & 0x1F) * 255 / 31);
        rgbx[i * 4 + 1] = static_cast<uint8_t>(((v >> 5) & 0x3F) * 255 / 63);
        rgbx[i * 4 + 2] = static_cast<uint8_t>((v & 0x1F) * 255 / 31);
        rgbx[i * 4 + 3] = 255;
    }
    CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
    CGContextRef ctx = CGBitmapContextCreate(rgbx.data(), w, h, 8, w * 4, cs,
                                             static_cast<uint32_t>(kCGImageAlphaNoneSkipLast) | static_cast<uint32_t>(kCGBitmapByteOrder32Big));
    CGImageRef img = ctx ? CGBitmapContextCreateImage(ctx) : nullptr;
    CFMutableDataRef data = CFDataCreateMutable(nullptr, 0);
    bool ok = false;
    if (img) {
        CGImageDestinationRef dst = CGImageDestinationCreateWithData(data, CFSTR("public.jpeg"), 1, nullptr);
        const float q = quality / 100.0f;
        CFNumberRef qn = CFNumberCreate(nullptr, kCFNumberFloatType, &q);
        const void *keys[] = {kCGImageDestinationLossyCompressionQuality};
        const void *vals[] = {qn};
        CFDictionaryRef opts = CFDictionaryCreate(nullptr, keys, vals, 1, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
        CGImageDestinationAddImage(dst, img, opts);
        ok = CGImageDestinationFinalize(dst);
        CFRelease(opts); CFRelease(qn); CFRelease(dst);
    }
    if (ok) {
        const size_t n = static_cast<size_t>(CFDataGetLength(data));
        // Encoder output buffer comes from the internal heap: fail like the real board if it can't fit
        if (static_cast<int64_t>(n) + heap_used.load() > heap_total) { ok = false; log("fmt2jpg: heap exhausted"); }
        else {
            *out = static_cast<uint8_t *>(std::malloc(n));
            std::memcpy(*out, CFDataGetBytePtr(data), n);
            *out_len = n;
        }
    }
    if (img) CGImageRelease(img);
    if (ctx) CGContextRelease(ctx);
    CGColorSpaceRelease(cs);
    CFRelease(data);
    return ok;
}

// ============================================================================================
// Program entry: Arduino loopTask (8 KB on the ESP32; macOS minimum 16 KB)
static void *loop_task(void *) {
    pthread_setname_np("loopTask");
    cpu_exclude();
    setup();
    for (;;) {
        loop();
        cpu_settle();
    }
    return nullptr;
}

int main() {
    std::setvbuf(stderr, nullptr, _IOLBF, 0);
    rtc_load();
    log("boot: reset=%s cpu_slowdown=%.0fx heap=%lld KB psram=%lld KB millis_offset=%s",
        env("SIM_RESET_REASON", "POWERON").c_str(), cpu_slowdown, static_cast<long long>(heap_total / 1024),
        static_cast<long long>(psram_total / 1024), env("SIM_MILLIS_OFFSET", "0").c_str());
    if (udp_stm32_on) uart2_udp_open();
    std::thread(uart_pump).detach();
    std::thread(wdt_loop).detach();
    pthread_attr_t at;
    pthread_attr_init(&at);
    pthread_attr_setstacksize(&at, PTHREAD_STACK_MIN);
    pthread_t th;
    pthread_create(&th, &at, loop_task, nullptr);
    pthread_join(th, nullptr);
    return 0;
}
