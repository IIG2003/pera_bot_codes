// PeraBots SIL: STM32H743 hardware model running the REAL app firmware (app_main + modules) on macOS.
//
//   USART2  : 1-byte RDR, RXNE/ORE (bytes arriving while RDR is full are LOST, as on silicon),
//             RXNE interrupt delivered at register-access points, TX paced at 115200 baud.
//             Link to cam_sim over UDP (SIM_UART_PORT / SIM_UART_PEER).
//   GPIO    : QTR-8RC RC discharge (line under the sensors, IR LED on PE6), XSHUT power of 8
//             VL53L0X, K1 button (PE3), LED (PA1), PB8 SCL clocks during I2C bus recovery.
//   I2C1    : 100 kHz transaction timing; 8 VL53L0X register-map models (paging, address change,
//             SPAD NVM, ref-cal, continuous ranging every 33 ms, range status, distances).
//   IWDG1   : real timeout from PR/RLR; expiry resets the board (exit 80).
//   FLASH   : 2 MB file-backed (SIM_FLASH_FILE, survives resets); sector erase takes ~1.1 s.
//   SCB     : AIRCR SYSRESETREQ resets (exit 81). DWT CYCCNT at 480 MHz.
//   SD card : FAT32 image file (SIM_SD_IMAGE), formatted on first use; removal / write errors /
//             slow-card faults.
//   CPU     : firmware CPU time dilated SIM_CPU_SLOWDOWN x (default 4: Cortex-M7 @480 MHz vs M1).
//   Control : UDP SIM_CTRL_PORT: fault commands in, 1 Hz JSON status out.

#include "phys.h"
#include "stm32h7xx_hal.h"
#include "i2c.h"
#include "pb_platform.h"
#include "app_main.h"
#include "sd/sd_disk.h"

extern "C" {
#include "ff.h"
#include "diskio.h"
}

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

extern "C" void USART2_IRQHandler(void);
extern "C" void TIM6_DAC_IRQHandler(void);
extern "C" volatile int32_t g_enc_left, g_enc_right;
extern "C" volatile int16_t g_pwm_left, g_pwm_right;
extern "C" volatile int32_t g_pose_x_mm, g_pose_y_mm, g_heading_cdeg, g_heading_enc_cdeg;
extern "C" volatile uint8_t g_gyro_ok;
extern "C" volatile uint32_t g_loop_hz;
extern "C" volatile uint8_t g_oled_page, g_oled_on, g_oled_menu, g_joy_keys, g_run_active, g_rgb_led;
extern "C" volatile int16_t g_mot_base;
extern "C" volatile uint32_t g_vision_rx_count;
extern "C" volatile uint8_t  g_tof_mask;
extern "C" volatile uint8_t  g_mot_cmd;
extern "C" volatile uint8_t  g_mis_state, g_mis_r, g_mis_c, g_mis_visited, g_mis_blue, g_mis_green;
extern "C" volatile uint16_t g_mis_legs;
extern "C" volatile int16_t  g_mis_x, g_mis_y;
extern "C" volatile uint16_t g_tof_mm[8];
extern "C" volatile uint8_t  g_sd_state;
extern "C" volatile uint32_t g_sd_file, g_sd_bytes, g_sd_errors, g_sd_dropped, g_sd_max_write_us;
extern "C" volatile uint8_t  g_reset_cause;

uint32_t SystemCoreClock = 480000000U;

namespace {

// ============================================================================================ basics
using clk = std::chrono::steady_clock;
const clk::time_point t_start = clk::now();
uint64_t wall_us() { return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(clk::now() - t_start).count()); }

// ---- Virtual MCU clock ------------------------------------------------------------------------
// The MCU's time advances only by modelled costs (bus transfers, card/flash busy, HAL_Delay,
// firmware CPU time x SIM_CPU_SLOWDOWN) and is paced to wall time so the other boards (real-time
// processes) stay in step. If macOS stalls this process, the clock catches up in a "host lag"
// jump that is NOT counted against the firmware, so loop times / watchdog are deterministic.
std::atomic<uint64_t> g_vt{0};
uint64_t g_lag_in_loop = 0, g_lag_total = 0;
uint64_t now_us() { return g_vt.load(std::memory_order_relaxed); }
// SIM_NO_CATCHUP=1: never jump the clock to catch up with wall time (a busy host then only slows the run down;
//   results don't depend on what else the computer is doing). For runs with physics and no real-time peers.
// SIM_FAST=1: also don't wait for wall time: as fast as the host can (batch runs, training). Implies NO_CATCHUP.
const bool g_fast = std::getenv("SIM_FAST") && std::getenv("SIM_FAST")[0] == '1';
const bool g_no_catchup = g_fast || (std::getenv("SIM_NO_CATCHUP") && std::getenv("SIM_NO_CATCHUP")[0] == '1');
std::atomic<uint64_t> g_last_shim_wall{0};   // wall time of the firmware's last register / HAL call
void vt_pace() {
    if (g_no_catchup) g_last_shim_wall.store(wall_us(), std::memory_order_relaxed);
    if (g_fast) return;
    const uint64_t v = g_vt.load(), w = wall_us();
    if (g_no_catchup) {
        if (v > w + 300) {
            const auto until = t_start + std::chrono::microseconds(v - 300);
            if (v - w > 3000) std::this_thread::sleep_until(until - std::chrono::microseconds(1500));
            while (clk::now() < until) std::this_thread::yield();
        }
        return;
    }
    if (v > w + 300) {                 // Ahead of real time: wait (spin short, sleep long)
        const auto until = t_start + std::chrono::microseconds(v - 300);
        if (v - w > 3000) std::this_thread::sleep_until(until - std::chrono::microseconds(1500));
        while (clk::now() < until) std::this_thread::yield();
    } else if (w > v + 20000) {        // Host stalled us: catch up, book it as host lag
        const uint64_t j = w - v - 20000;
        g_vt.fetch_add(j);
        g_lag_in_loop += j;
        g_lag_total += j;
    }
}
void vt_advance(uint64_t us) { g_vt.fetch_add(us); vt_pace(); }

std::string env(const char *k, const char *d = "") { const char *v = std::getenv(k); return v ? v : d; }
double env_d(const char *k, double d) { const char *v = std::getenv(k); return v ? std::atof(v) : d; }

void log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void log(const char *fmt, ...) {
    std::fprintf(stderr, "[%8.3f stm32] ", static_cast<double>(now_us()) / 1e6);
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(stderr, fmt, ap);
    va_end(ap);
    std::fputc('\n', stderr);
}

uint8_t *g_flash = nullptr; // 2 MB @ 0x08000000
// Per-loop time attribution (diagnose slow loop passes)
uint64_t acc_dummy = 0;
uint64_t acc_sd_wait = 0, acc_sd_io = 0, acc_i2c = 0, acc_i2c4 = 0, acc_delay = 0;
struct AccTimer { uint64_t &acc; uint64_t t0; explicit AccTimer(uint64_t &a); ~AccTimer(); };
constexpr uint32_t kFlashBase = 0x08000000U, kFlashSize = 2U * 1024U * 1024U;

[[noreturn]] void board_reset(int code, const char *why) {
    log("RESET: %s (exit %d)", why, code);
    if (g_flash) msync(g_flash, kFlashSize, MS_SYNC);
    std::fflush(stderr);
    _exit(code);
}

// ============================================================================================ CPU dilation
const double cpu_slowdown = env_d("SIM_CPU_SLOWDOWN", 4.0);
thread_local int64_t tl_mark = -1, tl_owed = 0;
// SIM_CPU_CLOCK=wall: the firmware's run time between shim calls from the monotonic clock. For sandboxes whose thread
// CPU clock is coarse (Modal / gVisor: 10 ms ticks, which turned short firmware stretches into 0 or 20 ms at random
// and broke the timing model). Fine on a dedicated core: between two shim calls the firmware thread just runs.
int64_t thread_cpu_ns() {
    static const bool wall = std::getenv("SIM_CPU_CLOCK") && std::string(std::getenv("SIM_CPU_CLOCK")) == "wall";
    timespec ts{};
    clock_gettime(wall ? CLOCK_MONOTONIC : CLOCK_THREAD_CPUTIME_ID, &ts);
    return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}
pthread_t g_main_thread;
bool on_main() { return pthread_equal(pthread_self(), g_main_thread); }
void cpu_enter() { // Firmware ran since the last shim exit: its CPU time x slowdown is MCU time
    if (!on_main()) return;
    const int64_t n = thread_cpu_ns();
    if (tl_mark >= 0) tl_owed += static_cast<int64_t>(static_cast<double>(n - tl_mark) * cpu_slowdown);
    if (tl_owed >= 1000) {
        vt_advance(static_cast<uint64_t>(tl_owed / 1000));
        tl_owed %= 1000;
    }
}
void cpu_leave() { if (on_main()) tl_mark = thread_cpu_ns(); }

// ============================================================================================ control/status
int ctrl_fd = -1;
sockaddr_in ctrl_peer{};
bool ctrl_have_peer = false;
std::mutex fault_m;
struct Faults {
    std::array<bool, 8> tof_dead{}, tof_stall{};
    std::array<int, 8> tof_mm_override{-1, -1, -1, -1, -1, -1, -1, -1};
    bool i2c_stuck = false;
    bool sd_present = true;
    int  sd_fail_writes = 0;
    int  sd_slow_ms = 0;
    bool button = false;
    bool k2 = false;
    int  joy = 0;           // Joystick keys held (bit0 UP .. bit6 RST)
} F;

// ============================================================================================ IWDG
struct Iwdg { bool started = false; uint32_t pr = 0, rlr = 0xFFF; uint64_t last_reload = 0; double min_margin_ms = 1e9; } wd;
std::mutex wd_m;
double iwdg_timeout_ms() { return (wd.rlr + 1.0) * static_cast<double>(4U << wd.pr) / 32.0; } // LSI 32 kHz
void iwdg_reload() {
    std::lock_guard<std::mutex> lk(wd_m);
    const uint64_t n = now_us();
    if (wd.started) wd.min_margin_ms = std::min(wd.min_margin_ms, iwdg_timeout_ms() - (n - wd.last_reload) / 1000.0);
    wd.last_reload = n;
}
void iwdg_check() {
    std::lock_guard<std::mutex> lk(wd_m);
    if (wd.started && (now_us() - wd.last_reload) / 1000.0 > iwdg_timeout_ms())
        board_reset(80, "IWDG1 timeout (loop starved the watchdog)");
}

// ============================================================================================ USART2
int uart_fd = -1;
sockaddr_in uart_peer{};
std::mutex uart_m;
std::deque<std::pair<uint64_t, uint8_t>> rx_pending; // due time, byte
uint64_t rx_last_due = 0;
struct Usart {
    uint32_t cr1 = 0;
    uint8_t rdr = 0;
    bool rxne = false, ore = false;
    std::deque<uint8_t> tx;
    uint64_t tx_next = 0;
    uint64_t ore_count = 0, rx_count = 0, tx_count = 0, irq_count = 0;
} us2;
bool irq_global = true, in_irq = false;
uint32_t nvic_iser[8] = {};   // NVIC enable bits (ISER is write-1-to-set on silicon)
constexpr uint64_t kByteUs = 87; // 10 bits @ 115200

bool rx_irq_enabled() {
    return irq_global && (us2.cr1 & USART_CR1_RXNEIE_RXFNEIE) && (nvic_iser[USART2_IRQn >> 5] & (1U << (USART2_IRQn & 31)));
}

void uart_rx_thread() {
#ifdef __APPLE__
    pthread_setname_np("usart2_rx");
#else
    pthread_setname_np(pthread_self(), "usart2_rx");
#endif
    uint8_t b[2048];
    for (;;) {
        const ssize_t n = ::recv(uart_fd, b, sizeof(b), 0);
        if (n <= 0) continue;
        std::lock_guard<std::mutex> lk(uart_m);
        uint64_t t = std::max(now_us(), rx_last_due);
        for (ssize_t i = 0; i < n; ++i) { t += kByteUs; rx_pending.emplace_back(t, b[i]); }
        rx_last_due = t;
    }
}

void uart_poll() {
    const uint64_t n = now_us();
    // TX: bytes leave the shift register at 115200 baud
    uint8_t out[512];
    size_t k = 0;
    if (!us2.tx.empty() && us2.tx_next + kByteUs < n && us2.tx_next < n - 10 * kByteUs) us2.tx_next = n - kByteUs;
    while (!us2.tx.empty() && us2.tx_next <= n && k < sizeof(out)) {
        out[k++] = us2.tx.front();
        us2.tx.pop_front();
        us2.tx_next += kByteUs;
    }
    if (k && uart_fd >= 0) { ::sendto(uart_fd, out, k, 0, reinterpret_cast<sockaddr *>(&uart_peer), sizeof(uart_peer)); us2.tx_count += k; }
    // RX: one byte at a time into the 1-byte RDR; RXNE interrupt runs per byte
    if (in_irq) return;
    // The USART IRQ is LEVEL-triggered: a byte (or ORE) already pending when the interrupt gets
    // enabled must fire it right away (a byte that arrived between RE and RXNEIE used to wedge RX)
    if ((us2.rxne || us2.ore) && rx_irq_enabled()) {
        in_irq = true;
        ++us2.irq_count;
        USART2_IRQHandler();
        in_irq = false;
    }
    for (;;) {
        uint8_t b;
        {
            std::lock_guard<std::mutex> lk(uart_m);
            if (rx_pending.empty() || rx_pending.front().first > n) break;
            b = rx_pending.front().second;
            rx_pending.pop_front();
        }
        if (!(us2.cr1 & USART_CR1_RE)) continue;
        if (us2.rxne) { us2.ore = true; ++us2.ore_count; continue; } // Lost: RDR still full (overrun)
        us2.rdr = b;
        us2.rxne = true;
        ++us2.rx_count;
        if (rx_irq_enabled()) {
            in_irq = true;
            ++us2.irq_count;
            USART2_IRQHandler();
            in_irq = false;
        }
    }
}

// ============================================================================================ GPIO + sensors
struct Port { uint32_t moder = 0, otyper = 0, pupdr = 0, odr = 0; };
Port ports[5]; // A..E
std::mt19937 rng(11);

// QTR-8RC: D1=PC0 D2=PC2 D3=PA0 D4=PA2 D5=PA4 D6=PA6 D7=PC4 D8=PB0
const int kQtrPort[8] = {2, 2, 0, 0, 0, 0, 2, 1};
const int kQtrPin[8]  = {0, 2, 0, 2, 4, 6, 4, 0};
uint64_t qtr_discharge_start[8] = {};
// XSHUT: PB2 PE8 PE10 PE12 PE14 PB10 PB12 PB14
const int kXsPort[8] = {1, 4, 4, 4, 4, 1, 1, 1};
const int kXsPin[8]  = {2, 8, 10, 12, 14, 10, 12, 14};
uint64_t led_toggles = 0;
int scl_edges = 0;

bool phys_on();   // MuJoCo physics active (defined with the drive train below)

double qtr_decay_us(int i) {
    const bool ir = ports[4].odr & (1U << 6);
    if (!ir) return 2700.0; // No IR emitted: nothing reflects -> every channel times out
    if (phys_on())          // MuJoCo: brightness of the floor under each sensor (D1 = robot's left)
        return 180.0 + (1.0 - phys::qtr_reflect(i)) * 1700.0 + std::uniform_real_distribution<double>(-25, 25)(rng);
    const double t = now_us() / 1e6;
    const double c = 3.5 + 2.6 * std::sin(0.5 * t);
    const double black = std::exp(-0.5 * std::pow((i - c) / 0.8, 2.0));
    return 180.0 + black * 1700.0 + std::uniform_real_distribution<double>(-25, 25)(rng);
}

uint32_t gpio_idr(int p) {
    const Port &P = ports[p];
    uint32_t v = P.odr;
    for (int pin = 0; pin < 16; ++pin) {
        const uint32_t mode = (P.moder >> (pin * 2)) & 3U;
        if (mode != 0) continue;
        const uint32_t pull = (P.pupdr >> (pin * 2)) & 3U;
        bool level = (pull == 1);
        for (int i = 0; i < 8; ++i)
            if (kQtrPort[i] == p && kQtrPin[i] == pin)
                level = (now_us() - qtr_discharge_start[i]) < qtr_decay_us(i);
        if (p == 4 && pin == 3) level = !F.button; // K1: pull-up, pressed = low
        if (p == 2 && pin == 5) level = !F.k2;     // K2 (PC5): pull-up, pressed = low
        // 5-way joystick (COM = GND): UP PB15, DWN PB13, LFT PB11, RHT PE15, MID PE13, SET PE11, RST PE9
        static constexpr int kJoyPort[7] = {1, 1, 1, 4, 4, 4, 4}, kJoyPin[7] = {15, 13, 11, 15, 13, 11, 9};
        for (int k = 0; k < 7; ++k)
            if (p == kJoyPort[k] && pin == kJoyPin[k] && ((F.joy >> k) & 1)) level = false;
        v = level ? (v | (1U << pin)) : (v & ~(1U << pin));
    }
    return v;
}

// ---- VL53L0X model ----------------------------------------------------------------------------
struct Vl53 {
    bool powered = false;
    uint64_t boot_ready = 0;
    uint8_t addr = 0x29;
    std::map<uint8_t, std::array<uint8_t, 256>> pages;
    bool ranging = false, single = false;
    uint64_t next_sample = 0;
    uint8_t int_status = 0;
    uint8_t res[12] = {};
    void reset() {
        pages.clear();
        auto &p0 = pages[0];
        p0.fill(0);
        p0[0xC0] = 0xEE; p0[0xC1] = 0xAA; p0[0xC2] = 0x10; p0[0x84] = 0x01; p0[0x01] = 0xFF;
        p0[0x50] = 6; p0[0x70] = 4; p0[0x46] = 0x2A; p0[0x51] = 0x01; p0[0x52] = 0x0A; p0[0x71] = 0x02; p0[0x72] = 0x20;
        for (int k = 0xB0; k <= 0xB5; ++k) p0[k] = 0xFF;
        pages[1].fill(0);
        pages[1][0x91] = 0x3C;          // stop_variable
        pages[7].fill(0);
        pages[7][0x92] = 0x85;          // SPAD NVM: aperture, count 5
        pages[6].fill(0);
        addr = 0x29; ranging = single = false; int_status = 0;
    }
    uint8_t page() { return pages[0][0xFF]; }
};
std::array<Vl53, 8> tof;

bool xshut_high(int i) {
    const Port &P = ports[kXsPort[i]];
    const uint32_t mode = (P.moder >> (kXsPin[i] * 2)) & 3U;
    if (mode == 0) return true;                       // Released input: module pull-up
    return (P.odr >> kXsPin[i]) & 1U;                 // Open-drain: 1 = released
}
void tof_update_power() {
    for (int i = 0; i < 8; ++i) {
        const bool on = xshut_high(i);
        if (on && !tof[i].powered) { tof[i].reset(); tof[i].boot_ready = now_us() + 1200; }
        tof[i].powered = on;
    }
}
int tof_distance(int i) {
    std::lock_guard<std::mutex> lk(fault_m);
    if (F.tof_mm_override[i] >= 0) return F.tof_mm_override[i];
    if (phys_on()) return std::max(1, phys::tof_mm(i) + std::uniform_int_distribution<int>(-3, 3)(rng));
    static const int base[8] = {120, 300, 450, 2400, 800, 260, 15, 2600}; // T7: object almost touching
    const double t = now_us() / 1e6;
    return std::max(1, base[i] + static_cast<int>(40 * std::sin(0.3 * t + i)) + std::uniform_int_distribution<int>(-3, 3)(rng));
}
void tof_tick(int i) {
    Vl53 &d = tof[i];
    const uint64_t n = now_us();
    bool stalled;
    { std::lock_guard<std::mutex> lk(fault_m); stalled = F.tof_stall[i]; }
    if (d.single && n >= d.next_sample) { d.int_status = 0x04; d.single = false; }
    if (d.ranging && !stalled && n >= d.next_sample) {
        const int mm = tof_distance(i);
        const bool valid = mm <= 2000;
        d.res[0] = static_cast<uint8_t>((valid ? 11 : 6) << 3);
        const int out = valid ? mm : 8190;
        d.res[10] = static_cast<uint8_t>(out >> 8);
        d.res[11] = static_cast<uint8_t>(out & 0xFF);
        d.int_status = 0x04;
        d.next_sample = std::max(d.next_sample + 33000, n);
    }
}
uint8_t tof_read(int i, uint8_t reg) {
    Vl53 &d = tof[i];
    tof_tick(i);
    const uint8_t pg = d.page();
    if (reg == 0xFF) return pg;
    if (pg == 0) {
        if (reg == 0x13) return d.int_status;
        if (reg >= 0x14 && reg <= 0x1F) return d.res[reg - 0x14];
    }
    if (pg == 7 && reg == 0x83) return 0x10; // NVM read ready
    return d.pages[pg][reg];
}
void tof_write(int i, uint8_t reg, uint8_t v) {
    Vl53 &d = tof[i];
    if (reg == 0xFF) { d.pages[0][0xFF] = v; d.pages[v]; return; }
    const uint8_t pg = d.page();
    d.pages[pg][reg] = v;
    if (pg != 0) return;
    if (reg == 0x8A) d.addr = v & 0x7F;
    if (reg == 0x0B && (v & 1)) d.int_status = 0;
    if (reg == 0x00) {
        if (v == 0x02) { d.ranging = true; d.next_sample = now_us() + 33000; }
        else if (v & 0x01) { d.single = true; d.next_sample = now_us() + 2000; }
        else d.ranging = false;
    }
}

// ============================================================================================ flash
void flash_open() {
    const std::string f = env("SIM_FLASH_FILE", "/tmp/perabots_sim_flash.bin");
    const int fd = ::open(f.c_str(), O_RDWR | O_CREAT, 0644);
    struct stat st{};
    fstat(fd, &st);
    const bool fresh = st.st_size != static_cast<off_t>(kFlashSize);
    if (fresh) ftruncate(fd, kFlashSize);
    g_flash = static_cast<uint8_t *>(mmap(nullptr, kFlashSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
    if (fresh) std::memset(g_flash, 0xFF, kFlashSize);
    ::close(fd);
}
void busy_wait_us(uint64_t us);

// ============================================================================================ drive train
// TB6612FNG + 2x N20 model: PWM duty (TIM4 CCR3/CCR4) and IN1/IN2 (PD8..PD11, STBY PD12) set a
// target wheel speed; first-order response (tau 80 ms, coasts down when IN1=IN2=0); quadrature
// encoder counters TIM8 (left) / TIM1 (right) at 1400 ticks/rev. Right motor 4 % weaker, as real
// N20s never match (makes odometry curve like the real robot).
constexpr double kMaxTicksPerS = phys::kMaxTicksPerS;  // ~28 cm/s on a 44 mm wheel (motor_ui.py figure)
double wheel_tps[2] = {0, 0}, wheel_ticks[2] = {0, 0};
// Ground truth: the REAL robot differs from what the firmware assumes (43 mm wheel, 139 mm track) - the real wheel
// is 43.8 mm (nominal 43), and turns scrub 3 % (tyres slip sideways), so encoder-only heading over-reads turns.
constexpr double kTicksPerRev = phys::kTicksPerRev;   // the true wheel / track / scrub live in phys.h
constexpr double kPiD = 3.14159265358979;
double gt_x = 0, gt_y = 0, gt_hd = 90.0;   // mm, mm, deg (starts facing +Y like the firmware)
double gt_yaw_dps = 0;
uint64_t phys_last_us = 0;
uint32_t tim4_ccr3 = 0, tim4_ccr4 = 0, tim4_arr = 11999;
bool tim6_on = false, tim6_uie = false, tim6_uif = false;
uint64_t tim6_next_us = 0;
int32_t enc_offset[2] = {0, 0};
uint64_t tim6_irqs = 0;

// MuJoCo physics on (SIM_PHYS=1, see phys.h)? Initialised on first use.
bool phys_on() {
    // loading + compiling the MuJoCo model takes > 2 s on slower (cloud) cores: tell the spin backstop (wdt_thread)
    // the firmware is not hung, before and after, or it pushes the clock and the watchdog fires during the load
    static const bool on = [] {
        g_last_shim_wall.store(wall_us(), std::memory_order_relaxed);
        const bool ok = phys::init();
        g_last_shim_wall.store(wall_us(), std::memory_order_relaxed);
        return ok;
    }();
    return on;
}

void drive_physics() {
    const uint64_t n = now_us();
    if (phys_last_us == 0) { phys_last_us = n; return; }
    const double dt = (n - phys_last_us) / 1e6;
    if (dt < 50e-6) return;
    phys_last_us = n;
    // The firmware's pins -> wheel command: one decoder for both models (phys.h)
    const phys::DriveCmd cmd = phys::decode_drive(ports[3].odr, tim4_ccr3, tim4_ccr4, tim4_arr);
    if (phys_on()) {                    // MuJoCo: wheels, pose and yaw rate come from the physics
        static const double t_origin = n / 1e6;
        phys::step_to(n / 1e6 - t_origin, cmd);
        for (int w = 0; w < 2; ++w) {
            wheel_ticks[w] = phys::wheel_angle(w) / (2.0 * kPiD) * kTicksPerRev;
            wheel_tps[w] = phys::wheel_omega(w) / (2.0 * kPiD) * kTicksPerRev;
        }
        gt_yaw_dps = phys::yaw_rate_dps();
        phys::pose_fw(gt_x, gt_y, gt_hd);
        return;
    }
    phys::kinematic_step(wheel_tps, wheel_ticks, cmd, dt);
    phys::kinematic_pose(gt_x, gt_y, gt_hd, gt_yaw_dps, wheel_tps, dt);
}

// ---- MPU-6050 on I2C4: gyro Z into a 1 KB FIFO at 200 Hz (bias ~0.53 deg/s + noise), like the chip
struct Mpu {
    uint8_t reg[128] = {};
    std::deque<uint8_t> fifo;
    bool fifo_en = false, zg_en = false, dead = false;
    uint64_t next_sample_us = 0;
    double bias_lsb = 35.0;
} mpu;
void mpu_tick() {
    drive_physics();
    const uint64_t n = now_us();
    if (mpu.next_sample_us == 0) mpu.next_sample_us = n;
    std::normal_distribution<double> noise(0.0, 3.0);
    while (mpu.next_sample_us <= n) {
        mpu.next_sample_us += 5000;
        if (!(mpu.fifo_en && mpu.zg_en)) continue;
        mpu.bias_lsb += 0.0005;  // Slow thermal drift
        const double lsb = gt_yaw_dps * 65.5 + mpu.bias_lsb + noise(rng);
        const int16_t raw = static_cast<int16_t>(std::clamp(std::lround(lsb), -32768L, 32767L));
        // SIM_IMU=9250: the spare MPU-9250/6500 (512 B FIFO, WHO_AM_I 0x71); default the robot's MPU-6050 (1 KB)
        static const bool imu9250 = std::getenv("SIM_IMU") && std::string(std::getenv("SIM_IMU")) == "9250";
        if (mpu.fifo.size() >= (imu9250 ? 512U : 1024U)) { mpu.reg[0x3A] |= 0x10; continue; }   // FIFO overflow
        mpu.fifo.push_back(static_cast<uint8_t>(static_cast<uint16_t>(raw) >> 8));
        mpu.fifo.push_back(static_cast<uint8_t>(raw & 0xFF));
    }
}
uint8_t mpu_read(uint8_t r) {
    mpu_tick();
    if (r == 0x75) return (std::getenv("SIM_IMU") && std::string(std::getenv("SIM_IMU")) == "9250") ? 0x71 : 0x68;   // WHO_AM_I
    if (r == 0x72) return static_cast<uint8_t>(mpu.fifo.size() >> 8);
    if (r == 0x73) return static_cast<uint8_t>(mpu.fifo.size() & 0xFF);
    if (r == 0x74) { if (mpu.fifo.empty()) return 0; const uint8_t b = mpu.fifo.front(); mpu.fifo.pop_front(); return b; }
    return mpu.reg[r & 0x7F];
}
void mpu_write(uint8_t r, uint8_t v) {
    mpu_tick();
    mpu.reg[r & 0x7F] = v;
    if (r == 0x6A) { if (v & 0x04) mpu.fifo.clear(); mpu.fifo_en = v & 0x40; }
    if (r == 0x23) mpu.zg_en = v & 0x10;
    if (r == 0x6B && (v & 0x80)) { mpu.fifo.clear(); mpu.fifo_en = mpu.zg_en = false; }
}

// ---- SSD1306 128x64 OLED on I2C4 (0x3C): command parser + 1 KB GDDRAM, page addressing ------
struct Oled {
    uint8_t ram[8][128] = {};
    int page = 0, col = 0, args_left = 0;
    bool on = false, pump = false, dead = false, dirty = false;
    uint64_t writes = 0, cmds = 0;
} oled;
void oled_cmd(uint8_t c) {
    ++oled.cmds;
    if (oled.args_left > 0) { --oled.args_left; return; }
    if (c >= 0xB0 && c <= 0xB7) oled.page = c & 7;
    else if (c <= 0x0F) oled.col = (oled.col & 0xF0) | c;
    else if (c >= 0x10 && c <= 0x1F) oled.col = (oled.col & 0x0F) | ((c & 0x0F) << 4);
    else if (c == 0xAF) { oled.on = true; oled.dirty = true; }
    else if (c == 0xAE) { oled.on = false; oled.dirty = true; }
    else if (c == 0x8D) { oled.args_left = 1; oled.pump = true; }
    else if (c == 0x21 || c == 0x22) oled.args_left = 2;
    else if (c == 0xD5 || c == 0xA8 || c == 0xD3 || c == 0x20 || c == 0xDA || c == 0x81 || c == 0xD9 || c == 0xDB) oled.args_left = 1;
}
void oled_data(uint8_t d) {
    oled.ram[oled.page][oled.col & 127] = d;
    oled.col = (oled.col + 1) & 127;          // Page addressing: wraps within the page
    ++oled.writes;
    oled.dirty = true;
}
// SIM_OLED_FILE: ASCII picture of the panel (what the robot's screen shows), rewritten when changed
void oled_dump() {
    static const std::string f = env("SIM_OLED_FILE");
    if (f.empty() || !oled.dirty) return;
    oled.dirty = false;
    std::string out;
    out.reserve(140 * 66);
    out += oled.on ? "+--------------------------------------------------------------------------------------------------------------------------------+\n"
                   : "+------------------------------------------------------- DISPLAY OFF ------------------------------------------------------------+\n";
    for (int y = 0; y < 64; ++y) {
        out += '|';
        for (int x = 0; x < 128; ++x) out += (oled.on && (oled.ram[y >> 3][x] >> (y & 7) & 1)) ? (y < 16 ? '%' : '#') : ' ';
        out += "|\n";
    }
    out += "+--------------------------------------------------------------------------------------------------------------------------------+\n";
    const std::string tmp = f + ".tmp";
    if (FILE *fp = std::fopen(tmp.c_str(), "w")) { std::fwrite(out.data(), 1, out.size(), fp); std::fclose(fp); std::rename(tmp.c_str(), f.c_str()); }
}

// ============================================================================================ register file
std::map<uint32_t, uint32_t> regs;
uint32_t rcc_rsr = 0;
uint32_t flash_cr1 = FLASH_CR_LOCK;

void poll();

int port_of(uint32_t a) { return static_cast<int>((a - 0x58020000U) >> 10); }

} // namespace

// ---------------------------------------------------------------- peripheral instances (real addresses)
#define U(o) PbReg{0x40004400U + (o)}
USART_TypeDef pbsim_USART2{U(0x00), U(0x04), U(0x08), U(0x0C), U(0x10), U(0x14), U(0x18), U(0x1C), U(0x20), U(0x24), U(0x28), U(0x2C)};
#undef U
#define G(b) GPIO_TypeDef{PbReg{b}, PbReg{b + 4}, PbReg{b + 8}, PbReg{b + 0xC}, PbReg{b + 0x10}, PbReg{b + 0x14}, PbReg{b + 0x18}, PbReg{b + 0x1C}, {PbReg{b + 0x20}, PbReg{b + 0x24}}}
GPIO_TypeDef pbsim_GPIOA = G(0x58020000U), pbsim_GPIOB = G(0x58020400U), pbsim_GPIOC = G(0x58020800U),
             pbsim_GPIOD = G(0x58020C00U), pbsim_GPIOE = G(0x58021000U);
#undef G
RCC_TypeDef    pbsim_RCC{PbReg{0x580244D0U}, PbReg{0x580244E0U}, PbReg{0x580244E8U}};
IWDG_TypeDef   pbsim_IWDG1{PbReg{0x58004800U}, PbReg{0x58004804U}, PbReg{0x58004808U}, PbReg{0x5800480CU}, PbReg{0x58004810U}};
FLASH_TypeDef  pbsim_FLASH{PbReg{0x52002004U}, PbReg{0x5200200CU}, PbReg{0x52002010U}, PbReg{0x52002014U}};
SCB_Type       pbsim_SCB{PbReg{0xE000ED0CU}, PbReg{0xE000ED14U}, PbReg{0xE000EF5CU}};
DWT_Type       pbsim_DWT{PbReg{0xE0001000U}, PbReg{0xE0001004U}, PbReg{0xE0001FB0U}};
CoreDebug_Type pbsim_CoreDebug{PbReg{0xE000EDFCU}};
NVIC_Type      pbsim_NVIC{};
#define T(b) TIM_TypeDef{PbReg{b}, PbReg{b + 0x04}, PbReg{b + 0x08}, PbReg{b + 0x0C}, PbReg{b + 0x10}, PbReg{b + 0x14}, \
                         PbReg{b + 0x18}, PbReg{b + 0x1C}, PbReg{b + 0x20}, PbReg{b + 0x24}, PbReg{b + 0x28}, PbReg{b + 0x2C}, \
                         PbReg{b + 0x30}, PbReg{b + 0x34}, PbReg{b + 0x38}, PbReg{b + 0x3C}, PbReg{b + 0x40}, PbReg{b + 0x44}}
TIM_TypeDef pbsim_TIM1 = T(0x40010000U), pbsim_TIM2 = T(0x40000000U), pbsim_TIM3 = T(0x40000400U), pbsim_TIM4 = T(0x40000800U), pbsim_TIM6 = T(0x40001000U), pbsim_TIM8 = T(0x40010400U);
#undef T
I2C_TypeDef pbsim_I2C1{1}, pbsim_I2C4{4};
I2C_HandleTypeDef hi2c1{I2C1, {}, 0};

extern "C" uint32_t pbsim_reg_read(uint32_t a) {
    cpu_enter();
    poll();
    uint32_t v = 0;
    if (a >= 0x40004400U && a < 0x40004430U) {
        switch (a & 0xFF) {
            case 0x00: v = us2.cr1; break;
            case 0x1C: v = (us2.rxne ? USART_ISR_RXNE_RXFNE : 0) | (us2.ore ? USART_ISR_ORE : 0) |
                           (us2.tx.size() < 2 ? USART_ISR_TXE_TXFNF : 0) | (us2.tx.empty() ? USART_ISR_TC : 0); break;
            case 0x24: v = us2.rdr; us2.rxne = false; break;
            default:   v = regs[a];
        }
    } else if (a >= 0x58020000U && a < 0x58021400U) {
        const int p = port_of(a);
        switch (a & 0x3FF) {
            case 0x00: v = ports[p].moder; break;
            case 0x04: v = ports[p].otyper; break;
            case 0x0C: v = ports[p].pupdr; break;
            case 0x10: v = gpio_idr(p); break;
            case 0x14: v = ports[p].odr; break;
            default:   v = regs[a];
        }
    } else if (a == 0x580244D0U) v = rcc_rsr;
    else if (a == 0x5800480CU) v = 0;                                       // IWDG SR: updates done
    else if (a == 0x5200200CU) v = flash_cr1;
    else if (a == 0x52002010U) v = 0;                                       // FLASH SR1: not busy
    else if (a == 0xE0001004U) v = static_cast<uint32_t>(now_us() * 480ULL); // DWT CYCCNT @ 480 MHz
    else if (a == 0x40010424U || a == 0x40010024U) {                        // TIM8 / TIM1 CNT (encoders)
        drive_physics();
        const int w = (a == 0x40010424U) ? 0 : 1;
        v = static_cast<uint32_t>(static_cast<int32_t>(std::llround(wheel_ticks[w])) - enc_offset[w]) & 0xFFFFU;
    }
    else if (a == 0x40001010U) v = tim6_uif ? TIM_SR_UIF : 0U;               // TIM6 SR
    else if (a == 0xE000ED14U) v = 0;                                       // SCB CCR: D-cache off (sim)
    else v = regs[a];
    cpu_leave();
    return v;
}

extern "C" void pbsim_reg_write(uint32_t a, uint32_t v) {
    cpu_enter();
    poll();
    if (a >= 0x40004400U && a < 0x40004430U) {
        switch (a & 0xFF) {
            case 0x00: us2.cr1 = v; break;
            case 0x20: if (v & USART_ICR_ORECF) us2.ore = false; break;
            case 0x28:
                if (us2.tx.empty()) us2.tx_next = std::max(now_us(), us2.tx_next) + kByteUs;
                us2.tx.push_back(static_cast<uint8_t>(v));
                break;
            default: regs[a] = v;
        }
    } else if (a >= 0x58020000U && a < 0x58021400U) {
        const int p = port_of(a);
        Port &P = ports[p];
        switch (a & 0x3FF) {
            case 0x00: {
                for (int i = 0; i < 8; ++i) {   // QTR pin output -> input: capacitor starts discharging
                    if (kQtrPort[i] != p) continue;
                    const uint32_t was = (P.moder >> (kQtrPin[i] * 2)) & 3U, now = (v >> (kQtrPin[i] * 2)) & 3U;
                    if (was == 1 && now == 0) qtr_discharge_start[i] = now_us();
                }
                P.moder = v;
                break;
            }
            case 0x04: P.otyper = v; break;
            case 0x0C: P.pupdr = v; break;
            case 0x14: {
                if (p == 0 && ((P.odr ^ v) & 2U)) ++led_toggles;
                P.odr = v;
                break;
            }
            case 0x18: {
                const uint32_t old = P.odr;
                P.odr = (P.odr | (v & 0xFFFFU)) & ~(v >> 16);
                if (p == 0 && ((old ^ P.odr) & 2U)) ++led_toggles;
                if (p == 1 && (old & 0x100U) && !(P.odr & 0x100U)) ++scl_edges; // PB8 falling edge
                break;
            }
            default: regs[a] = v;
        }
        tof_update_power();
    } else if (a == 0x580244D0U) { if (v & RCC_RSR_RMVF) rcc_rsr = 0; }
    else if (a == 0x4000083CU) { drive_physics(); tim4_ccr3 = v; }              // TIM4 CCR3 (PWMA)
    else if (a == 0x40000840U) { drive_physics(); tim4_ccr4 = v; }              // TIM4 CCR4 (PWMB)
    else if (a == 0x4000082CU) tim4_arr = v;
    // servo pulses (us at 1 MHz): TIM3 CCR1 Lift, CCR2 Grip, TIM2 CCR2 CamTilt, CCR1 CamPan -> the arm / mast joints
    else if (a == 0x40000434U) { regs[a] = v; phys::set_servo_us(0, v); }
    else if (a == 0x40000438U) { regs[a] = v; phys::set_servo_us(1, v); }
    else if (a == 0x40000038U) { regs[a] = v; phys::set_servo_us(2, v); }
    else if (a == 0x40000034U) { regs[a] = v; phys::set_servo_us(3, v); }
    else if (a == 0x40010424U || a == 0x40010024U) {                            // Encoder CNT write
        const int w = (a == 0x40010424U) ? 0 : 1;
        enc_offset[w] = static_cast<int32_t>(std::llround(wheel_ticks[w])) - static_cast<int32_t>(v);
    }
    else if (a == 0x40001000U) { tim6_on = v & TIM_CR1_CEN; tim6_next_us = now_us() + 1000; }
    else if (a == 0x4000100CU) tim6_uie = v & TIM_DIER_UIE;
    else if (a == 0x40001010U) { if (!(v & TIM_SR_UIF)) tim6_uif = false; }
    else if (a == 0x58004800U) {
        if (v == 0xCCCCU) { std::lock_guard<std::mutex> lk(wd_m); wd.started = true; wd.last_reload = now_us(); }
        else if (v == 0xAAAAU) iwdg_reload();
    } else if (a == 0x58004804U) { std::lock_guard<std::mutex> lk(wd_m); wd.pr = v & 7U; }
    else if (a == 0x58004808U) { std::lock_guard<std::mutex> lk(wd_m); wd.rlr = v & 0xFFFU; }
    else if (a == 0x5200200CU) {
        flash_cr1 = v;
        if ((v & FLASH_CR_START) && (v & FLASH_CR_SER)) { // Bank 1 sector erase (OTA RAM copy)
            const uint32_t s = (v >> FLASH_CR_SNB_Pos) & 7U;
            busy_wait_us(1100000);
            std::memset(g_flash + s * 128U * 1024U, 0xFF, 128U * 1024U);
            flash_cr1 &= ~FLASH_CR_START;
        }
    } else if (a == 0xE000ED0CU) {
        if ((v >> 16) == 0x5FAU && (v & SCB_AIRCR_SYSRESETREQ_Msk)) board_reset(81, "SYSRESETREQ");
    } else regs[a] = v;
    cpu_leave();
}

extern "C" void pbsim_irq_enable(int en) { irq_global = en != 0; }
extern "C" volatile uint8_t *pbsim_flash_ptr(uint32_t addr) {
    if (addr < kFlashBase || addr >= kFlashBase + kFlashSize) { log("flash_ptr(0x%08X) out of range", addr); board_reset(82, "bus fault"); }
    return g_flash + (addr - kFlashBase);
}

// ============================================================================================ HAL
extern "C" uint32_t HAL_GetTick(void) {
    // Firmware often spins on HAL_GetTick() alone (e.g. waiting for an IRQ-filled ring buffer):
    // MCU time must keep running and interrupts must keep arriving, as on real hardware.
    cpu_enter();
    poll();
    cpu_leave();
    static const uint64_t off = static_cast<uint64_t>(env_d("SIM_MILLIS_OFFSET", 0));
    return static_cast<uint32_t>(off + now_us() / 1000ULL);
}
extern "C" void HAL_IncTick(void) {}
namespace { void busy_wait_us(uint64_t us) {
    // Advance MCU time in 50 us steps, servicing UART / watchdog / control in between
    const uint64_t end = now_us() + us;
    while (now_us() < end) {
        poll();
        vt_advance(std::min<uint64_t>(50, end - now_us()));
    }
} }
extern "C" void HAL_Delay(uint32_t ms) { cpu_enter(); AccTimer at(acc_delay); busy_wait_us(static_cast<uint64_t>(ms) * 1000ULL + 1000ULL); cpu_leave(); }

extern "C" void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init) {
    const int p = port_of(port->MODER.addr);
    for (int pin = 0; pin < 16; ++pin) {
        if (!(init->Pin & (1U << pin))) continue;
        const uint32_t mode = (init->Mode & 0x3U);
        ports[p].moder = (ports[p].moder & ~(3U << (pin * 2))) | (mode << (pin * 2));
        if (init->Mode & 0x10U) ports[p].otyper |= (1U << pin); else ports[p].otyper &= ~(1U << pin);
        ports[p].pupdr = (ports[p].pupdr & ~(3U << (pin * 2))) | ((init->Pull & 3U) << (pin * 2));
    }
    tof_update_power();
}
extern "C" void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s) {
    port->BSRR = (s == GPIO_PIN_SET) ? pin : (static_cast<uint32_t>(pin) << 16);
}
extern "C" void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin) { port->ODR = static_cast<uint32_t>(port->ODR) ^ pin; }

namespace {
// I2C1 @ 100 kHz: ~90 us per byte incl. ACK; address + register byte + data
HAL_StatusTypeDef i2c_xfer(I2C_HandleTypeDef *h, uint16_t dev8, uint8_t reg, uint8_t *data, uint16_t n, bool rd, uint32_t timeout) {
    cpu_enter();
    AccTimer at(acc_i2c);
    AccTimer at4(h && h->Instance == I2C4 ? acc_i2c4 : acc_dummy);
    if (h && h->Instance == I2C4) {                 // Aux bus @ 400 kHz (~25 us/byte): MPU-6050 0x68 + SSD1306 0x3C
        const uint8_t a7 = static_cast<uint8_t>(dev8 >> 1);
        bool mdead, odead;
        { std::lock_guard<std::mutex> lk(fault_m); mdead = mpu.dead; odead = oled.dead; }
        if (a7 == 0x3C && !odead && !rd) {
            busy_wait_us(25ULL * (3U + n));
            for (uint16_t k = 0; k < n; ++k) { if (reg == 0x40) oled_data(data[k]); else oled_cmd(data[k]); }
            cpu_leave();
            return HAL_OK;
        }
        if (mdead || a7 != 0x68) { busy_wait_us(25); cpu_leave(); return HAL_ERROR; }
        busy_wait_us(25ULL * (3U + n));
        for (uint16_t k = 0; k < n; ++k) {
            const uint8_t r = (reg == 0x74) ? 0x74 : static_cast<uint8_t>(reg + k); // FIFO_R_W doesn't increment
            if (rd) data[k] = mpu_read(r); else mpu_write(r, data[k]);
        }
        cpu_leave();
        return HAL_OK;
    }
    bool stuck;
    { std::lock_guard<std::mutex> lk(fault_m); stuck = F.i2c_stuck; }
    if (stuck) {                                   // SDA held low: BUSY flag never clears
        busy_wait_us(std::min<uint32_t>(timeout, 25) * 1000ULL);
        cpu_leave();
        return HAL_BUSY;
    }
    tof_update_power();
    const uint8_t a7 = static_cast<uint8_t>(dev8 >> 1);
    int dev = -1;
    for (int i = 0; i < 8; ++i) {
        bool dead;
        { std::lock_guard<std::mutex> lk(fault_m); dead = F.tof_dead[i]; }
        if (tof[i].powered && !dead && now_us() >= tof[i].boot_ready && tof[i].addr == a7) { dev = i; break; }
    }
    if (dev < 0) { busy_wait_us(90); cpu_leave(); return HAL_ERROR; } // Address NACK
    busy_wait_us(90ULL * (3U + n));
    for (uint16_t k = 0; k < n; ++k) {
        const uint8_t r = static_cast<uint8_t>(reg + k);
        if (rd) data[k] = tof_read(dev, r); else tof_write(dev, r, data[k]);
    }
    cpu_leave();
    return HAL_OK;
}
}
extern "C" HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t dev, uint16_t reg, uint16_t, uint8_t *d, uint16_t n, uint32_t to) { return i2c_xfer(h, dev, static_cast<uint8_t>(reg), d, n, false, to); }
extern "C" HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h, uint16_t dev, uint16_t reg, uint16_t, uint8_t *d, uint16_t n, uint32_t to) { return i2c_xfer(h, dev, static_cast<uint8_t>(reg), d, n, true, to); }
extern "C" HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *) { return HAL_OK; }
extern "C" HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *) { scl_edges = 0; return HAL_OK; }
extern "C" void MX_I2C1_Init(void) {
    // Bus recovery done? 9 SCL clocks + STOP release a slave holding SDA
    std::lock_guard<std::mutex> lk(fault_m);
    if (F.i2c_stuck && scl_edges >= 9) { F.i2c_stuck = false; log("I2C bus released by recovery (%d SCL clocks)", scl_edges); }
}

extern "C" HAL_StatusTypeDef HAL_FLASH_Unlock(void) { return HAL_OK; }
extern "C" HAL_StatusTypeDef HAL_FLASH_Lock(void) { return HAL_OK; }
extern "C" HAL_StatusTypeDef HAL_FLASH_Program(uint32_t, uint32_t addr, uintptr_t data) {
    cpu_enter();
    std::memcpy(const_cast<uint8_t *>(pbsim_flash_ptr(addr)), reinterpret_cast<const void *>(data), 32);
    busy_wait_us(12);
    cpu_leave();
    return HAL_OK;
}
extern "C" HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *err) {
    cpu_enter();
    AccTimer at(acc_delay);  // Reported as "delay" (flash erase)
    const uint32_t base = (e->Banks == FLASH_BANK_2) ? 0x00100000U : 0U;
    for (uint32_t s = e->Sector; s < e->Sector + e->NbSectors; ++s) {
        busy_wait_us(1100000);                       // 128 KB sector erase ~1.1 s (datasheet typ.)
        std::memset(g_flash + base + s * 128U * 1024U, 0xFF, 128U * 1024U);
    }
    if (err) *err = 0xFFFFFFFFU;
    cpu_leave();
    return HAL_OK;
}

// ============================================================================================ SD card (image file)
namespace {
int sd_fd = -1;
bool sd_ready = false;
uint64_t sd_busy_until = 0; // Card programming after a write (CMD13 says PROGRAMMING until then)
bool sd_wait_ready() {      // Like the driver's wait_ready(750)
    AccTimer at(acc_sd_wait);
    while (now_us() < sd_busy_until) { if (sd_busy_until - now_us() > 750000) return false; busy_wait_us(std::min<uint64_t>(sd_busy_until - now_us(), 500)); }
    return true;
}
uint32_t sd_sectors = 0;
bool sd_card_present() { std::lock_guard<std::mutex> lk(fault_m); return F.sd_present; }
void sd_open_image() {
    const std::string f = env("SIM_SD_IMAGE");
    if (f.empty() || f == "none") return;
    sd_fd = ::open(f.c_str(), O_RDWR | O_CREAT, 0644);
    struct stat st{};
    fstat(sd_fd, &st);
    // 2 GB sparse image (almost no real disk use): FAT32 with 32 KB clusters needs >= 65525
    // clusters, like a real 4 GB card formatted out of the box
    constexpr long long kImg = 2048LL * 1024 * 1024;
    if (st.st_size < kImg) {
        ftruncate(sd_fd, kImg);
        sd_ready = true;
        sd_sectors = static_cast<uint32_t>(kImg / 512);
        static uint8_t work[4096];
        const FRESULT fr = f_mkfs("", FM_FAT32, 32768, work, sizeof(work)); // 32 KB clusters, like a 4 GB card
        log("virtual SD formatted FAT32: %d", static_cast<int>(fr));
        sd_ready = false;
    }
    sd_sectors = static_cast<uint32_t>(kImg / 512);
}
}
extern "C" int sd_disk_init(void) {
    if (sd_fd < 0 || !sd_card_present()) { busy_wait_us(3000); sd_ready = false; return 0; }
    busy_wait_us(25000); // CMD0/CMD8/ACMD41/CMD2/CMD3/... at 400 kHz then 12.5 MHz
    sd_ready = true;
    return 1;
}
extern "C" void    sd_disk_deinit(void) { sd_ready = false; }
extern "C" int     sd_disk_ready(void) { return sd_ready; }
extern "C" uint8_t sd_disk_bus_width(void) { return sd_ready ? 4 : 0; }
extern "C" int     sd_disk_last_error(void) { return 0; }
extern "C" int     sd_disk_busy(void) { busy_wait_us(50); return sd_ready && now_us() < sd_busy_until; }

extern "C" DSTATUS disk_status(BYTE pdrv) { return (pdrv == 0 && sd_ready) ? 0 : STA_NOINIT; }
extern "C" DSTATUS disk_initialize(BYTE pdrv) { return (pdrv == 0 && (sd_ready || sd_disk_init())) ? 0 : STA_NOINIT; }
extern "C" DRESULT disk_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count) {
    if (pdrv != 0 || !sd_ready || !sd_card_present()) return RES_NOTRDY;
    if (!sd_wait_ready()) return RES_ERROR;
    AccTimer at(acc_sd_io);
    busy_wait_us(100ULL * count);
    return pread(sd_fd, buff, count * 512U, static_cast<off_t>(sector) * 512) == static_cast<ssize_t>(count * 512U) ? RES_OK : RES_ERROR;
}
extern "C" DRESULT disk_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count) {
    if (pdrv != 0 || !sd_ready || !sd_card_present()) return RES_NOTRDY;
    int slow;
    {
        std::lock_guard<std::mutex> lk(fault_m);
        if (F.sd_fail_writes > 0) { --F.sd_fail_writes; return RES_ERROR; }
        slow = F.sd_slow_ms;
    }
    if (!sd_wait_ready()) return RES_ERROR;
    AccTimer at(acc_sd_io);
    // Transfer ~0.15 ms/sector at 12.5 MHz 4-bit; then the card programs on its own:
    // ~0.3 ms normally, 1 % of writes hit flash garbage collection (~80 ms)
    busy_wait_us(150ULL * count);
    uint64_t busy = (std::uniform_int_distribution<int>(0, 99)(rng) == 0 ? 80000 : 300);
    busy += static_cast<uint64_t>(slow) * 1000ULL;
    sd_busy_until = now_us() + busy;
    return pwrite(sd_fd, buff, count * 512U, static_cast<off_t>(sector) * 512) == static_cast<ssize_t>(count * 512U) ? RES_OK : RES_ERROR;
}
extern "C" DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff) {
    if (pdrv != 0 || (!sd_ready && cmd != GET_SECTOR_COUNT)) return RES_NOTRDY;
    switch (cmd) {
        case CTRL_SYNC:        return sd_wait_ready() ? RES_OK : RES_ERROR;
        case GET_SECTOR_COUNT: *static_cast<DWORD *>(buff) = sd_sectors; return RES_OK;
        case GET_SECTOR_SIZE:  *static_cast<WORD *>(buff) = 512; return RES_OK;
        case GET_BLOCK_SIZE:   *static_cast<DWORD *>(buff) = 8; return RES_OK;
        default:               return RES_PARERR;
    }
}

// ============================================================================================ poll + status
namespace {
uint64_t loops = 0, loop_us_sum = 0, loop_us_max = 0, loops_window = 0;
uint64_t last_status_us = 0;

void handle_ctrl(const std::string &c) {
    int i = 0, v = 0;
    std::lock_guard<std::mutex> lk(fault_m);
    if (c == "hello") return;
    log("CTRL: %s", c.c_str());
    if (std::sscanf(c.c_str(), "tof_dead %d %d", &i, &v) == 2 && i >= 0 && i < 8) F.tof_dead[i] = v;
    else if (std::sscanf(c.c_str(), "tof_stall %d %d", &i, &v) == 2 && i >= 0 && i < 8) F.tof_stall[i] = v;
    else if (std::sscanf(c.c_str(), "tof_mm %d %d", &i, &v) == 2 && i >= 0 && i < 8) F.tof_mm_override[i] = v;
    else if (std::sscanf(c.c_str(), "i2c_stuck %d", &v) == 1) F.i2c_stuck = v;
    else if (std::sscanf(c.c_str(), "sd_present %d", &v) == 1) F.sd_present = v;
    else if (std::sscanf(c.c_str(), "sd_fail %d", &v) == 1) F.sd_fail_writes = v;
    else if (std::sscanf(c.c_str(), "sd_slow %d", &v) == 1) F.sd_slow_ms = v;
    else if (std::sscanf(c.c_str(), "button %d", &v) == 1) F.button = v;
    else if (std::sscanf(c.c_str(), "gyro_dead %d", &v) == 1) mpu.dead = v;
    else if (std::sscanf(c.c_str(), "k2 %d", &v) == 1) F.k2 = v;
    else if (std::sscanf(c.c_str(), "joy %d", &v) == 1) F.joy = v;
    else if (c.rfind("mot ", 0) == 0 && c.size() >= 5) g_mot_cmd = static_cast<uint8_t>(c[4]);   // as Studio: 'T' 'F' 'R' 'w' 'x' ...
    else if (std::sscanf(c.c_str(), "oled_dead %d", &v) == 1) {        // Unplug: panel loses power + config
        oled.dead = v;
        if (v) { oled.on = false; oled.pump = false; oled.dirty = true; std::memset(oled.ram, 0, sizeof(oled.ram)); }
    }
}

void send_status() {
    if (!ctrl_have_peer) return;
    char b[1200];
    double margin;
    { std::lock_guard<std::mutex> lk(wd_m); margin = wd.min_margin_ms; wd.min_margin_ms = 1e9; }
    const int n = std::snprintf(b, sizeof(b),
        "{\"up_ms\":%llu,\"loops\":%llu,\"loop_avg_us\":%llu,\"loop_max_us\":%llu,\"wdt_margin_ms\":%.0f,"
        "\"ore\":%llu,\"uart_rx\":%llu,\"uart_tx\":%llu,\"irq\":%llu,\"pb_rx\":%u,\"tof_mask\":%u,"
        "\"tof\":[%u,%u,%u,%u,%u,%u,%u,%u],\"sd_state\":%u,\"sd_file\":%u,\"sd_bytes\":%u,\"sd_err\":%u,"
        "\"sd_drop\":%u,\"sd_max_us\":%u,\"led\":%llu,\"reset\":%u,\"i2c_stuck\":%d,\"host_lag_ms\":%llu,"
        "\"enc_l\":%d,\"enc_r\":%d,\"pwm_l\":%d,\"pwm_r\":%d,\"tim6_irqs\":%llu,"
        "\"x_mm\":%d,\"y_mm\":%d,\"hd_cdeg\":%d,\"hde_cdeg\":%d,\"gyro\":%u,"
        "\"gt_x\":%.0f,\"gt_y\":%.0f,\"gt_hd\":%.0f,\"oled_on\":%d,\"oled_bytes\":%llu,\"loop_hz\":%u,\"oled_page\":%u,\"oled_fw_on\":%u,\"oled_menu\":%u,\"joy\":%u,\"base\":%d,\"run\":%u,\"rgb\":%u,"
        "\"mis\":[%u,%u,%u,%u,%u,%u,%u,%d,%d]}",
        static_cast<unsigned long long>(now_us() / 1000), static_cast<unsigned long long>(loops),
        static_cast<unsigned long long>(loops_window ? loop_us_sum / loops_window : 0),
        static_cast<unsigned long long>(loop_us_max), margin > 1e8 ? -1.0 : margin,
        static_cast<unsigned long long>(us2.ore_count), static_cast<unsigned long long>(us2.rx_count),
        static_cast<unsigned long long>(us2.tx_count), static_cast<unsigned long long>(us2.irq_count),
        g_vision_rx_count, g_tof_mask, g_tof_mm[0], g_tof_mm[1], g_tof_mm[2], g_tof_mm[3], g_tof_mm[4],
        g_tof_mm[5], g_tof_mm[6], g_tof_mm[7], g_sd_state, g_sd_file, g_sd_bytes, g_sd_errors, g_sd_dropped,
        g_sd_max_write_us, static_cast<unsigned long long>(led_toggles), g_reset_cause, F.i2c_stuck ? 1 : 0,
        static_cast<unsigned long long>(g_lag_total / 1000),
        static_cast<int>(g_enc_left), static_cast<int>(g_enc_right), static_cast<int>(g_pwm_left),
        static_cast<int>(g_pwm_right), static_cast<unsigned long long>(tim6_irqs),
        static_cast<int>(g_pose_x_mm), static_cast<int>(g_pose_y_mm), static_cast<int>(g_heading_cdeg),
        static_cast<int>(g_heading_enc_cdeg), static_cast<unsigned>(g_gyro_ok), gt_x, gt_y, gt_hd * 100.0,
        oled.on ? 1 : 0, static_cast<unsigned long long>(oled.writes), static_cast<unsigned>(g_loop_hz),
        static_cast<unsigned>(g_oled_page), static_cast<unsigned>(g_oled_on), static_cast<unsigned>(g_oled_menu),
        static_cast<unsigned>(g_joy_keys), static_cast<int>(g_mot_base), static_cast<unsigned>(g_run_active), static_cast<unsigned>(g_rgb_led),
        static_cast<unsigned>(g_mis_state), static_cast<unsigned>(g_mis_r), static_cast<unsigned>(g_mis_c),
        static_cast<unsigned>(g_mis_visited), static_cast<unsigned>(g_mis_legs), static_cast<unsigned>(g_mis_blue),
        static_cast<unsigned>(g_mis_green), static_cast<int>(g_mis_x), static_cast<int>(g_mis_y));
    oled_dump();
    ::sendto(ctrl_fd, b, static_cast<size_t>(n), 0, reinterpret_cast<sockaddr *>(&ctrl_peer), sizeof(ctrl_peer));
    loop_us_sum = loop_us_max = loops_window = 0;
}

bool in_tim6 = false;
void tim6_poll() {   // 1 kHz update interrupt on the virtual clock
    if (!tim6_on || in_tim6) return;
    const bool enabled = tim6_uie && irq_global && (nvic_iser[TIM6_DAC_IRQn >> 5] & (1U << (TIM6_DAC_IRQn & 31)));
    int guard = 0;
    while (now_us() >= tim6_next_us && guard++ < 50) {
        tim6_next_us += 1000;
        tim6_uif = true;
        if (enabled) { in_tim6 = true; ++tim6_irqs; TIM6_DAC_IRQHandler(); in_tim6 = false; }
    }
    if (now_us() > tim6_next_us + 50000) tim6_next_us = now_us() + 1000;
}

void poll() {
    // batch runs without a controlling script: SIM_AUTO_MOT=<letter> starts that mission at SIM_AUTO_MOT_MS (MCU time,
    // default 3000); SIM_STOP_MS ends the run (exit 0) at that MCU time
    static const char *auto_mot = std::getenv("SIM_AUTO_MOT");
    static const uint64_t auto_ms = static_cast<uint64_t>(env_d("SIM_AUTO_MOT_MS", 3000.0)), stop_ms = static_cast<uint64_t>(env_d("SIM_STOP_MS", 0.0));
    static bool auto_sent = false;
    if (auto_mot && *auto_mot && !auto_sent && now_us() >= auto_ms * 1000ULL) { g_mot_cmd = static_cast<uint8_t>(auto_mot[0]); auto_sent = true; }
    if (stop_ms && now_us() >= stop_ms * 1000ULL && on_main()) { log("STOP: SIM_STOP_MS reached"); std::fflush(stderr); _exit(0); }
    // ISER write-1-to-set: a plain store of one IRQ's bit must not disable the others
    for (int i = 0; i < 8; ++i) nvic_iser[i] |= pbsim_NVIC.ISER[i];
    tim6_poll();
    uart_poll();
    iwdg_check();
    // the control socket at most once per 1 ms of MCU time: poll() runs on every register access, and one recvfrom per
    // access cost ~2.4 us in a gVisor sandbox (Modal) - the whole run went 10x slower than real time
    static uint64_t ctrl_last_us = 0;
    if (ctrl_fd >= 0 && now_us() - ctrl_last_us >= 1000) {
        ctrl_last_us = now_us();
        char b[256];
        sockaddr_in from{};
        socklen_t fl = sizeof(from);
        const ssize_t n = ::recvfrom(ctrl_fd, b, sizeof(b) - 1, MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), &fl);
        if (n > 0) { b[n] = 0; ctrl_peer = from; ctrl_have_peer = true; handle_ctrl(b); }
    }
    if (now_us() - last_status_us >= 1000000 && on_main() && !in_irq) { last_status_us = now_us(); send_status(); }
}

int udp_bind(int port) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<uint16_t>(port));
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0) { log("bind %d failed", port); return -1; }
    return fd;
}

void wdt_thread() {
    // Backstop for firmware that spins without touching any register (MCU time would freeze):
    // keep the virtual clock moving with wall time so the watchdog still fires.
#ifdef __APPLE__
    pthread_setname_np("iwdg");
#else
    pthread_setname_np(pthread_self(), "iwdg");
#endif
    for (;;) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const uint64_t v = g_vt.load(), w = wall_us();
        if (g_no_catchup) {
            // only when the firmware really spins without touching the shim for 2 s of wall time (a host stall
            // also stops the firmware's thread, so it isn't one): push the clock so the watchdog can fire
            const uint64_t last = g_last_shim_wall.load(std::memory_order_relaxed);
            if (last != 0 && w > last + 2000000) { g_vt.fetch_add(100000); g_last_shim_wall.store(w - 1900000); }
        } else if (w > v + 500000) g_vt.store(w - 500000);
        iwdg_check();
    }
}
} // namespace

namespace { AccTimer::AccTimer(uint64_t &a) : acc(a), t0(now_us()) {} AccTimer::~AccTimer() { acc += now_us() - t0; } }

int main() {
    std::setvbuf(stderr, nullptr, _IOLBF, 0);
#ifdef __APPLE__
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0); // Real-time-ish: no timer coalescing
#endif
    g_main_thread = pthread_self();
    const std::string why = env("SIM_RESET_REASON", "POWERON");
    rcc_rsr = (why == "IWDG") ? (RCC_RSR_IWDG1RSTF | RCC_RSR_PINRSTF) :
              (why == "SW") ? (RCC_RSR_SFTRSTF | RCC_RSR_PINRSTF) :
              (why == "BROWNOUT") ? (RCC_RSR_BORRSTF | RCC_RSR_PINRSTF) :
              (why == "NRST") ? RCC_RSR_PINRSTF : (RCC_RSR_PORRSTF | RCC_RSR_BORRSTF | RCC_RSR_PINRSTF);
    flash_open();
    uart_fd = udp_bind(static_cast<int>(env_d("SIM_UART_PORT", 47011)));
    uart_peer.sin_family = AF_INET;
    uart_peer.sin_port = htons(static_cast<uint16_t>(env_d("SIM_UART_PEER", 47010)));
    uart_peer.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ctrl_fd = udp_bind(static_cast<int>(env_d("SIM_CTRL_PORT", 47012)));
    if (uart_fd >= 0) std::thread(uart_rx_thread).detach();
    std::thread(wdt_thread).detach();
    sd_open_image();
    for (auto &d : tof) d.reset();
    log("boot: reset=%s cpu_slowdown=%.0fx", why.c_str(), cpu_slowdown);
    cpu_leave();
    app_init();
    for (;;) {
        const uint64_t t0 = now_us();
        acc_sd_wait = acc_sd_io = acc_i2c = acc_i2c4 = acc_delay = 0;
        g_lag_in_loop = 0;
        app_loop();
        const uint64_t dt = now_us() - t0 - std::min(g_lag_in_loop, now_us() - t0); // Host lag excluded
        static const uint64_t slow_us = static_cast<uint64_t>(env_d("SIM_SLOW_LOOP_MS", 60) * 1000);
        if (dt > slow_us) {
            const uint64_t known = acc_sd_wait + acc_sd_io + acc_i2c + acc_delay;
            log("SLOW LOOP %.1f ms: sd_wait %.1f, sd_io %.1f, i2c %.1f (aux i2c4 %.1f), delay %.1f, other %.1f (fw cpu / register polling)",
                dt / 1000.0, acc_sd_wait / 1000.0, acc_sd_io / 1000.0, acc_i2c / 1000.0, acc_i2c4 / 1000.0, acc_delay / 1000.0,
                (dt > known ? dt - known : 0) / 1000.0);
        }
        ++loops; ++loops_window;
        loop_us_sum += dt;
        loop_us_max = std::max(loop_us_max, dt);
        cpu_enter();
        poll();
        cpu_leave();
    }
}
