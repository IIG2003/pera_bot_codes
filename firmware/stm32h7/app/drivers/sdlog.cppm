module;

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "stm32h7xx_hal.h"
#include "ff.h"
#include "sd/sd_disk.h"

export module sdlog;

// =============================================================================================
// microSD run logger (STM32H743, DevEBox slot). Works with no Mac, no radio (competition day).
//
//   Files   : LOG00001.CSV, LOG00002.CSV ... (index kept in LOGIDX.TXT; new file every boot,
//             rotated at 16 MB). Lines: CSV telemetry rows, "#EVT,<ms>,<text>" events.
//   Never blocks the robot:
//     - producers only copy into a 16 KB RAM ring (full -> line dropped and counted)
//     - service() writes at most 2 KB per call (one bounded f_write), f_sync every 5 s
//       (power loss costs <= ~5 s of data), all SD waits are bounded and feed IWDG1
//     - no card / card error -> logging pauses, remount attempted every 5 s (fast fail)
// =============================================================================================

export namespace sdlog {

enum class State : uint8_t { NoCard = 0, Logging = 1, Error = 2, Paused = 3 };

struct Stats {
    State    state        = State::NoCard;
    uint32_t file_index   = 0;
    uint32_t file_bytes   = 0;
    uint32_t total_bytes  = 0;
    uint32_t errors       = 0;
    uint32_t dropped      = 0;   // Lines lost because the ring was full (card slow/absent)
    uint32_t mounts       = 0;
    uint32_t max_write_us = 0;   // Longest single service() write (control-loop impact)
    uint8_t  bus_width    = 0;
    int      last_fresult = 0;
};

namespace detail {
inline constexpr uint32_t kRingSize    = 16384U;  // Power of two
inline constexpr uint32_t kChunk       = 2048U;
inline constexpr uint32_t kRotateBytes = 16UL * 1024UL * 1024UL;
inline constexpr uint32_t kRetryMs     = 5000U;
inline constexpr uint32_t kSyncMs      = 5000U;  // Power loss costs <= ~5 s; fewer GC-prone dir updates

inline FATFS    fs{};
inline FIL      file{};
inline bool     file_open = false;
inline char     ring[kRingSize]{};
inline uint32_t head = 0U, tail = 0U;   // Single-threaded (main loop only)
inline uint32_t next_retry_ms = 0U, last_sync_ms = 0U, last_write_ms = 0U;
inline Stats    st{};
inline char     header[512]{};
inline char     boot_note[96]{};

inline uint32_t used() { return (head - tail) & (kRingSize - 1U); }
inline uint32_t free_space() { return kRingSize - 1U - used(); }
// Elapsed time from CYCCNT deltas: subtract raw cycles FIRST (wraps cleanly every 8.9 s at 480 MHz),
// then scale. Scaling before subtracting (CYCCNT / 480 per sample) turned a wrap into ~4.29e9 us.
inline uint32_t cycles() { return DWT->CYCCNT; }
inline uint32_t us_since(uint32_t c0) { return (cycles() - c0) / (SystemCoreClock / 1000000U); }

inline void fail(FRESULT fr, uint32_t now) {
    st.last_fresult = static_cast<int>(fr);
    ++st.errors;
    if (file_open) { (void)f_close(&file); file_open = false; }
    (void)f_mount(nullptr, "", 0);
    sd_disk_deinit();
    st.state = State::Error;
    next_retry_ms = now + kRetryMs;
}

inline uint32_t read_index() {
    FIL f{};
    char b[12]{};
    UINT n = 0U;
    if (f_open(&f, "LOGIDX.TXT", FA_READ) != FR_OK) return 0U;
    (void)f_read(&f, b, sizeof(b) - 1U, &n);
    (void)f_close(&f);
    return static_cast<uint32_t>(std::strtoul(b, nullptr, 10));
}

inline bool write_index(uint32_t idx) {
    FIL f{};
    char b[12];
    const int n = std::snprintf(b, sizeof(b), "%lu\n", static_cast<unsigned long>(idx));
    UINT w = 0U;
    if (f_open(&f, "LOGIDX.TXT", FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) return false;
    const FRESULT fr = f_write(&f, b, static_cast<UINT>(n), &w);
    return (f_close(&f) == FR_OK) && fr == FR_OK;
}

inline FRESULT open_next_file() {
    uint32_t idx = read_index();
    char name[16];
    for (int tries = 0; tries < 50; ++tries) {           // Skip names that already exist
        idx = (idx % 99999U) + 1U;
        std::snprintf(name, sizeof(name), "LOG%05lu.CSV", static_cast<unsigned long>(idx));
        FILINFO fi{};
        if (f_stat(name, &fi) == FR_NO_FILE) break;
        IWDG1->KR = 0xAAAAU;
    }
    (void)write_index(idx);
    const FRESULT fr = f_open(&file, name, FA_CREATE_ALWAYS | FA_WRITE);
    if (fr != FR_OK) return fr;
    file_open = true;
    st.file_index = idx;
    st.file_bytes = 0U;
    char first[200];
    const int n = std::snprintf(first, sizeof(first), "#PERABOTS_LOG,file=%lu,%s\n",
                                static_cast<unsigned long>(idx), boot_note);
    UINT w = 0U;
    FRESULT r = f_write(&file, first, static_cast<UINT>(n), &w);
    if (r == FR_OK && header[0] != '\0') r = f_write(&file, header, static_cast<UINT>(std::strlen(header)), &w);
    if (r == FR_OK) r = f_sync(&file);
    return r;
}

inline void try_mount(uint32_t now) {
    next_retry_ms = now + kRetryMs;
    IWDG1->KR = 0xAAAAU;
    FRESULT fr = f_mount(&fs, "", 1);   // disk_initialize: no card fails within a few ms
    IWDG1->KR = 0xAAAAU;
    if (fr != FR_OK) {
        st.last_fresult = static_cast<int>(fr);
        sd_disk_deinit();
        st.state = (fr == FR_NOT_READY || fr == FR_DISK_ERR) ? State::NoCard : State::Error;
        return;
    }
    ++st.mounts;
    st.bus_width = sd_disk_bus_width();
    fr = open_next_file();
    if (fr != FR_OK) { fail(fr, now); return; }
    st.state = State::Logging;
    last_sync_ms = last_write_ms = now;
}
} // namespace detail

// Call once at boot (before the watchdog starts is fine). csv_header: column line, ends in '\n'.
inline void init(const char *boot_note, const char *csv_header) {
    std::snprintf(detail::boot_note, sizeof(detail::boot_note), "%s", boot_note ? boot_note : "");
    std::snprintf(detail::header, sizeof(detail::header), "%s", csv_header ? csv_header : "");
    detail::try_mount(HAL_GetTick());
}

// Append raw text (whole lines). Never blocks; drops the line if the ring is full.
inline bool write(const char *s, uint32_t n) {
    using namespace detail;
    if (st.state == State::Paused) return false;
    if (n == 0U || n > free_space()) { ++st.dropped; return false; }
    for (uint32_t i = 0U; i < n; ++i) {
        ring[head] = s[i];
        head = (head + 1U) & (kRingSize - 1U);
    }
    return true;
}

inline bool line(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
inline bool line(const char *fmt, ...) {
    char b[256];
    va_list ap;
    va_start(ap, fmt);
    int n = std::vsnprintf(b, sizeof(b) - 1U, fmt, ap);
    va_end(ap);
    if (n <= 0) return false;
    if (n > static_cast<int>(sizeof(b)) - 2) n = static_cast<int>(sizeof(b)) - 2;
    b[n++] = '\n';
    return write(b, static_cast<uint32_t>(n));
}

inline bool event(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
inline bool event(const char *fmt, ...) {
    char b[200];
    int p = std::snprintf(b, sizeof(b), "#EVT,%lu,", static_cast<unsigned long>(HAL_GetTick()));
    va_list ap;
    va_start(ap, fmt);
    const int n = std::vsnprintf(b + p, sizeof(b) - static_cast<size_t>(p) - 1U, fmt, ap);
    va_end(ap);
    if (n > 0) p += (n < static_cast<int>(sizeof(b)) - p - 1 ? n : static_cast<int>(sizeof(b)) - p - 2);
    b[p++] = '\n';
    return write(b, static_cast<uint32_t>(p));
}

// Call every main-loop pass: one bounded write, periodic sync, rotation, remount after errors.
inline void service(uint32_t now) {
    using namespace detail;
    if (st.state == State::Paused) return;
    if (st.state != State::Logging) {
        if (static_cast<int32_t>(now - next_retry_ms) >= 0) try_mount(now);
        return;
    }
    // Decide the work first; only then ask the card (CMD13 ~50 us) whether it's still busy, so
    // the busy check doesn't run on every one of the ~30k loop passes per second.
    const uint32_t u = used();
    const uint32_t fsz = static_cast<uint32_t>(f_size(&file));
    const uint32_t to_boundary = 512U - (fsz % 512U);
    uint32_t n = 0U;
    if (u >= to_boundary) {
        // Whole sectors only: FatFs then never holds a half-written sector, so a sync is a single
        // directory-entry write that never has to wait for a data write's programming / GC.
        const uint32_t room = (u < kChunk ? u : kChunk);
        n = (room >= to_boundary) ? to_boundary + ((room - to_boundary) / 512U) * 512U : 0U;
    } else if (u > 0U && now - last_write_ms >= kSyncMs) {
        n = u;   // Quiet period: flush the partial tail so at most ~kSyncMs of data is at risk
    }
    const bool want_sync = (now - last_sync_ms >= kSyncMs);
    if (n == 0U && !want_sync) return;
    if (sd_disk_busy()) return;   // Card programming (GC 80-250 ms): never wait, try next pass

    if (n > 0U) {
        const uint32_t contiguous = kRingSize - tail;
        if (n > contiguous) n = contiguous;
        const uint32_t c0 = cycles();
        UINT w = 0U;
        const FRESULT fr = f_write(&file, &ring[tail], n, &w);
        const uint32_t dt = us_since(c0);
        if (dt > st.max_write_us) st.max_write_us = dt;
        if (fr != FR_OK || w != n) { fail(fr != FR_OK ? fr : FR_DISK_ERR, now); return; }
        tail = (tail + n) & (kRingSize - 1U);
        st.file_bytes += n;
        st.total_bytes += n;
        last_write_ms = now;
        return; // One SD operation per pass: a sync now would wait for this write's programming
    }
    if (want_sync) {                              // Only on a pass where the card is idle
        last_sync_ms = now;
        const uint32_t c0 = cycles();
        const FRESULT fr = f_sync(&file);
        const uint32_t dt = us_since(c0);
        if (dt > st.max_write_us) st.max_write_us = dt;
        if (fr != FR_OK) { fail(fr, now); return; }
    }
    if (st.file_bytes >= kRotateBytes) {
        (void)f_close(&file);
        file_open = false;
        const FRESULT fr = open_next_file();
        if (fr != FR_OK) fail(fr, now);
    }
}

// Flush everything and close (before an OTA reset / planned stop). Logging then pauses.
inline void close() {
    using namespace detail;
    if (st.state == State::Logging) {
        for (int i = 0; i < 16 && used() > 0U; ++i) {   // Bounded: <= 16 chunks (32 KB)
            last_write_ms = 0U;
            service(HAL_GetTick());
        }
        if (file_open) { (void)f_close(&file); file_open = false; }
        (void)f_mount(nullptr, "", 0);
    }
    st.state = State::Paused;
}

// Resume after close() when the planned reset didn't happen (aborted / expired OTA): remount and
// continue in a new file on the next service() pass.
inline void resume() {
    using namespace detail;
    if (st.state != State::Paused) return;
    st.state = State::NoCard;
    next_retry_ms = HAL_GetTick();
}

inline Stats stats() { return detail::st; }

} // namespace sdlog
