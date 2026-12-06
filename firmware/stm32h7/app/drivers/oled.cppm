module;

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>

export module oled;

import i2c4_bus;

// =============================================================================================
// SSD1306 128x64 I2C OLED (0.96", yellow rows 0-15 / blue rows 16-63) as an on-robot
// diagnostic screen. Aux bus I2C4: PB6 SCL (J2 40), PB7 SDA (J2 39), VCC 3V3 (J2 3/4), GND (J2 5/6).
//
// Never blocks the control loop:
//   - The app draws into a 1 KB RAM framebuffer (cheap, no I2C).
//   - service() sends at most ONE changed 64-byte chunk per loop pass (~1.7 ms at 400 kHz).
//     Unchanged chunks are skipped (shadow copy of what the panel holds), so a mostly static
//     screen costs almost no bus time.
//   - Absent / unplugged / failing panel: marked offline after the first failed transfer and
//     re-probed every 2 s (one address NACK, microseconds). Hot-plugging it works.
//   - Every 5 s the configuration (minus display-off) is re-sent and the whole frame resent, so
//     a panel that browned out or was re-plugged recovers on its own.
// =============================================================================================

export namespace oled {

inline constexpr int kW = 128, kH = 64, kPages = 8;
inline constexpr int kCols = 21, kRows = 8;           // 6x8 text cells
inline constexpr int kYellowRows = 2;                 // Text rows 0-1 are the yellow band

struct Status {
    bool     ok      = false;
    uint8_t  addr    = 0;        // 0x3C / 0x3D once found
    uint32_t chunks  = 0;        // 64-byte chunks sent
    uint32_t errors  = 0;
    uint32_t inits   = 0;
};

namespace detail {
// Classic 5x7 font, ASCII 0x20..0x7F (0x7F drawn as a degree sign). Column bytes, LSB = top.
inline constexpr uint8_t kFont[96][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x08,0x2A,0x1C,0x2A,0x08},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
    {0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
    {0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
    {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
    {0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
    {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
    {0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x08,0x04,0x08,0x10,0x08},{0x00,0x06,0x09,0x09,0x06},
};

// 128x64, page addressing, charge pump on, rotated 180 deg so the header pins are at the top
// (A1 / C8: the usual orientation for these modules). Byte 0 (display off) only at first init.
inline constexpr uint8_t kInit[] = {
    0xAE,             // Display off
    0xD5, 0x80,       // Clock divide / oscillator
    0xA8, 0x3F,       // Multiplex 64
    0xD3, 0x00,       // Display offset 0
    0x40,             // Start line 0
    0x8D, 0x14,       // Charge pump ON (no external VCC)
    0x20, 0x02,       // Page addressing mode
    0xA1, 0xC8,       // Segment remap + COM scan direction
    0xDA, 0x12,       // COM pins: alternative
    0x81, 0x8F,       // Contrast (moderate: less current, less burn-in)
    0xD9, 0xF1,       // Pre-charge
    0xDB, 0x40,       // VCOMH deselect
    0x2E,             // Scrolling off
    0xA4,             // Display follows RAM
    0xA6,             // Normal (not inverted)
    0xAF,             // Display on
};

inline uint8_t fb[kW * kPages]{};        // What the app draws
inline uint8_t shadow[kW * kPages]{};    // What the panel holds
inline uint8_t full_left = 16U;          // Chunks still to send unconditionally (full refresh)
inline uint8_t next_chunk = 0U;          // Round-robin scan position (16 chunks of 64 bytes)
inline uint32_t next_probe_ms = 0U;
inline uint32_t next_refresh_ms = 0U;
inline Status  st{};

inline bool cmds(const uint8_t *c, uint16_t n) { return i2c4_bus::write(st.addr, 0x00U, c, n); }  // Co=0, D/C#=0
inline bool data(const uint8_t *d, uint16_t n) { return i2c4_bus::write(st.addr, 0x40U, d, n); }  // D/C#=1

inline bool want_on = true;              // App's choice (sleep = display off, RAM kept)
inline bool applied_on = true;           // What the panel was last told

// Full config in one transaction; the last byte is display on/off per want_on. The first init
// starts with display-off (0xAE); the periodic self-heal re-send skips it (no flicker).
inline bool configure(bool first) {
    uint8_t b[sizeof(kInit)];
    const uint16_t skip = first ? 0U : 1U;
    const uint16_t n = static_cast<uint16_t>(sizeof(kInit) - skip);
    std::memcpy(b, kInit + skip, n);
    b[n - 1U] = want_on ? 0xAFU : 0xAEU;
    if (!cmds(b, n)) return false;
    applied_on = want_on;
    return true;
}

inline void go_offline(uint32_t now) {
    st.ok = false;
    ++st.errors;
    full_left = 16U;
    next_probe_ms = now + 2000U;
}

inline bool probe(uint32_t now) {
    for (const uint8_t a : {static_cast<uint8_t>(0x3CU), static_cast<uint8_t>(0x3DU)}) {
        st.addr = a;
        if (configure(true)) {
            st.ok = true;
            ++st.inits;
            full_left = 16U;
            next_chunk = 0U;
            next_refresh_ms = now + 5000U;
            return true;
        }
    }
    st.addr = 0U;
    return false;
}
} // namespace detail

// ---- drawing (RAM only) -----------------------------------------------------------------
inline void clear() { std::memset(detail::fb, 0, sizeof(detail::fb)); }

inline void pixel(int x, int y, bool on = true) {
    if (x < 0 || x >= kW || y < 0 || y >= kH) return;
    uint8_t &b = detail::fb[(y >> 3) * kW + x];
    const uint8_t m = static_cast<uint8_t>(1U << (y & 7));
    b = on ? static_cast<uint8_t>(b | m) : static_cast<uint8_t>(b & ~m);
}

inline void fill_rect(int x, int y, int w, int h, bool on = true) {
    for (int yy = y; yy < y + h; ++yy)
        for (int xx = x; xx < x + w; ++xx) pixel(xx, yy, on);
}
inline void rect(int x, int y, int w, int h) {
    for (int xx = x; xx < x + w; ++xx) { pixel(xx, y); pixel(xx, y + h - 1); }
    for (int yy = y; yy < y + h; ++yy) { pixel(x, yy); pixel(x + w - 1, yy); }
}
inline void hline(int x, int y, int w) { for (int xx = x; xx < x + w; ++xx) pixel(xx, y); }

// Text on the 21x8 cell grid; invert = dark text on a lit background (highlights / alerts)
inline void text(int row, int col, const char *s, bool invert = false) {
    if (row < 0 || row >= kRows) return;
    for (; *s && col < kCols; ++s, ++col) {
        if (col < 0) continue;
        unsigned c = static_cast<unsigned char>(*s);
        if (c < 0x20U || c > 0x7FU) c = '?';
        uint8_t *dst = &detail::fb[row * kW + col * 6];
        for (int i = 0; i < 5; ++i) dst[i] = invert ? static_cast<uint8_t>(~detail::kFont[c - 0x20U][i]) : detail::kFont[c - 0x20U][i];
        dst[5] = invert ? 0xFFU : 0x00U;
    }
}
inline void textf(int row, int col, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
inline void textf(int row, int col, const char *fmt, ...) {
    char b[kCols + 1];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    text(row, col, b);
}

// ---- driver -------------------------------------------------------------------------------
inline void init() {
    i2c4_bus::init();
    detail::next_probe_ms = 0U;
}

// Call every main-loop pass: at most one I2C transaction burst (<= ~2 ms)
inline void service(uint32_t now) {
    using namespace detail;
    if (!st.ok) {
        if (static_cast<int32_t>(now - next_probe_ms) >= 0) {
            next_probe_ms = now + 2000U;
            (void)probe(now);
        }
        return;
    }
    if (static_cast<int32_t>(now - next_refresh_ms) >= 0) {   // Self-heal a re-plugged / browned-out panel
        next_refresh_ms = now + 5000U;
        if (!configure(false)) { go_offline(now); return; }
        full_left = 16U;
        next_chunk = 0U;
        return;
    }
    if (want_on != applied_on) {                               // Sleep / wake: one command byte
        const uint8_t c = want_on ? 0xAFU : 0xAEU;
        if (!cmds(&c, 1U)) { go_offline(now); return; }
        applied_on = want_on;
        return;
    }
    for (uint8_t k = 0U; k < 16U; ++k) {
        const uint8_t c = static_cast<uint8_t>((next_chunk + k) & 15U);
        const uint32_t off = c * 64U;
        if (full_left == 0U && std::memcmp(&fb[off], &shadow[off], 64U) == 0) continue;
        const uint8_t page = static_cast<uint8_t>(c >> 1U), col = static_cast<uint8_t>((c & 1U) * 64U);
        const uint8_t addr[3] = {static_cast<uint8_t>(0xB0U | page), static_cast<uint8_t>(col & 0x0FU),
                                 static_cast<uint8_t>(0x10U | (col >> 4U))};
        uint8_t snap[64];
        std::memcpy(snap, &fb[off], 64U);
        if (!cmds(addr, 3U) || !data(snap, 64U)) { go_offline(now); return; }
        std::memcpy(&shadow[off], snap, 64U);
        ++st.chunks;
        next_chunk = static_cast<uint8_t>((c + 1U) & 15U);
        if (full_left > 0U) --full_left;
        return;
    }
}

// Display on / off (SSD1306 sleep: panel dark, ~uA, picture kept). Applied on the next service().
inline void set_on(bool on) { detail::want_on = on; }
inline bool is_on() { return detail::want_on; }

inline Status status() { return detail::st; }
inline const uint8_t *framebuffer() { return detail::fb; }

} // namespace oled
