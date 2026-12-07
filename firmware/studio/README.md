# KATI · PeraBots Studio — Team Data_LABS (University of Colombo, Physics Department)

Complete hardware, firmware, and ground-station documentation for **KATI** (our **STM32H743 + ESP32-CAM** autonomous competition robot) and the **C++23 + `raylib`** USB live bench debugger.

---

## 1. System Architecture

```text
┌─────────────────────────────────────────────────────────────────────────┐
│                       STM32H743VIT6 @ 480 MHz                           │
│                  (Master Decision-Maker & Real-Time)                    │
│  • 1,000 Hz PID Motor Control & Wheel Encoders (Hardware Timers)        │
│  • IR Line Array (ADC+DMA) + VL53L0X ToF Sensors (I2C1)                 │
│  • Maze Solver, Competition State Machine & Gripper Servos              │
└───────────────────────────────▲─────────────────────────────────────────┘
                                │ 3-Wire UART (3.3V Direct, 115200 baud)
                                │ $PB,<stage>,<obj_dx>,<line_err>,<line_w>,<found>\n
┌───────────────────────────────┴─────────────────────────────────────────┐
│                ESP32-CAM (OV3660 3MP + 4 MB PSRAM + SD)                 │
│                     (Dedicated Vision Coprocessor)                      │
│  • Core 0: On-Board HSV Color Object + Path Line Detection (~30 Hz)     │
│            OV3660 Green-Cast White Balance + Live Resolution Switching  │
│  • Core 1: USB Debug JPEG Stream (460800 baud) + microSD Photo/Video    │
└───────────────────────────────▲─────────────────────────────────────────┘
                                │ Single USB Cable (Bench Debug Only — Mac stays on Wi-Fi)
┌───────────────────────────────┴─────────────────────────────────────────┐
│              PeraBots Studio (macOS C++23 Modules + raylib)             │
│  • Zero-CPU kernel kqueue USB auto-detection                            │
│  • Hardware Apple ImageIO JPEG decoding + Phosphor Icons + SF Pro       │
│  • Live ROI/Path overlay, Flash PWM control, WB Calibration, SD Capture │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## 2. Project Folders

| Folder | Purpose | Toolchain |
| :--- | :--- | :--- |
| `/Users/kenura/projects/perabots/stm32h7/` | STM32H743VIT6 480 MHz firmware (C++23 modules) | CMake + Ninja + `gcc-arm-embedded` + OpenOCD |
| `/Users/kenura/projects/perabots/esp32cam/` | ESP32-CAM Dual-Core on-board vision + ESP-NOW | `arduino-cli` (`esp32:esp32:esp32cam`) |
| `/Users/kenura/projects/perabots/espnow-dongle/` | ESP32U wireless USB dongle (`24 Mbps` ESP-NOW → `921600` USB) | `arduino-cli` (`esp32:esp32:esp32`) |
| `/Users/kenura/projects/perabots/studio/` | Native macOS live USB/wireless debugger (C++23 modules + `raylib 6.0`) | `xmake` + Homebrew LLVM |
| `/Users/kenura/projects/perabots/pcb/` | KiCad 10 carrier PCB + 3D CNC/UV/Etch viewers | KiCad 10 + Python Three.js |
| `~/esp/esp-idf` | Official ESP-IDF `v5.4.5` (`xtensa-esp-elf-g++ 14.2`) | `get_idf` / `idf.py` |

---

## 3. Wiring & Pinouts

### ESP32-CAM ↔ STM32H743 (3-Wire Direct 3.3 V UART)
*(Because the microSD card runs in 1-bit `SD_MMC` mode, `GPIO 13` and `GPIO 12` are free!)*

| ESP32-CAM Pin | STM32H743 Pin | Notes |
| :--- | :--- | :--- |
| `GPIO 13` (`Serial2 TX`) | `USART RX` | Streams `$PB,<stage>,<obj_dx>,<line_err>,<line_w>,<found>\n` @ `115200` baud |
| `GPIO 12` (`Serial2 RX`) | `USART TX` | Optional commands from STM32 *(must not be pulled HIGH at ESP32 boot)* |
| `GND` | `GND` | Common ground |
| `5V` | Regulated `5V` | **Never** power DevEBox STM32 via external 5V and Mac USB simultaneously |

### DevEBox STM32H743VIT6 Verified Onboard Pins
- **User LED `D2`:** `PA1` (active-LOW)
- **Buttons:** `K1 = PE3`, `K2 = PC5`
- **Clock:** `480 MHz` (`VOS0`, 25 MHz HSE, `HCLK = 240 MHz`, `APB = 120 MHz`, ICache + DCache ON)

### ESP32-CAM Hardware Notes
- **Camera Sensor:** `OV3660` (`PID 0x3660`, 3 MP)
- **MAC Address:** `58:2a:bd:79:06:90`
- **White Flash LED:** `GPIO 4` (PWM `5 kHz`, initialized *after* `SD_MMC.begin()` — default ON at `LOW` ~18% fill)
- **Status LED:** `GPIO 33` (active-LOW, rear red LED)
- **SD Card:** 1-bit `SD_MMC` mode (`FAT32`), saves to `/run_XXXX/photo_XXXX.jpg` and `/run_XXXX/video_XXXX.mjpeg`

---

## 4. Quick Commands (`fish` & `zsh` compatible)

### A. Build, Flash & Launch ESP32-CAM + PeraBots Studio
```fish
# 1. Compile ESP32-CAM firmware
arduino-cli compile --fqbn esp32:esp32:esp32cam ~/projects/perabots-esp32cam

# 2. Flash ESP32-CAM (close PeraBots Studio first so port isn't busy!)
arduino-cli upload -p /dev/cu.usbserial-110 --fqbn esp32:esp32:esp32cam ~/projects/perabots-esp32cam

# 3. Build & launch native C++23 + raylib Studio
cd ~/projects/perabots-studio && xmake && xmake run

# One-liner: flash ESP32-CAM then immediately open Studio
arduino-cli upload -p /dev/cu.usbserial-110 --fqbn esp32:esp32:esp32cam ~/projects/perabots-esp32cam && cd ~/projects/perabots-studio && xmake run
```

### B. PeraBots Studio Controls & Shortcuts

| Key / Button | Serial Byte | Action |
| :--- | :---: | :--- |
| **`P`** / `Photo [P]` | `'P'` | Save current JPEG frame to microSD (`/run_XXXX/photo_XXXX.jpg`) |
| **`V`** / `Video [V]` | `'V'` | Record 30-frame MJPEG clip to microSD (`/run_XXXX/video_XXXX.mjpeg`) |
| **`F`** / `Flash` | `'F'` | Cycle white Flash LED PWM: **`LOW` (18% Fill) → `HIGH` (100%) → `OFF`** |
| **`W`** / `WB Cal [W]` | `'W'` | Gray-World White Balance calibration (aim at white paper/arena floor to cancel OV3660 green cast) |
| **`R`** / Resolution pill | `'R'` | Cycle live resolution: **`160×120` (Fast)** → **`240×240` (Balanced)** → **`320×240` (Sharp)** |
| **`1` / `2` / `3`** | `'1'`/`'2'`/`'3'` | Jump directly to `160×120`, `240×240`, or `320×240` |

Convert saved `.mjpeg` clips from the SD card to `.mp4` on Mac:
```fish
ffmpeg -framerate 10 -i video_0001.mjpeg -c:v libx264 -pix_fmt yuv420p video_0001.mp4
```

### C. STM32H743 Firmware (ST-Link V2 + OpenOCD)
```fish
cd ~/projects/perabots-stm32h7
make build    # CMake + Ninja C++23 modules build
make flash    # Build + flash & verify via ST-Link V2
make test     # Live hardware self-test (480 MHz clock, SysTick, PA1 LED, voltage)
make probe    # Probe STM32H743 over SWD
make reset    # Reset MCU
```

### D. ESP-IDF `v5.4.5` (Optional Native SDK)
```bash
# In zsh:
get_idf
idf.py --version

# In fish:
bass source ~/esp/esp-idf/export.sh   # or launch zsh: zsh -c 'source ~/esp/esp-idf/export.sh && idf.py ...'
```

### E. Generate VS Code / `clangd` Autocomplete for `perabots-studio`
```fish
cd ~/projects/perabots-studio && xmake project -k compile_commands
```

---

## 5. USB Binary Frame Protocol (`460800` baud)

Used between ESP32-CAM Core 1 and `perabots-studio` (`src/protocol.cppm`):

| Offset | Size | Field |
| :--- | :---: | :--- |
| `0` | 4 B | Magic sync header: `0xAA 0x55 0xFE 0xED` |
| `4` | 2 B | `meta_len` (`uint16_t`, little-endian) |
| `6` | 4 B | `jpg_len` (`uint32_t`, little-endian) |
| `10` | `meta_len` | UTF-8 JSON metadata (computed on-board by ESP32 Core 0) |
| `10 + meta_len` | `jpg_len` | Raw JPEG image bytes |
