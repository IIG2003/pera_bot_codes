# KATI Full Hardware Diagnostics

One unified Linux / macOS / Windows desktop app (`PySide6`) to inspect and test **every hardware component on KATI** in one window — over **Wired USB**, **Bluetooth (`KATI-BOT`)**, **ESP-NOW Dongle**, or **ST-Link**.

## Features

- **Live ESP32-CAM Video Feed + CV Overlays** over **Wired USB (`115200`)**, **Bluetooth Classic SPP (`KATI-BOT`)**, or **ESP-NOW Dongle (`921600`)**: live JPEG feed, object bounding box, 3-row maze path look-ahead, resolution (`160×120` / `240×240` / `320×240`), flash (`OFF` / `LOW` / `FULL`), white-balance calibration (`W`), and snapshot save.
- **Normal Riding Drive + Individual Left/Right Motor Tests:**
  - Hold **`W`/`A`/`S`/`D`** or **Arrow keys** to ride, **`Q`/`E`** to spin in place, release or **`Space`** for instant **STOP**.
  - **Individual Motor Control:** Hold-to-run **Left Motor (A) FWD/REV**, **Right Motor (B) FWD/REV**, custom independent **L / R PWM sliders (`-255..+255`)**, and **1-second Pulse Checks** that automatically verify encoder tick counts and polarity.
- **All Sensors & Servos:**
  - **8× VL53L0X ToF** polar laser ring + table (`mm`, status `11 ok`, fail counts) + **Rescan**.
  - **8-Ch Analog Line Bar (`3.3 V`, ADC1)** bar graph (`raw 0..2500`, pin volts `0..3.3 V`, `norm 0..1000`, line center marker) + **IR ON/OFF** + **5 s Calibrate**.
  - **MPU-6050 / MPU-9250 Gyro & Odometry** compass + live 2D `(X, Y)` trajectory map.
  - **4× Servos (`PB4` Lift, `PB5` Grip, `PB3` Cam Tilt, `PA15` Cam Pan):** live sliders with exact `µs` pulse readout + competition & **`1500 µs` Horn Fit** presets.
- **Full 12-Component Self-Check & Cockpit:** live `PASS` / `WARN` / `FAIL` checklist, microSD status, OLED page switcher, 7-key joystick pad, RGB LED, RF/BT diagnostics, and raw command console.
- **Tab 4 — One-Click Wired Firmware Flash & Autonomous Drive Launcher:**
  - Switch KATI anytime over a wired connection (**USB cable** or **ST-Link / USB DFU**) between:
    - **Whole Autonomous Drive Firmware (Competition Mode):** STM32H743 (`PB_COMPETITION_MODE=ON`, OLED Start / K2 launches full chained run `A`) + ESP32-CAM (`ENABLE_BT=0`, `ENABLE_ESPNOW=0`, 100% wireless OFF).
    - **App Test / Bench Debug Firmware:** STM32H743 (`PB_COMPETITION_MODE=OFF`) + ESP32-CAM (**Bluetooth `KATI-BOT` + Wired USB** or **ESP-NOW Dongle + Wired USB**).
    - **Bench Accessories:** ESP32U Dongle and standalone ESP32 Motor Bench (`motor.ino`).
  - Automatically releases its own serial/OpenOCD connection before flashing and can auto-reconnect afterward.
  - Includes a live **Autonomous Drive Launcher** (`T`, `F`, `R`, `C`, `O` Trial 1, `M` Trial 2 Maze, `P` Trial 3 Lo Shu, `A` Full Chained Run, and instant `Space` STOP).

## Quick Launch

```bash
# Instant launch (uses PySide6 from motor/.venv or uv automatically)
./firmware/tools/kati_diagnostics/run.sh

# Test the entire UI offline with realistic synthetic robot & camera data
./firmware/tools/kati_diagnostics/run.sh --demo
```

## Connecting Hardware

### 1. Wired USB (`Wired USB (115200)`)
- Plug the ESP32-CAM-MB USB cable into your computer (do **not** power ESP32-CAM from both battery `5V` and USB at the same time).
- Select **`Wired USB (115200)`**, pick `/dev/ttyUSB*`, and click **Connect**.
- Streams live camera video + CV + all STM32 UART telemetry (`ToF`, `Line`, `Encoders`, `PWM`, `Gyro/Pose`) and relays motor/servo commands.

### 2. Bluetooth (`Bluetooth (KATI-BOT SPP)`) — No Dongle Needed!
The **AI-Thinker ESP32-CAM** has built-in **Classic Bluetooth SPP** (the STM32H743 has no radio, so the ESP32-CAM bridges everything over `USART2` `IO13/IO14 ↔ PD6/PD5`):
1. Flash ESP32-CAM with Bluetooth SPP enabled (wired USB once):
   ```bash
   cd firmware/esp32cam && make flash-bt PORT=/dev/ttyUSB0
   ```
2. Pair **`KATI-BOT`** in your OS Bluetooth settings (or click **`Scan BT`** in the app).
3. Select **`Bluetooth (KATI-BOT SPP)`**, pick **`KATI-BOT`**, and click **Connect**.
   *(Wired USB still works automatically whenever you connect in Wired USB mode!)*

> **Competition-Day Lockdown (Mandatory):** Disable BOTH Wi-Fi/ESP-NOW and Bluetooth before official runs:
> ```bash
> cd firmware/esp32cam && make flash-comp PORT=/dev/ttyUSB0
> ```

### 3. ESP-NOW Dongle (`ESP-NOW Dongle (921600)`)
- Use default firmware (`make flash PORT=/dev/ttyUSB0`), plug in the ESP32-WROOM-32U dongle, select **`ESP-NOW Dongle (921600)`**, pick `/dev/ttyUSB*`, and click **Connect**.

### 4. STM32 Direct ST-Link (`Connect ST-Link`)
- Requires `openocd`, `arm-none-eabi-nm`, and a built `firmware/stm32h7/build/perabots_stm32h7.elf` (or pick any `.elf` via **ELF…**).
- **Important:** When the robot is on battery, keep the ST-Link's `3.3V` wire disconnected.
- Can run alongside Camera/BT/USB for full raw ADC voltages, ToF status/fails, servos, SD, OLED, joystick, and `$PB` UART verification.
