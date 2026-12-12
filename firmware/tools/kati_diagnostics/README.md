# KATI Full Hardware Diagnostics

One unified Linux / macOS / Windows desktop app (`PySide6`) to inspect and test **every hardware component on KATI** in one window:

- **Live ESP32-CAM Video Feed + CV Overlays** (over **ESP-NOW Dongle @ 921600** or **ESP32-CAM Wired USB @ 115200**): live JPEG feed, object bounding box, 3-row maze path look-ahead, resolution (`160×120` / `240×240` / `320×240`), flash (`OFF` / `LOW` / `FULL`), white-balance calibration (`W`), and snapshot save.
- **Normal Riding Drive + Individual Left/Right Motor Tests:**
  - Hold **`W`/`A`/`S`/`D`** or **Arrow keys** to ride, **`Q`/`E`** to spin in place, release or **`Space`** for instant **EMERGENCY STOP**.
  - **Individual Motor Control:** Hold-to-run **Left Motor (A) FWD/REV**, **Right Motor (B) FWD/REV**, custom independent **L / R PWM sliders (`-255..+255`)**, and **1-second Pulse Checks** that automatically verify encoder tick counts and polarity!
- **All Sensors:**
  - **8× VL53L0X ToF** polar laser ring + per-sensor table (`mm`, status `11 ok`, fail counts) + **Rescan**.
  - **8-Ch Analog Line Bar (`3.3 V`, ADC1)** bar graph (`raw 0..2500`, pin volts `0..3.3 V`, `norm 0..1000`, line center marker) + **IR LED ON/OFF** + **5 s Sweep Calibrate**.
  - **MPU-6050 / MPU-9250 Gyro & Odometry** compass (gyro vs encoder heading), yaw rate, and live 2D `(X, Y)` trajectory map.
- **4× Servos (`PB4` Lift, `PB5` Grip, `PB3` Cam Tilt, `PA15` Cam Pan):** live sliders with exact `µs` pulse calculation + competition and **`1500 µs` Horn Fit** presets.
- **Full Component Self-Check & Cockpit:** live `PASS` / `WARN` / `FAIL` checklist for all 12 subsystems, microSD status, OLED page switcher, 7-key joystick pad, RGB LED state, RF/dongle diagnostics, and raw command console.

## Quick Launch

```bash
# Instant launch (uses PySide6 from motor/.venv or uv automatically)
./firmware/tools/kati_diagnostics/run.sh

# Test the entire UI offline with realistic synthetic robot & camera data
./firmware/tools/kati_diagnostics/run.sh --demo
```

## Connecting Hardware

1. **Camera Feed + Wireless Telemetry (no ST-Link required):**
   - Plug in the **ESP32-WROOM-32U Dongle** (select `ESP-NOW Dongle (921600)`) **or** plug the **ESP32-CAM-MB** directly via USB (select `ESP32-CAM USB (115200)`), pick `/dev/ttyUSB*`, and click **Connect Camera**.
2. **Full STM32 Direct Telemetry (ST-Link):**
   - Requires `openocd`, `arm-none-eabi-nm`, and a built `firmware/stm32h7/build/perabots_stm32h7.elf` (or pick any `.elf` with the **ELF…** button).
   - **Important:** When the robot is on battery, keep the ST-Link's `3.3V` output pin disconnected!
   - Click **Connect ST-Link** (reads RAM non-haltingly at ~20 Hz).
3. **Reflashing STM32 for Individual Motor & Wireless Servo Commands:**
   - Standard riding (`W/A/S/D/Space`), encoder reset, ToF, Line, Gyro, and ST-Link servo control work even with the already-flashed firmware.
   - Reflashing the STM32 from this branch (`kati-diagnostics-app`) additionally enables single-motor commands (`L`/`l`/`J`/`j`), spin-in-place (`q`/`e`), arbitrary slew-limited L/R PWM (`$RAW,<l>,<r>` / `g_mot_raw_*`), wireless servo control (`$SRV,<ch>,<deg>`), and ST-Link 5 s line calibration (`g_qtr_cal_req`).
