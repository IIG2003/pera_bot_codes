# ESP32 + TB6612FNG + N20 Motor Test Bench

Standalone test firmware (`motor.ino`) and lightweight PySide6 Qt dashboard (`motor_ui.py`) for driving and testing two **N20 micro metal gearmotors with `CH-N20-3` magnetic encoders** using an **ESP32-WROOM-32**, **TB6612FNG** dual motor driver, and a **5V → 3.3V** linear voltage regulator.

---

## Components

- **ESP32-WROOM-32** DevKit
- **TB6612FNG** Dual DC Motor Driver
- **2× N20 Micro Metal Gearmotors** with `CH-N20-3` 6-wire magnetic encoders
- **5V → 3.3V Linear Voltage Regulator** (`VIN`, `OUT`, `GND`)
- Breadboard & jumper wires

---

## Wiring Schematic

```text
                      +-----------------------------------+
                      |         ESP32-WROOM-32            |
                      |                                   |
  +-------------------+ 5V (VIN)                  GPIO 25 +----> TB6612FNG PWMA
  |  +----------------+ GND                       GPIO 26 +----> TB6612FNG AIN1
  |  |                |                           GPIO 27 +----> TB6612FNG AIN2
  |  |                |                           GPIO 13 +----> TB6612FNG STBY
  |  |                |                           GPIO 14 +----> TB6612FNG PWMB
  |  |                |                           GPIO 32 +----> TB6612FNG BIN1
  |  |                |                           GPIO 33 +----> TB6612FNG BIN2
  |  |                |                                   |
  |  |                |  (Encoders)      GPIO 18 / GPIO 19 <---- Left  C1 (Green) / C2 (Yellow)
  |  |                |                  GPIO 21 / GPIO 22 <---- Right C1 (Green) / C2 (Yellow)
  |  |                +-----------------------------------+
  |  |
  |  |        +---------------------+
  +--+------->| VIN   5V -> 3.3V    |
  |  |        |       Regulator  OUT+-------+----> TB6612FNG VCC (3.3V logic)
  |  +------->| GND                 |       +----> Both Motors Black wire (Encoder VCC, 3.3V)
  |  |        +---------------------+
  |  |
  |  |        +---------------------+
  +--+------->| VM                  |
     |        |       TB6612FNG AO1 +----> Left  Motor Red   (M2)  [swapped]
     |        |                 AO2 +----> Left  Motor White (M1)  [swapped]
     +------->| GND             BO1 +----> Right Motor White (M1)
              |                 BO2 +----> Right Motor Red   (M2)
              +---------------------+
```

---

## Pin-to-Pin Connection Tables

### 1. Power Connections

| From | To | Notes |
|---|---|---|
| ESP32 `5V` (or `VIN`) | Regulator `VIN` **and** TB6612FNG `VM` | 5V bench power *(use 6V–7.4V battery on `VM` for floor driving)* |
| Regulator `OUT` (3.3V) | TB6612FNG `VCC` **and** both motors' **Black** (`VCC`) | 3.3V logic + safe 3.3V encoder power for ESP32 GPIOs |
| ESP32 `GND` | Regulator `GND`, TB6612FNG `GND`, both motors' **Blue** (`GND`) | Tie all grounds together on one common rail |

---

### 2. Left & Right Motor Wires (`CH-N20-3` Harness)

> **Warning — Non-Standard Wire Colors:** On `CH-N20-3` encoder PCBs, **Black is `VCC` (3.3V)** and **Blue is `GND`**. Do not connect Black to GND or feed 5V into the encoder `VCC`.

`AO1` and `AO2` are **swapped on the Left Motor** so both motors rotate in matching forward/reverse directions.

| Wire Color | PCB Label | **Left Motor** → Connect To | **Right Motor** → Connect To |
|---|---|---|---|
| **White** | `M1` | TB6612FNG **`AO2`** *(swapped)* | TB6612FNG **`BO1`** |
| **Red** | `M2` | TB6612FNG **`AO1`** *(swapped)* | TB6612FNG **`BO2`** |
| **Black** | `VCC` | Regulator **`OUT` (3.3V)** | Regulator **`OUT` (3.3V)** |
| **Blue** | `GND` | Common **`GND`** | Common **`GND`** |
| **Green** | `C1` (Enc A) | ESP32 **`GPIO 18`** | ESP32 **`GPIO 21`** |
| **Yellow** | `C2` (Enc B) | ESP32 **`GPIO 19`** | ESP32 **`GPIO 22`** |

---

### 3. TB6612FNG ↔ ESP32 Control Pins

| TB6612FNG Pin | Function | ESP32 GPIO |
|---|---|---|
| **`PWMA`** | Left motor speed (PWM) | **`GPIO 25`** |
| **`AIN1`** | Left motor direction 1 | **`GPIO 26`** |
| **`AIN2`** | Left motor direction 2 | **`GPIO 27`** |
| **`PWMB`** | Right motor speed (PWM) | **`GPIO 14`** |
| **`BIN1`** | Right motor direction 1 | **`GPIO 32`** |
| **`BIN2`** | Right motor direction 2 | **`GPIO 33`** |
| **`STBY`** | Driver enable (`HIGH` = active) | **`GPIO 13`** |

> **Tip:** Avoid `GPIO 34–39` for outputs (they are input-only on ESP32) and keep `TX0` (`GPIO 1`) / `RX0` (`GPIO 3`) free so USB flashing works reliably.

---

## Flashing & Running

Run all commands from the repository root (`pera_bot_codes/`). Disconnect the Qt UI or serial monitor before uploading.

### 1. Compile & Upload Firmware to ESP32
```bash
arduino-cli compile --fqbn esp32:esp32:esp32 motor
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32:UploadSpeed=115200 motor
```
*(Check your port with `arduino-cli board list` if `/dev/ttyUSB0` differs. If flashing stalls at `Connecting...`, hold `BOOT` on the ESP32 until writing begins.)*

### 2. Launch the Qt Control & Telemetry UI
```bash
uv sync --directory motor          # first time only
uv run --directory motor python motor_ui.py
```

Select `/dev/ttyUSB0` and click **Connect**.

### 3. Optional CLI Serial Monitor
```bash
arduino-cli monitor -p /dev/ttyUSB0 -c baudrate=115200,dtr=off,rts=off
```

---

## Controls

| Key | Action |
|---|---|
| `w` / `↑` | Forward (both motors) |
| `s` / `↓` | Reverse (both motors) |
| `a` / `←` | Turn left (left slower, right faster) |
| `d` / `→` | Turn right (right slower, left faster) |
| `Space` / `x` | Stop both motors |
| `+` / `-` | Increase / decrease base speed |
| `r` | Reset encoder tick counters (serial) |

---

## Troubleshooting

- **One motor only runs in one direction (`s` works, `w/a/d` dead):** Check `AIN1`/`AIN2` or `BIN1`/`BIN2` jumper continuity — a loose `BIN2` (`GPIO 33`) wire stays pulled `LOW`, causing `w`/`a`/`d` to output `(LOW, LOW)` = stop while `s` outputs `(HIGH, LOW)` = spin.
- **Distance counts negative when moving forward (`w`):** Tick **`Invert Left Enc`** or **`Invert Right Enc`** in the Qt UI (or swap that motor's **Green `C1`** and **Yellow `C2`** wires).
- **ESP32 resets under load:** USB `5V` is only for light no-load bench testing; move `VM` to an external 6V–7.4V battery (keeping `GND` common) when driving wheels on the ground.
- **Serial monitor hangs or stays blank:** Pass `dtr=off,rts=off` (already handled automatically by `motor_ui.py`).
