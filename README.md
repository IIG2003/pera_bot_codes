<div align="center">

# 🤖 KATI — PeraBots 2026 Autonomous Robot

**Team Data_LABS (`DL`) · University of Colombo, Physics Department (`UOC PD`) · 2026**

[![MCU](https://img.shields.io/badge/STM32H743VIT6-480%20MHz%20·%20C%2B%2B23-03234B?style=for-the-badge&logo=stmicroelectronics)](firmware/stm32h7/)
[![Vision](https://img.shields.io/badge/ESP32--CAM-OV3660%20Vision-E7352C?style=for-the-badge&logo=espressif)](firmware/esp32cam/)
[![Size](https://img.shields.io/badge/Design%204%20Pocket-168.5%20×%20108%20×%20177.5%20mm-2563EB?style=for-the-badge)](chassis_optimized/)
[![Interactive 3D](https://img.shields.io/badge/🧊%20Open%20Interactive%203D%20Model-Orbit%20%26%20Zoom%20on%20GitHub-16A34A?style=for-the-badge)](docs/kati_3d_interactive.stl)

<br>

[![KATI Hero](docs/kati_hero.png)](docs/kati_3d_interactive.stl)

*Click the image above (or the green button) to launch **GitHub's interactive 3D viewer** and spin KATI in full 3D.*

</div>

---

## 🔄 360° Live Turntable & Interactive 3D

<div align="center">

![KATI 360° Turntable](docs/kati_turntable.gif)

| Interactive 3D Option | How to Open | What You Get |
|---|---|---|
| **🧊 Native GitHub 3D Viewer** | Click [**`docs/kati_3d_interactive.stl`**](docs/kati_3d_interactive.stl) | Instant 3D WebGL orbit, zoom & wireframe right inside GitHub |
| **🎛️ Full-Color Assembly Viewer** | Open [`chassis_optimized/robot_assembly.html`](chassis_optimized/robot_assembly.html) locally | Exploded view, arm/gripper/pan-tilt sliders, X-ray & 3D LiDAR sim |

</div>

---

## 🔍 Inside KATI (Design 4 "Pocket")

<div align="center">

![KATI 4-View Showcase](docs/kati_views.png)

</div>

| Subsystem | Hardware & Design Highlights |
|---|---|
| **Footprint** | `168.5 × 108.0 × 177.5 mm` (`90 mm` slim body, `89 mm` wheel track, `189.7 mm` spin circle in `238 mm` maze cells) |
| **Compute** | **STM32H743VIT6** (`480 MHz`, C++23 modules) master + **ESP32-CAM (`OV3660`)** classical-CV coprocessor |
| **Sensors** | `8× VL53L0X` ToF laser ring · `MPU-9250/6500` 200 Hz FIFO gyro (enclosed internal shelf) · `MD0167` 8-ch IR line array |
| **Gripper & Mast** | Geared 4-bar **Optimus Hand** (`MG90S` lift + `SG90` jaws, `0.0 mm³` laser blockage) + Mars Rover pan-tilt camera mast |
| **Cockpit** | Flush roof `0.96"` OLED · `5050` SMD RGB status LED · 5-way joystick · 10 flush counterbored screws · `DL` & `K.A.T.I · UOC PD` engravings |
| **Tools** | **PeraBots Studio** macOS live bench debugger · **MuJoCo** 3D physics simulator · **AES-128 ESP-NOW** wireless dual-chip OTA |

---

## 📁 Repository Map

| Folder | What's Inside |
|---|---|
| [`chassis_optimized/`](chassis_optimized/) | Printable **Design 4** STLs (`option4_*.stl`), Optimus Hand STLs, FEA & [`robot_assembly.html`](chassis_optimized/robot_assembly.html) |
| [`firmware/`](firmware/) | Complete STM32H7 + ESP32-CAM + ESP-NOW firmware, MuJoCo simulator, PeraBots Studio & full dev guide ([`firmware/README.md`](firmware/README.md)) |
| [`chassis/`](chassis/) | Parametric CAD library, bought-part models, fasteners & collision checks |
| [`tools/`](tools/) | Interactive circuit schematic, wiring map, dot-board layout & BOM |
| [`docs/`](docs/) | KATI renders, 360° turntable & interactive [`kati_3d_interactive.stl`](docs/kati_3d_interactive.stl) |

---

## ⚡ Quick Start

```fish
# Open the full-color interactive 3D robot assembly in your browser
open chassis_optimized/robot_assembly.html

# Open the interactive wiring, schematic & dot-board pages
open firmware/tools/circuit/index.html

# Build firmware (see firmware/README.md for full setup & simulation commands)
cd firmware && xmake build stm32h7
```
