# KATI bring-up checklist: things that are easy to miss in a big update

Read this before touching the robot or pushing. Learned on 12 Dec 2026 (details: `bringup_2026-12-12.md`).

## Before you use any tool on the robot

1. **Flash the current firmware first.** KATI Check (and `peek`-style scripts) find the firmware variables by name in
   `stm32h7/build/perabots_stm32h7.elf`. If the board runs an OLDER build, the addresses are wrong and the tool reads garbage and WRITES to
   the wrong RAM (the servo tab showed "live 2 us"). Rebuild (`ninja -C stm32h7/build`), flash, then open the tool.
   Flash: `openocd -f interface/stlink.cfg -f target/stm32h7x.cfg -c "program stm32h7/build/perabots_stm32h7.elf verify reset exit"`.
2. **ST-Link:** the 3.3V wire stays DISCONNECTED while the robot is on battery (it is an output; it made the ST-Link drop out).
   Only one program may use the ST-Link at a time (openocd, KATI Check, scripts). `pkill -x kati_check` leaves its openocd running:
   also `pkill -x openocd` before the next tool.
3. **Serial ports belong to whoever has them open.** Check `lsof /dev/cu.usbserial-*` before flashing the ESP32-CAM. If another
   program (e.g. a lab recorder) holds it, ask its owner; do not kill or pause it.
4. **Motors/servos:** wheels off the table, arm clear, servo horns off for the first power-on. The firmware stops the motors 1 s after the
   last command and drops servo overrides 1.5 s after the last calibration beat.

## Hardware facts that cost time

- **Line bar is ANALOG** (ADC1), VCC = 3.3 V (JQP pin G2, 3V3T), never 5 V. `qtr8rc.cppm` reads the ADC on hardware, the RC model only in the simulator.
- **ToF "off" vs "--":** off = the sensor did not answer on I2C (a real fault); `--` / status 4 = online but no target in range (open space).
- **ToF cold start:** after a battery power-on the sensors may answer late. The firmware retries 4x at boot, then probes one missing sensor every 2-4 s
  while idle (no time limit). All four I2C lines reading LOW = the sensors'/gyro's 3.3 V or pull-ups are absent at that moment, not a code fault.
- **ESP32-CAM:** power `5V`<-JCP O4, `GND`<-JCP O1; serial IO13 -> U14 (STM32 RX), IO14 <- V14 (STM32 TX), crossed. VCC/3V3/IO0 unconnected.
  Never feed its 5 V from USB and JCP at the same time. Flash on its own port, IO0 to GND only while flashing.
- **Gyro MPU-6050 on JI2C:** GND X11, 3V3 W11, SCL V11, SDA U11; XDA/XCL/AD0/INT unconnected; address 0x68.
- **Servos:** signals V12 (lift), U12 (grip), U13 (tilt), U19 (pan); the red wires go to the XL4015 5 V with a 470-1000 uF capacitor, NOT to the dot board.
  The servo headers have no +5 V pin yet (open decision: 3-pin headers).

## Auto-start (since 12 Dec 2026)

- A battery POWER-ON starts the full run ('A') 2 s later by itself. Hold K1 (PE3) in those 2 s to cancel (bench work).
  Debugger / software / watchdog resets never auto-start. Keep the wheels off the table when switching on at the bench.
- The right encoder is sign-flipped in `motor.cppm` (it counted backwards: forward drive gave left +1768, right -1854 and the
  controller went to full power). A runaway guard stops a run if both wheels are driven hard the same way but the encoders
  disagree for 1 s. Verify by turning each wheel forward by hand: both counts must go up.
- KATI Check has run buttons (T, O, M, P, A); none of the runs has completed on the real robot yet.

## Competition build vs bench build (since kati-wired-flasher)

- `PB_COMPETITION_MODE=ON` (CMake default, `make build-auto` / `make flash-auto` in `stm32h7/`, "Whole Autonomous" in the KATI Diagnostics
  flasher): 2 s power-on auto-start of the full run, OLED/K2 start. `PB_COMPETITION_MODE=OFF` (`make build` / `make flash`, "App Test"):
  no auto-start - use it on the bench. `ninja -C stm32h7/build` keeps whichever mode was configured last: check with
  `grep PB_COMPETITION_MODE stm32h7/build/CMakeCache.txt` before flashing.
- ESP32-CAM: `make build` (ESP-NOW on), `make build-bt` (Bluetooth SPP "KATI-BOT"), `make build-comp` (all radios off, competition).
- KATI Diagnostics (Python, `tools/kati_diagnostics/run.sh`): camera, all sensors, riding, single motors, servos, wired flasher.
  KATI Check (Rust, `tools/kati_check/`) stays for the quick ST-Link view, servo calibration tab and run buttons.

## Power: what the firmware does to keep the current down (12 Dec 2026)

The supply pulsed (all LEDs flashing) after the auto-start update. Software-controlled loads, biggest first: servos (all four
jumped at once at boot, then held / strained forever), the auto-started run (servo swing + motors together), the ESP32-CAM radio
(peaks 0.3-0.5 A; it already counts its own brownouts), the ToF 3.3 V regulator (8 ToF + line-bar IR LEDs, ~0.3 A, gets hot).
Since this update:
- servos start one at a time (300 ms apart); a servo that has done nothing for 10 s while no run is active gets no pulse
  (draws ~0, a stalled one stops straining); a new target or a run start wakes it. A run keeps every servo powered.
- the auto-start waits until every servo has settled (max +3 s) before the motors start
- line-bar IR LEDs: `g_qtr_ir_cmd` 0 off / 1 auto (default: on only for line following and line calibration) / 2 always on
  (KATI Check sets 2 while it is open and 1 on exit)
- competition ESP32 build without radios: `make build-comp` in `esp32cam/`
Checked in the simulator against the previous build: Trial 3 4/4 no regression; Trial 1 4/4 no regression (a 2 s idle-off made
Trial 1 worse - its servos were off when the run started - so it is 10 s). Not yet measured on the robot.

## Flashing from KATI Check

Motors panel -> "Flash firmware": BENCH build (no auto-start) or COMPETITION build (auto-start; needs the confirmation tick).
It closes its ST-Link connection, runs `make -C stm32h7 flash` / `flash-auto`, shows "Verified OK" or the error, and reconnects.
KATI Diagnostics' flasher builds the same source.

## Before every commit / push

1. Work from a clone, then `git pull --rebase origin main`: teammates push too (the `motor/` folder came in this way).
2. `git ls-files -d` must print nothing (the /tmp clone has lost files before). `git status` must show no `D` lines.
3. Copy only the files you changed into `firmware/...` (the repo mirrors `~/projects/perabots` under `firmware/`); read `git diff --stat` before committing.
4. Run `python3 tools/circuit/check_board.py` after any change to `board_dot.json`; build both targets (`ninja -C stm32h7/build`, `xmake build -P sim stm32_sim_d4`).
5. Say in the commit message and in `docs/bringup_*.md` what is NOT verified on the robot.

## Open items (update when done)

- Cold power-cycle test of the ToF probe; gyro not yet answering; camera link to the STM32 unverified; servos not connected.
- Servo headers need a +5 V pin (decision pending).
