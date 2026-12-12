"""Non-halting STM32H743 live SWD reader/writer over OpenOCD TCL (port 6666).

Reads all STM32 hardware telemetry directly from uncached DTCMRAM while the robot runs:
  - 8x VL53L0X ToF (mm, status, fails, online/present masks)
  - 8-ch Analog Line Bar (raw 0..2500 -> volts, norm 0..1000, position, IR LED)
  - Left/Right Motors & Encoders (ticks, PWM, base, mode)
  - MPU-6050/9250 Gyro & Odometry (x, y, heading, enc heading, rate, gyro_ok)
  - 4x Servos (live angles + target writes)
  - ESP32-CAM UART link on STM32 (rx count, obj, floor, path, gap)
  - Cockpit & System (microSD, OLED, 7-key joystick, RGB LED, loop Hz, reset cause)
"""

from __future__ import annotations

from pathlib import Path
import queue
import shutil
import socket
import struct
import subprocess
import threading
import time
from typing import Callable

from .state import MM_PER_TICK, Stm32State


def default_elf_path() -> Path:
    here = Path(__file__).resolve()
    # firmware/tools/kati_diagnostics/kati_diagnostics/stlink_link.py -> firmware/
    fw = here.parents[3]
    candidates = [
        fw / "stm32h7" / "build" / "perabots_stm32h7.elf",
        fw / "stm32h7" / "build" / "Debug" / "perabots_stm32h7.elf",
        fw.parent / "build" / "perabot_h7.elf",
    ]
    for c in candidates:
        if c.exists():
            return c
    return candidates[0]


def load_elf_symbols(elf_path: Path) -> dict[str, int]:
    """Resolve RAM addresses of firmware globals using arm-none-eabi-nm (or nm)."""
    if not elf_path.exists():
        raise FileNotFoundError(
            f"ELF not found: {elf_path}\nBuild STM32 firmware first (cd firmware/stm32h7 && make build) or pick an .elf."
        )
    nm_bin = shutil.which("arm-none-eabi-nm") or shutil.which("llvm-nm") or shutil.which("nm")
    if not nm_bin:
        raise FileNotFoundError("Neither arm-none-eabi-nm nor nm found in PATH.")

    proc = subprocess.run(
        [nm_bin, "-C", str(elf_path)],
        capture_output=True,
        text=True,
        timeout=10,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"{nm_bin} failed: {proc.stderr.strip()}")

    syms: dict[str, int] = {}
    for line in proc.stdout.splitlines():
        parts = line.split()
        if len(parts) == 3:
            try:
                syms[parts[2]] = int(parts[0], 16)
            except ValueError:
                pass
    for req in ("g_tof", "g_ir", "g_mot_cmd", "g_reset_cause"):
        if req not in syms:
            raise RuntimeError(f"Required symbol '{req}' missing from {elf_path.name}")
    return syms


class _OcdClient:
    def __init__(self, host: str = "127.0.0.1", port: int = 6666) -> None:
        self._host = host
        self._port = port
        self._proc: subprocess.Popen | None = None
        self._sock: socket.socket | None = None

    def connect(self, cwd: Path, spawn_if_needed: bool = True) -> None:
        # First try attaching to an already-running OpenOCD TCL server
        sock = self._try_connect(timeout=0.3)
        if sock is not None:
            self._sock = sock
            return
        if not spawn_if_needed:
            raise ConnectionError("No OpenOCD TCL server listening on 127.0.0.1:6666")
        ocd_bin = shutil.which("openocd")
        if not ocd_bin:
            raise FileNotFoundError("openocd not found in PATH (install openocd to use ST-Link).")

        self._proc = subprocess.Popen(
            [
                ocd_bin,
                "-f",
                "interface/stlink.cfg",
                "-f",
                "target/stm32h7x.cfg",
                "-c",
                f"tcl_port {self._port}",
                "-c",
                "telnet_port disabled",
                "-c",
                "gdb_port disabled",
                "-c",
                "init",
            ],
            cwd=str(cwd),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            text=True,
        )
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0:
            if self._proc.poll() is not None:
                err = (self._proc.stderr.read() if self._proc.stderr else "").strip()
                last_lines = "\n".join(err.splitlines()[-3:])
                raise RuntimeError(f"openocd exited early: {last_lines or 'check ST-Link & robot power (leave ST-Link 3.3V OFF!)'}")
            sock = self._try_connect(timeout=0.2)
            if sock is not None:
                self._sock = sock
                return
            time.sleep(0.15)
        self.close()
        raise TimeoutError("Timed out waiting for OpenOCD TCL port 6666.")

    def _try_connect(self, timeout: float) -> socket.socket | None:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(timeout)
        try:
            s.connect((self._host, self._port))
            s.settimeout(1.5)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return s
        except OSError:
            s.close()
            return None

    def cmd(self, text: str) -> str:
        if self._sock is None:
            raise ConnectionError("OpenOCD socket closed")
        self._sock.sendall(text.encode("ascii") + b"\x1a")
        out = bytearray()
        while True:
            chunk = self._sock.recv(4096)
            if not chunk:
                raise ConnectionError("OpenOCD disconnected")
            out.extend(chunk)
            if out.endswith(b"\x1a"):
                return out[:-1].decode("utf-8", errors="ignore")

    def read_bytes(self, addr: int, n: int) -> bytes:
        res = self.cmd(f"read_memory 0x{addr:08x} 8 {n}")
        vals = [int(tok, 16) for tok in res.split() if tok.startswith("0x") or tok.startswith("0X")]
        if len(vals) != n:
            raise RuntimeError(f"Short read @ 0x{addr:08x} (got {len(vals)}/{n})")
        return bytes(vals)

    def read_u8(self, addr: int) -> int:
        return self.read_bytes(addr, 1)[0]

    def read_i16(self, addr: int) -> int:
        return struct.unpack("<h", self.read_bytes(addr, 2))[0]

    def read_i32(self, addr: int) -> int:
        return struct.unpack("<i", self.read_bytes(addr, 4))[0]

    def read_u32(self, addr: int) -> int:
        return struct.unpack("<I", self.read_bytes(addr, 4))[0]

    def write_u8(self, addr: int, val: int) -> None:
        self.cmd(f"mwb 0x{addr:08x} {val & 0xFF}")

    def write_i16(self, addr: int, val: int) -> None:
        self.cmd(f"mwh 0x{addr:08x} {val & 0xFFFF}")

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        if self._proc is not None:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=1.5)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
            self._proc = None


class StLinkWorker:
    """Background OpenOCD TCL worker polling all STM32 subsystems at ~15-20 Hz."""

    def __init__(
        self,
        on_update: Callable[[Stm32State], None],
        on_log: Callable[[str], None],
    ) -> None:
        self._on_update = on_update
        self._on_log = on_log
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._cmd_q: queue.Queue[tuple] = queue.Queue()
        self._elf = default_elf_path()
        self._prev_enc_l = 0
        self._prev_enc_r = 0
        self._prev_ts = 0.0

    def start(self, elf_path: Path) -> None:
        self.stop()
        self._elf = elf_path
        self._stop.clear()
        self._cmd_q = queue.Queue()
        self._thread = threading.Thread(target=self._run, daemon=True, name="kati-stlink")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None

    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def send_motor(self, ch: str) -> None:
        if self.is_running() and ch:
            self._cmd_q.put(("motor", ord(ch[0])))

    def send_speed(self, spd: int) -> None:
        if self.is_running():
            self._cmd_q.put(("speed", max(0, min(255, int(spd)))))

    def send_raw_lr(self, left_pwm: int, right_pwm: int) -> None:
        if self.is_running():
            l = max(-255, min(255, int(left_pwm)))
            r = max(-255, min(255, int(right_pwm)))
            self._cmd_q.put(("raw_lr", l, r))

    def send_servo(self, ch: int, deg: int) -> None:
        if self.is_running() and 0 <= ch < 4:
            self._cmd_q.put(("servo", ch, int(deg)))

    def send_servo_us_override(self, ch: int, us: int, beat: int) -> None:
        """Hold servo ch at raw pulse us (500..2500, or 0 to release) and bump g_servo_cal_beat."""
        if self.is_running() and 0 <= ch < 4:
            self._cmd_q.put(("servo_us", ch, max(0, min(2500, int(us))), beat & 0xFF))

    def send_servo_cal_beat(self, beat: int) -> None:
        if self.is_running():
            self._cmd_q.put(("servo_beat", beat & 0xFF))

    def send_tof_rescan(self) -> None:
        if self.is_running():
            self._cmd_q.put(("tof_scan",))

    def send_ir_mode(self, mode: int) -> None:
        """Line-bar IR LED mode: 0=off, 1=auto (only line follow/cal), 2=always on."""
        if self.is_running():
            self._cmd_q.put(("ir_cmd", max(0, min(2, int(mode)))))

    def send_ir_enable(self, on: bool) -> None:
        self.send_ir_mode(2 if on else 0)

    def send_ir_cal(self) -> None:
        if self.is_running():
            self._cmd_q.put(("ir_cal",))

    def send_esp_cmd(self, ch: str) -> None:
        if self.is_running() and ch:
            self._cmd_q.put(("esp_cmd", ord(ch[0])))

    def send_oled_page(self, page: int) -> None:
        if self.is_running() and 0 <= page < 5:
            self._cmd_q.put(("oled_page", page))

    def _emit_status(self, msg: str, connected: bool = False) -> None:
        s = Stm32State(stlink_connected=connected, stlink_status=msg, source="ST-LINK" if connected else "NONE")
        self._on_update(s)

    def _run(self) -> None:
        try:
            syms = load_elf_symbols(self._elf)
            self._on_log(f"[ST-LINK] Loaded {len(syms)} symbols from {self._elf.name}")
        except Exception as exc:
            self._on_log(f"[ST-LINK] {exc}")
            self._emit_status(str(exc), connected=False)
            return

        has_raw = all(k in syms for k in ("g_mot_raw_l", "g_mot_raw_r", "g_mot_raw_req"))
        cwd = self._elf.parent

        while not self._stop.is_set():
            ocd = _OcdClient()
            try:
                self._emit_status("Starting OpenOCD / connecting to ST-Link...")
                ocd.connect(cwd=cwd, spawn_if_needed=True)
                self._on_log("[ST-LINK] Connected to STM32H743 over OpenOCD TCL (port 6666)")

                rate_hz = 0.0
                last_t = time.monotonic()
                poll_idx = 0
                # Cached slower-changing fields
                slow = {
                    "sd_state": 0, "sd_file": 0, "sd_bytes": 0, "sd_errors": 0,
                    "sd_dropped": 0, "sd_max_write_us": 0,
                    "loop_hz": 0, "loop_max_us": 0,
                    "oled_page": 0, "oled_on": False, "oled_menu": False,
                    "joy_keys": 0, "rgb_led": 0, "reset_cause": 0,
                    "vis_rx": 0, "vis_obj": 0, "vis_path": 0, "vis_floor": 0,
                    "vis_gdeg": 0, "vis_gcm": 0, "vis_odx": 0, "vis_lerr": 0,
                    "servo_deg": [62, 10, 34, 0],
                    "servo_us": [0, 0, 0, 0],
                    "servo_on": 0,
                }

                while not self._stop.is_set():
                    # 1) Flush queued writes immediately for low-latency motor/servo control
                    while True:
                        try:
                            cmd = self._cmd_q.get_nowait()
                        except queue.Empty:
                            break
                        self._exec_write(ocd, syms, has_raw, cmd)

                    # 2) Fast telemetry read (~20 Hz): ToF + Line + Motors + Pose
                    tof_b = ocd.read_bytes(syms["g_tof"], 36)
                    ir_b = ocd.read_bytes(syms["g_ir"], 36)

                    enc_l = ocd.read_i32(syms["g_enc_left"]) if "g_enc_left" in syms else 0
                    enc_r = ocd.read_i32(syms["g_enc_right"]) if "g_enc_right" in syms else 0
                    pwm_l = ocd.read_i16(syms["g_pwm_left"]) if "g_pwm_left" in syms else 0
                    pwm_r = ocd.read_i16(syms["g_pwm_right"]) if "g_pwm_right" in syms else 0
                    mot_base = ocd.read_i16(syms["g_mot_base"]) if "g_mot_base" in syms else 160
                    mot_mode = chr(ocd.read_u8(syms["g_mot_mode"])) if "g_mot_mode" in syms else "x"

                    pose_live = "g_pose_x_mm" in syms and "g_gyro_ok" in syms
                    pose_x = ocd.read_i32(syms["g_pose_x_mm"]) if pose_live else 0
                    pose_y = ocd.read_i32(syms["g_pose_y_mm"]) if pose_live else 0
                    hd_cdeg = ocd.read_i32(syms["g_heading_cdeg"]) if pose_live else 9000
                    hde_cdeg = ocd.read_i32(syms["g_heading_enc_cdeg"]) if "g_heading_enc_cdeg" in syms else hd_cdeg
                    gz_cdps = ocd.read_i32(syms["g_gyro_rate_cdps"]) if "g_gyro_rate_cdps" in syms else 0
                    gyro_ok = (ocd.read_u8(syms["g_gyro_ok"]) != 0) if pose_live else False

                    # 3) Medium-rate reads (every 4th pass ~5 Hz): servos, vision RX, cockpit, SD
                    if poll_idx % 4 == 0:
                        if "g_servo_deg" in syms:
                            sb = ocd.read_bytes(syms["g_servo_deg"], 8)
                            slow["servo_deg"] = list(struct.unpack("<4h", sb))
                        if "g_servo_us" in syms:
                            sub = ocd.read_bytes(syms["g_servo_us"], 8)
                            slow["servo_us"] = list(struct.unpack("<4H", sub))
                        if "g_servo_on" in syms:
                            slow["servo_on"] = ocd.read_u8(syms["g_servo_on"])
                        if "g_vision_rx_count" in syms:
                            slow["vis_rx"] = ocd.read_u32(syms["g_vision_rx_count"])
                            slow["vis_obj"] = ocd.read_u8(syms["g_vision_obj"]) if "g_vision_obj" in syms else 0
                            slow["vis_path"] = ocd.read_u8(syms["g_vision_path"]) if "g_vision_path" in syms else 0
                            slow["vis_floor"] = ocd.read_u8(syms["g_vision_floor"]) if "g_vision_floor" in syms else 0
                            slow["vis_gdeg"] = ocd.read_i16(syms["g_vision_gap_deg"]) if "g_vision_gap_deg" in syms else 0
                            slow["vis_gcm"] = ocd.read_i16(syms["g_vision_gap_cm"]) if "g_vision_gap_cm" in syms else 0
                            slow["vis_odx"] = ocd.read_i16(syms["g_vision_obj_dx"]) if "g_vision_obj_dx" in syms else 0
                            slow["vis_lerr"] = ocd.read_i16(syms["g_vision_line_err"]) if "g_vision_line_err" in syms else 0
                        if "g_joy_keys" in syms:
                            slow["joy_keys"] = ocd.read_u8(syms["g_joy_keys"])
                        if "g_rgb_led" in syms:
                            slow["rgb_led"] = ocd.read_u8(syms["g_rgb_led"])
                        if "g_oled_page" in syms:
                            slow["oled_page"] = ocd.read_u8(syms["g_oled_page"])
                            slow["oled_on"] = ocd.read_u8(syms["g_oled_on"]) != 0 if "g_oled_on" in syms else False
                            slow["oled_menu"] = ocd.read_u8(syms["g_oled_menu"]) != 0 if "g_oled_menu" in syms else False
                        if "g_loop_hz" in syms:
                            slow["loop_hz"] = ocd.read_u32(syms["g_loop_hz"])
                            slow["loop_max_us"] = ocd.read_u32(syms["g_loop_max_us"]) if "g_loop_max_us" in syms else 0
                        if "g_sd_state" in syms:
                            slow["sd_state"] = ocd.read_u8(syms["g_sd_state"])
                            slow["sd_file"] = ocd.read_u32(syms["g_sd_file"]) if "g_sd_file" in syms else 0
                            slow["sd_bytes"] = ocd.read_u32(syms["g_sd_bytes"]) if "g_sd_bytes" in syms else 0
                            slow["sd_errors"] = ocd.read_u32(syms["g_sd_errors"]) if "g_sd_errors" in syms else 0
                            slow["sd_dropped"] = ocd.read_u32(syms["g_sd_dropped"]) if "g_sd_dropped" in syms else 0
                            slow["sd_max_write_us"] = ocd.read_u32(syms["g_sd_max_write_us"]) if "g_sd_max_write_us" in syms else 0
                        slow["reset_cause"] = ocd.read_u8(syms["g_reset_cause"])
                    poll_idx += 1

                    now = time.monotonic()
                    dt = max(1e-3, now - last_t)
                    last_t = now
                    rate_hz = (1.0 / dt) if rate_hz == 0.0 else (0.8 * rate_hz + 0.2 / dt)

                    vel_l, vel_r = 0.0, 0.0
                    if self._prev_ts > 0.0:
                        vdt = max(1e-3, now - self._prev_ts)
                        vel_l = (enc_l - self._prev_enc_l) * MM_PER_TICK / vdt
                        vel_r = (enc_r - self._prev_enc_r) * MM_PER_TICK / vdt
                    self._prev_enc_l, self._prev_enc_r, self._prev_ts = enc_l, enc_r, now

                    s = Stm32State(
                        stlink_connected=True,
                        stlink_status=f"ST-Link live ({rate_hz:.0f} Hz)",
                        stlink_hz=rate_hz,
                        stlink_has_raw_motor=has_raw,
                        last_telem_ts=now,
                        source="ST-LINK",
                        tof_live=True,
                        tof_online=tof_b[0],
                        tof_present=tof_b[1],
                        tof_mm=list(struct.unpack_from("<8H", tof_b, 2)),
                        tof_status=list(tof_b[18:26]),
                        tof_fails=list(tof_b[26:34]),
                        ir_live=True,
                        ir_on=ir_b[34] != 0,
                        ir_raw=list(struct.unpack_from("<8H", ir_b, 0)),
                        ir_norm=list(struct.unpack_from("<8H", ir_b, 16)),
                        ir_pos=struct.unpack_from("<h", ir_b, 32)[0],
                        ir_has_raw=True,
                        mot_live=True,
                        enc_l=enc_l,
                        enc_r=enc_r,
                        pwm_l=pwm_l,
                        pwm_r=pwm_r,
                        mot_base=mot_base,
                        mot_mode=mot_mode if mot_mode.isprintable() else "x",
                        vel_l_mms=vel_l,
                        vel_r_mms=vel_r,
                        pose_live=pose_live,
                        pose_x_mm=pose_x,
                        pose_y_mm=pose_y,
                        heading_deg=hd_cdeg / 100.0,
                        heading_enc_deg=hde_cdeg / 100.0,
                        gyro_dps=gz_cdps / 100.0,
                        gyro_ok=gyro_ok,
                        servo_live="g_servo_deg" in syms,
                        servo_deg=list(slow["servo_deg"]),
                        servo_us=list(slow["servo_us"]),
                        servo_has_us="g_servo_us" in syms,
                        servo_on_mask=slow["servo_on"],
                        servo_has_on_mask="g_servo_on" in syms,
                        vision_rx_count=slow["vis_rx"],
                        vision_obj=slow["vis_obj"],
                        vision_path=slow["vis_path"],
                        vision_floor=slow["vis_floor"],
                        vision_gap_deg=slow["vis_gdeg"],
                        vision_gap_cm=slow["vis_gcm"],
                        vision_obj_dx=slow["vis_odx"],
                        vision_line_err=slow["vis_lerr"],
                        sd_live="g_sd_state" in syms,
                        sd_state=slow["sd_state"],
                        sd_file=slow["sd_file"],
                        sd_bytes=slow["sd_bytes"],
                        sd_errors=slow["sd_errors"],
                        sd_dropped=slow["sd_dropped"],
                        sd_max_write_us=slow["sd_max_write_us"],
                        loop_hz=slow["loop_hz"],
                        loop_max_us=slow["loop_max_us"],
                        oled_page=slow["oled_page"],
                        oled_on=slow["oled_on"],
                        oled_menu=slow["oled_menu"],
                        joy_keys=slow["joy_keys"],
                        rgb_led=slow["rgb_led"],
                        reset_cause=slow["reset_cause"],
                    )
                    self._on_update(s)
                    time.sleep(0.04)

            except Exception as exc:
                self._on_log(f"[ST-LINK] {exc}")
                self._emit_status(f"ST-Link disconnected: {exc}", connected=False)
            finally:
                ocd.close()

            for _ in range(20):
                if self._stop.is_set():
                    break
                time.sleep(0.1)

    def _exec_write(self, ocd: _OcdClient, syms: dict[str, int], has_raw: bool, cmd: tuple) -> None:
        kind = cmd[0]
        if kind == "motor" and "g_mot_cmd" in syms:
            ocd.write_u8(syms["g_mot_cmd"], cmd[1])
        elif kind == "speed" and "g_mot_speed_req" in syms:
            ocd.write_i16(syms["g_mot_speed_req"], cmd[1])
        elif kind == "raw_lr":
            if has_raw:
                ocd.write_i16(syms["g_mot_raw_l"], cmd[1])
                ocd.write_i16(syms["g_mot_raw_r"], cmd[2])
                ocd.write_u8(syms["g_mot_raw_req"], 1)
            elif cmd[1] == 0 and cmd[2] == 0 and "g_mot_cmd" in syms:
                ocd.write_u8(syms["g_mot_cmd"], ord("x"))
        elif kind == "servo" and "g_servo_req" in syms:
            ch, deg = cmd[1], cmd[2]
            ocd.write_i16(syms["g_servo_req"] + 2 * ch, deg)
        elif kind == "servo_us" and "g_servo_us_req" in syms:
            ch, us, beat = cmd[1], cmd[2], cmd[3]
            ocd.write_i16(syms["g_servo_us_req"] + 2 * ch, us)
            if "g_servo_cal_beat" in syms:
                ocd.write_u8(syms["g_servo_cal_beat"], beat)
        elif kind == "servo_beat" and "g_servo_cal_beat" in syms:
            ocd.write_u8(syms["g_servo_cal_beat"], cmd[1])
        elif kind == "tof_scan" and "g_tof_rescan_cmd" in syms:
            ocd.write_u8(syms["g_tof_rescan_cmd"], 1)
        elif kind == "ir_cmd" and "g_qtr_ir_cmd" in syms:
            ocd.write_u8(syms["g_qtr_ir_cmd"], cmd[1])
        elif kind == "ir_cal" and "g_qtr_cal_req" in syms:
            ocd.write_u8(syms["g_qtr_cal_req"], 1)
        elif kind == "esp_cmd" and "g_esp_cmd" in syms:
            ocd.write_u8(syms["g_esp_cmd"], cmd[1])
        elif kind == "oled_page" and "g_oled_page_req" in syms:
            ocd.write_u8(syms["g_oled_page_req"], cmd[1])
