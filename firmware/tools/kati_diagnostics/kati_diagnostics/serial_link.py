"""Serial & stream parser for ESP32-CAM Wired USB (115200), ESP-NOW Dongle (921600), and Bluetooth SPP.

Shared StreamParser decodes:
  - Binary video frames: 0xAA 0x55 0xFE 0xED + u16 meta_len + u32 jpg_len + JSON + JPEG
  - Dongle diagnostics:  @D{...}\n
  - Telemetry lines:     @T{...}\n (5 Hz ToF/IR/camera state and 20 Hz {"enc":...} drive/pose)
"""

from __future__ import annotations

import glob
import json
from pathlib import Path
import queue
import struct
import threading
import time
from typing import Callable

import serial
from serial.tools import list_ports

from .state import CameraState

MAGIC = b"\xAA\x55\xFE\xED"

_STLINK_PIDS = {
    "3748": "ST-LINK/V2",
    "374b": "ST-LINK/V2-1",
    "374e": "ST-LINK/V3",
    "374f": "ST-LINK/V3",
    "3752": "ST-LINK/V2-1",
    "3754": "ST-LINK/V3",
}


def detect_usb_debuggers() -> dict[str, list[str]]:
    """Detect plugged-in STM32 ST-Link probes and STM32 USB DFU devices on Linux sysfs."""
    res: dict[str, list[str]] = {"stlink": [], "dfu": []}
    sys_usb = Path("/sys/bus/usb/devices")
    if not sys_usb.exists():
        return res
    for dev in sys_usb.iterdir():
        vid_f = dev / "idVendor"
        pid_f = dev / "idProduct"
        if not (vid_f.exists() and pid_f.exists()):
            continue
        try:
            vid = vid_f.read_text().strip().lower()
            pid = pid_f.read_text().strip().lower()
        except OSError:
            continue
        if vid != "0483":
            continue
        if pid in _STLINK_PIDS:
            res["stlink"].append(f"{_STLINK_PIDS[pid]} (0483:{pid})")
        elif pid == "df11":
            res["dfu"].append("STM32 USB DFU (0483:df11)")
    return res


def list_serial_ports() -> list[tuple[str, str]]:
    """Return list of (device_path, human_label) for real USB / RFCOMM serial ports (excludes dummy ttyS*)."""
    found: list[tuple[str, str]] = []
    seen: set[str] = set()
    for p in sorted(list_ports.comports(), key=lambda x: x.device):
        dev = p.device
        if not dev or dev in seen:
            continue
        # Skip Linux phantom motherboard /dev/ttyS0..ttyS31 entries with no hardware behind them
        if dev.startswith("/dev/ttyS") and p.vid is None and (not p.hwid or p.hwid.lower() == "n/a"):
            continue
        desc = p.description or "Serial"
        if p.vid is not None and p.pid is not None:
            desc = f"{desc} ({p.vid:04x}:{p.pid:04x})"
        found.append((dev, f"{dev} — {desc}"))
        seen.add(dev)
    for pat in (
        "/dev/ttyUSB*",
        "/dev/ttyACM*",
        "/dev/rfcomm*",
        "/dev/cu.usbserial*",
        "/dev/cu.SLAB*",
        "/dev/cu.wchusbserial*",
        "/dev/cu.KATI*",
    ):
        for dev in sorted(glob.glob(pat)):
            if dev not in seen:
                tag = "Bluetooth RFCOMM" if "rfcomm" in dev else dev
                found.append((dev, f"{dev} — {tag}" if tag != dev else dev))
                seen.add(dev)
    return found


def _parse_csv_ints(s: str, count: int, default: int = 0) -> list[int]:
    out = [default] * count
    if not s:
        return out
    parts = s.split(",")
    for i in range(min(count, len(parts))):
        try:
            out[i] = int(parts[i].strip())
        except ValueError:
            pass
    return out


class StreamParser:
    """Protocol decoder shared by Wired USB, ESP-NOW Dongle, and Bluetooth SPP transports."""

    def __init__(
        self,
        cam: CameraState,
        on_camera: Callable[[CameraState], None],
        on_stm32_serial: Callable[[dict], None],
    ) -> None:
        self.cam = cam
        self._on_camera = on_camera
        self._on_stm32_serial = on_stm32_serial
        self._buf = bytearray()
        self._fps_count = 0
        self._fps_t0 = time.monotonic()

    def reset(self, cam: CameraState) -> None:
        self.cam = cam
        self._buf.clear()
        self._fps_count = 0
        self._fps_t0 = time.monotonic()

    def feed(self, chunk: bytes) -> int:
        if not chunk:
            return 0
        self.cam.bytes_rx += len(chunk)
        self._buf.extend(chunk)
        n = self._process_buffer(self._buf)
        self._fps_count += n
        if len(self._buf) > 200_000:
            del self._buf[:-4096]
        self.tick_fps()
        return n

    def tick_fps(self) -> None:
        now = time.monotonic()
        dt = now - self._fps_t0
        if dt >= 1.0:
            self.cam.fps = self._fps_count / dt
            self.cam.streaming = (now - self.cam.last_frame_ts) < 2.5
            self._fps_count = 0
            self._fps_t0 = now
            self._on_camera(self.cam)

    def _consume_text_lines(self, data: bytes) -> None:
        idx = 0
        n = len(data)
        while idx < n:
            at = data.find(b"@", idx)
            if at < 0 or at + 3 > n:
                break
            tag = data[at + 1 : at + 2]
            if tag not in (b"D", b"T") or data[at + 2 : at + 3] != b"{":
                idx = at + 1
                continue
            nl = data.find(b"\n", at)
            if nl < 0:
                break
            raw_json = data[at + 2 : nl].decode("utf-8", errors="ignore").strip()
            idx = nl + 1
            try:
                obj = json.loads(raw_json)
            except json.JSONDecodeError:
                continue
            if tag == b"D":
                self._apply_dongle_json(obj)
            else:
                self._apply_telem_json(obj)

    def _apply_dongle_json(self, d: dict) -> None:
        self.cam.dongle_valid = True
        self.cam.dongle_paired = bool(d.get("paired", 0))
        self.cam.dongle_rssi = int(d.get("rssi", 0))
        self.cam.dongle_fok = int(d.get("fok", 0))
        self.cam.dongle_finc = int(d.get("finc", 0))
        self.cam.dongle_cmd_ok = int(d.get("cmdok", 0))
        self.cam.dongle_cmd_fail = int(d.get("cmdfail", 0))
        self._on_camera(self.cam)

    def _apply_telem_json(self, d: dict) -> None:
        if "enc" in d and "up" not in d:
            parts = str(d["enc"]).split(",")
            if len(parts) >= 6:
                try:
                    ev = {
                        "kind": "enc",
                        "t_ms": int(parts[0]),
                        "enc_l": int(parts[1]),
                        "enc_r": int(parts[2]),
                        "pwm_l": int(parts[3]),
                        "pwm_r": int(parts[4]),
                        "mot_base": int(parts[5]),
                    }
                    if len(parts) >= 12:
                        ev["has_pose"] = True
                        ev["pose_x_mm"] = int(parts[6])
                        ev["pose_y_mm"] = int(parts[7])
                        ev["heading_deg"] = int(parts[8]) / 100.0
                        ev["gyro_ok"] = int(parts[9]) != 0
                        ev["gyro_dps"] = int(parts[10]) / 100.0
                        ev["heading_enc_deg"] = int(parts[11]) / 100.0
                    self._on_stm32_serial(ev)
                except ValueError:
                    pass
            return

        self.cam.flash_level = int(d.get("flash", self.cam.flash_level))
        self.cam.res_mode = int(d.get("rmode", self.cam.res_mode))
        ev = {
            "kind": "sensors",
            "ir_live": bool(d.get("irlive", False)),
            "ir_on": bool(int(d.get("iron", 1))),
            "ir_pos": int(d.get("irpos", 0)),
            "ir_norm": _parse_csv_ints(str(d.get("ir", "")), 8, 0),
            "tof_live": bool(d.get("toflive", False)),
            "tof_mask": int(d.get("tofmask", 0)) & 0xFF,
            "tof_mm": _parse_csv_ints(str(d.get("tof", "")), 8, 2000),
        }
        self._on_stm32_serial(ev)

    def _apply_frame(self, meta_raw: bytes, jpg: bytes) -> None:
        try:
            m = json.loads(meta_raw.decode("utf-8", errors="ignore"))
        except json.JSONDecodeError:
            m = {}
        c = self.cam
        c.streaming = True
        c.last_frame_ts = time.monotonic()
        c.frame_seq += 1
        c.jpeg = jpg
        c.width = int(m.get("w", 0))
        c.height = int(m.get("h", 0))
        c.res_mode = int(m.get("rmode", c.res_mode))
        c.flash_level = int(m.get("flash", c.flash_level))
        c.stage = str(m.get("stage", "NEUTRAL"))
        c.msg = str(m.get("msg", ""))
        c.avg_r = int(m.get("r", 0))
        c.avg_g = int(m.get("g", 0))
        c.avg_b = int(m.get("b", 0))
        c.hue = float(m.get("hue", 0.0))
        c.sat = float(m.get("sat", 0.0))
        c.val = float(m.get("val", 0.0))
        c.pct_green = float(m.get("pg", 0.0))
        c.pct_yellow = float(m.get("py", 0.0))
        c.pct_red = float(m.get("pr", 0.0))
        c.pct_blue = float(m.get("pd", 0.0))
        c.obj_found = bool(m.get("of", False))
        c.bx = int(m.get("bx", 0))
        c.by = int(m.get("by", 0))
        c.bw = int(m.get("bw", 0))
        c.bh = int(m.get("bh", 0))
        c.obj_dx = int(m.get("odx", 0))
        c.obj_dist_cm = int(m.get("dist", 0))
        c.far_f = bool(m.get("ff", False))
        c.mid_f = bool(m.get("mf", False))
        c.near_f = bool(m.get("nf", False))
        c.far_x = int(m.get("fx", 0))
        c.mid_x = int(m.get("mx", 0))
        c.near_x = int(m.get("nx", 0))
        c.line_err = int(m.get("lerr", 0))
        c.line_angle = int(m.get("lang", 0))
        c.path_state = str(m.get("pstate", "STRAIGHT"))
        if "d_up" in m or "d_out" in m:
            c.cam_up_s = int(m.get("d_up", c.cam_up_s))
            c.cam_rst = str(m.get("d_rst", c.cam_rst))
            c.cam_heap = int(m.get("d_heap", c.cam_heap))
            c.cam_psram = int(m.get("d_psram", c.cam_psram))
            c.cam_cv_us = int(m.get("d_cvus", c.cam_cv_us))
            c.cam_jpg_us = int(m.get("d_jpgus", c.cam_jpg_us))
            c.cam_brownouts = int(m.get("d_bo", c.cam_brownouts))
            c.cam_rssi = int(m.get("d_rssi", c.cam_rssi))
            c.cam_paired = bool(m.get("d_paired", c.cam_paired))
            c.cam_out = str(m.get("d_out", c.cam_out))

        if "ir" in m or "tof" in m:
            ev = {
                "kind": "sensors",
                "ir_live": bool(m.get("irlive", False)),
                "ir_on": bool(int(m.get("iron", 1))),
                "ir_pos": int(m.get("irpos", 0)),
                "ir_norm": _parse_csv_ints(str(m.get("ir", "")), 8, 0),
                "tof_live": bool(m.get("toflive", False)),
                "tof_mask": int(m.get("tofmask", 0)) & 0xFF,
                "tof_mm": _parse_csv_ints(str(m.get("tof", "")), 8, 2000),
            }
            self._on_stm32_serial(ev)

        self._on_camera(c)

    def _process_buffer(self, buf: bytearray) -> int:
        frames = 0
        while True:
            pos = buf.find(MAGIC)
            if pos < 0:
                if len(buf) > 4:
                    nl = buf.rfind(b"\n")
                    if nl >= 0:
                        self._consume_text_lines(bytes(buf[: nl + 1]))
                        del buf[: nl + 1]
                    elif len(buf) > 2048:
                        del buf[:-64]
                break

            if pos > 0:
                self._consume_text_lines(bytes(buf[:pos]))
                del buf[:pos]

            if len(buf) < 10:
                break

            meta_len, jpg_len = struct.unpack_from("<HI", buf, 4)
            if meta_len > 4096 or jpg_len > 150_000:
                self.cam.bad_headers += 1
                del buf[:1]
                continue

            total = 10 + meta_len + jpg_len
            if len(buf) < total:
                break

            meta_raw = bytes(buf[10 : 10 + meta_len])
            jpg = bytes(buf[10 + meta_len : total])
            del buf[:total]
            self._apply_frame(meta_raw, jpg)
            frames += 1

        return frames


class SerialLinkWorker:
    """Background serial worker for Wired USB (115200) and ESP-NOW Dongle (921600)."""

    def __init__(
        self,
        on_camera: Callable[[CameraState], None],
        on_stm32_serial: Callable[[dict], None],
        on_log: Callable[[str], None],
    ) -> None:
        self._on_camera = on_camera
        self._on_stm32_serial = on_stm32_serial
        self._on_log = on_log
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._tx_q: queue.Queue[bytes] = queue.Queue()
        self._port = ""
        self._mode = "usb"
        self._baud = 115200
        self._cam = CameraState()
        self._parser = StreamParser(self._cam, on_camera, on_stm32_serial)

    def start(self, port: str, mode: str) -> None:
        self.stop()
        self._port = port
        self._mode = mode
        self._baud = 921600 if mode == "espnow" else 115200
        self._stop.clear()
        self._tx_q = queue.Queue()
        self._cam = CameraState(mode=mode, port=port, status=f"Connecting to {port} @ {self._baud}...")
        self._parser.reset(self._cam)
        self._on_camera(self._cam)
        self._thread = threading.Thread(target=self._run, daemon=True, name="kati-serial")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None
        self._cam.connected = False
        self._cam.streaming = False
        self._cam.status = "Disconnected"
        self._on_camera(self._cam)

    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def send_bytes(self, data: bytes) -> None:
        if self.is_running() and data:
            self._tx_q.put(data)

    def send_cmd(self, ch: str) -> None:
        if ch:
            self.send_bytes(ch.encode("ascii", errors="ignore")[:1])

    def send_passthrough(self, line: str) -> None:
        payload = f"!{line.strip()}\n".encode("ascii", errors="ignore")
        self.send_bytes(payload)

    def _open_port(self) -> serial.Serial:
        ser = serial.Serial()
        ser.port = self._port
        ser.baudrate = self._baud
        ser.timeout = 0.03
        ser.write_timeout = 0.2
        # Keep DTR/RTS low BEFORE open so ESP32-CAM / ESP32U dongle does not reboot
        ser.dtr = False
        ser.rts = False
        ser.open()
        try:
            ser.dtr = False
            ser.rts = False
        except Exception:
            pass
        return ser

    def _run(self) -> None:
        last_usb_hold = 0.0
        while not self._stop.is_set():
            ser: serial.Serial | None = None
            try:
                ser = self._open_port()
                self._cam.connected = True
                self._cam.status = f"Connected ({self._mode.upper()} · {self._port} @ {self._baud})"
                self._on_log(f"[SERIAL] Opened {self._port} @ {self._baud} ({self._mode})")
                self._on_camera(self._cam)

                if self._mode == "espnow":
                    ser.write(b"N")
                else:
                    ser.write(b"U")
                    last_usb_hold = time.monotonic()

                self._parser.reset(self._cam)
                while not self._stop.is_set():
                    now = time.monotonic()
                    if self._mode == "usb" and (now - last_usb_hold) >= 1.0:
                        ser.write(b"U")
                        last_usb_hold = now

                    while True:
                        try:
                            out = self._tx_q.get_nowait()
                        except queue.Empty:
                            break
                        ser.write(out)

                    chunk = ser.read(4096)
                    if chunk:
                        self._parser.feed(chunk)
                    else:
                        self._parser.tick_fps()

            except Exception as exc:
                self._cam.connected = False
                self._cam.streaming = False
                self._cam.status = f"Serial error: {exc}"
                self._on_log(f"[SERIAL] {exc}")
                self._on_camera(self._cam)
            finally:
                if ser is not None:
                    try:
                        ser.close()
                    except Exception:
                        pass

            for _ in range(15):
                if self._stop.is_set():
                    break
                time.sleep(0.1)
