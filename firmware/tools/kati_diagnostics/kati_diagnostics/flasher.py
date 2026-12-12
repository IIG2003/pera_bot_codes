"""Wired firmware builder & uploader for KATI (ESP32-CAM, STM32H743, Dongle, Motor Bench).

Supports one-click switching between:
  - Whole Autonomous Competition Firmware (ESP32-CAM wireless OFF + STM32 PB_COMPETITION_MODE=ON)
  - App Test / Bench Debug Firmware (ESP32-CAM Bluetooth SPP or ESP-NOW + Wired USB, STM32 Bench Test)
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import shutil
import subprocess
import threading
from typing import Callable


def repo_paths() -> tuple[Path, Path]:
    """Return (repo_root, firmware_dir)."""
    here = Path(__file__).resolve()
    fw_dir = here.parents[3]  # .../firmware
    return fw_dir.parent, fw_dir


@dataclass(frozen=True)
class FlashProfile:
    id: str
    category: str  # "autonomous" | "test" | "accessory"
    title: str
    board: str  # "esp32cam" | "stm32_stlink" | "stm32_dfu" | "dongle" | "motor"
    needs_serial_port: bool
    needs_stlink: bool
    summary: str
    required_tools_build: tuple[str, ...]
    required_tools_upload: tuple[str, ...]


PROFILES: tuple[FlashProfile, ...] = (
    # ---- Whole Autonomous Drive Firmware (Competition Lockdown) ----
    FlashProfile(
        id="esp32cam_auto",
        category="autonomous",
        title="ESP32-CAM · Whole Autonomous (Wireless OFF)",
        board="esp32cam",
        needs_serial_port=True,
        needs_stlink=False,
        summary="ENABLE_BT=0, ENABLE_ESPNOW=0. 100% competition-legal: Wi-Fi & Bluetooth completely disabled, OV3660 CV + STM32 UART2 ($PB) full speed.",
        required_tools_build=("arduino-cli",),
        required_tools_upload=("arduino-cli",),
    ),
    FlashProfile(
        id="stm32_auto_stlink",
        category="autonomous",
        title="STM32H743 · Whole Autonomous Drive (ST-Link)",
        board="stm32_stlink",
        needs_serial_port=False,
        needs_stlink=True,
        summary="PB_COMPETITION_MODE=ON. Auto-starts full run 'A' 2 s after battery power-on (hold K1 to cancel), plus OLED/K2 start, right-encoder sign fix, runaway guard & late-boot ToF probe.",
        required_tools_build=("cmake", "ninja", "arm-none-eabi-gcc"),
        required_tools_upload=("cmake", "ninja", "arm-none-eabi-gcc", "openocd"),
    ),
    FlashProfile(
        id="stm32_auto_dfu",
        category="autonomous",
        title="STM32H743 · Whole Autonomous Drive (USB DFU)",
        board="stm32_dfu",
        needs_serial_port=False,
        needs_stlink=False,
        summary="Same Whole Autonomous STM32 firmware (2 s power-on auto-start, runaway guard, right-encoder fix) over direct USB-C DFU (hold BOOT0 + tap NRST first).",
        required_tools_build=("cmake", "ninja", "arm-none-eabi-gcc"),
        required_tools_upload=("cmake", "ninja", "arm-none-eabi-gcc", "dfu-util"),
    ),
    # ---- App Test / Bench Debug Firmware ----
    FlashProfile(
        id="esp32cam_bt",
        category="test",
        title="ESP32-CAM · App Test (Bluetooth 'KATI-BOT' + Wire USB)",
        board="esp32cam",
        needs_serial_port=True,
        needs_stlink=False,
        summary="ENABLE_BT=1, ENABLE_ESPNOW=0. Live camera feed + all STM32 telemetry & motor/servo control over laptop Bluetooth OR wired USB.",
        required_tools_build=("arduino-cli",),
        required_tools_upload=("arduino-cli",),
    ),
    FlashProfile(
        id="esp32cam_espnow",
        category="test",
        title="ESP32-CAM · App Test (ESP-NOW Dongle + Wire USB)",
        board="esp32cam",
        needs_serial_port=True,
        needs_stlink=False,
        summary="ENABLE_ESPNOW=1, ENABLE_BT=0. High-FPS wireless video + OTA via ESP32U dongle, plus automatic Wired USB fallback.",
        required_tools_build=("arduino-cli",),
        required_tools_upload=("arduino-cli",),
    ),
    FlashProfile(
        id="stm32_test_stlink",
        category="test",
        title="STM32H743 · App Test & Full Diagnostics (ST-Link)",
        board="stm32_stlink",
        needs_serial_port=False,
        needs_stlink=True,
        summary="PB_COMPETITION_MODE=OFF (bench-safe: 2 s power-on auto-start OFF). Right-encoder fix, runaway guard, riding, individual L/R motors, raw servo pulse cal & remote missions.",
        required_tools_build=("cmake", "ninja", "arm-none-eabi-gcc"),
        required_tools_upload=("cmake", "ninja", "arm-none-eabi-gcc", "openocd"),
    ),
    FlashProfile(
        id="stm32_test_dfu",
        category="test",
        title="STM32H743 · App Test & Full Diagnostics (USB DFU)",
        board="stm32_dfu",
        needs_serial_port=False,
        needs_stlink=False,
        summary="Same App Test STM32 firmware uploaded over direct USB-C DFU (hold BOOT0 + tap NRST first).",
        required_tools_build=("cmake", "ninja", "arm-none-eabi-gcc"),
        required_tools_upload=("cmake", "ninja", "arm-none-eabi-gcc", "dfu-util"),
    ),
    # ---- Bench Accessories ----
    FlashProfile(
        id="dongle",
        category="accessory",
        title="ESP32-WROOM-32U · Wireless Dongle Bridge",
        board="dongle",
        needs_serial_port=True,
        needs_stlink=False,
        summary="Flashes firmware/espnow-dongle to the USB ESP32U dongle (921600 baud bridge for ESP-NOW mode).",
        required_tools_build=("arduino-cli",),
        required_tools_upload=("arduino-cli",),
    ),
    FlashProfile(
        id="motor_bench",
        category="accessory",
        title="ESP32 Standalone Motor Test Bench (motor.ino)",
        board="motor",
        needs_serial_port=True,
        needs_stlink=False,
        summary="Flashes motor/motor.ino to a standalone ESP32-WROOM-32 bench test rig (TB6612FNG + 2x N20).",
        required_tools_build=("arduino-cli",),
        required_tools_upload=("arduino-cli",),
    ),
)

PROFILE_BY_ID: dict[str, FlashProfile] = {p.id: p for p in PROFILES}


def check_toolchains() -> dict[str, str | None]:
    tools = ("arduino-cli", "cmake", "ninja", "arm-none-eabi-gcc", "arm-none-eabi-nm", "openocd", "dfu-util")
    return {t: shutil.which(t) for t in tools}


def build_commands(profile_id: str, upload: bool, port: str = "") -> list[tuple[Path, list[str]]]:
    """Return ordered list of (cwd, argv) commands for building (and optionally uploading) a profile."""
    repo_root, fw_dir = repo_paths()
    inc_dir = str((fw_dir / "common").resolve())
    esp_cam_dir = fw_dir / "esp32cam"
    stm_dir = fw_dir / "stm32h7"
    dongle_dir = fw_dir / "espnow-dongle"
    motor_dir = repo_root / "motor"

    if profile_id in ("esp32cam_auto", "esp32cam_bt", "esp32cam_espnow"):
        flags = {
            "esp32cam_auto": f"-I{inc_dir} -DENABLE_BT=0 -DENABLE_ESPNOW=0",
            "esp32cam_bt": f"-I{inc_dir} -DENABLE_BT=1 -DENABLE_ESPNOW=0",
            "esp32cam_espnow": f"-I{inc_dir} -DENABLE_BT=0 -DENABLE_ESPNOW=1",
        }[profile_id]
        cmd = [
            "arduino-cli",
            "compile",
            "--fqbn",
            "esp32:esp32:esp32cam:PartitionScheme=min_spiffs",
            "--build-property",
            f"compiler.cpp.extra_flags={flags}",
        ]
        if upload:
            if not port:
                raise ValueError("Select the ESP32-CAM's wired USB serial port (macOS /dev/cu.usbserial-*, Linux /dev/ttyUSB*) before uploading. Close any program holding that port first.")
            cmd.extend(["--upload", "-p", port])
        cmd.append(".")
        return [(esp_cam_dir, cmd)]

    if profile_id in ("stm32_auto_stlink", "stm32_test_stlink", "stm32_auto_dfu", "stm32_test_dfu"):
        comp = "ON" if "auto" in profile_id else "OFF"
        cmds: list[tuple[Path, list[str]]] = [
            (stm_dir, ["cmake", "-B", "build", "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release", f"-DPB_COMPETITION_MODE={comp}"]),
            (stm_dir, ["cmake", "--build", "build"]),
        ]
        if upload:
            if profile_id.endswith("_stlink"):
                cmds.append((
                    stm_dir,
                    [
                        "openocd",
                        "-f",
                        "interface/stlink.cfg",
                        "-f",
                        "target/stm32h7x.cfg",
                        "-c",
                        "program build/perabots_stm32h7.elf verify reset exit",
                    ],
                ))
            else:
                cmds.append((stm_dir, ["dfu-util", "-a", "0", "-s", "0x08000000:leave", "-D", "build/perabots_stm32h7.bin"]))
        return cmds

    if profile_id == "dongle":
        cmd = [
            "arduino-cli",
            "compile",
            "--fqbn",
            "esp32:esp32:esp32",
            "--build-property",
            f"compiler.cpp.extra_flags=-I{inc_dir}",
        ]
        if upload:
            if not port:
                raise ValueError("Select the ESP32U Dongle USB serial port before uploading.")
            cmd.extend(["--upload", "-p", port])
        cmd.append(".")
        return [(dongle_dir, cmd)]

    if profile_id == "motor_bench":
        fqbn = "esp32:esp32:esp32:UploadSpeed=115200" if upload else "esp32:esp32:esp32"
        cmd = ["arduino-cli", "compile", "--fqbn", fqbn]
        if upload:
            if not port:
                raise ValueError("Select the ESP32 Motor Bench USB serial port before uploading.")
            cmd.extend(["--upload", "-p", port])
        cmd.append(".")
        return [(motor_dir, cmd)]

    raise KeyError(f"Unknown flash profile: {profile_id}")


class FlashWorker:
    """Runs multi-step build/flash commands in a background thread with live output streaming."""

    def __init__(
        self,
        on_line: Callable[[str], None],
        on_done: Callable[[bool, str, str], None],  # (ok, profile_id, summary)
    ) -> None:
        self._on_line = on_line
        self._on_done = on_done
        self._thread: threading.Thread | None = None
        self._proc: subprocess.Popen | None = None
        self._cancel = threading.Event()

    def is_busy(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def cancel(self) -> None:
        self._cancel.set()
        proc = self._proc
        if proc is not None:
            try:
                proc.terminate()
            except Exception:
                pass

    def run(self, profile_id: str, upload: bool, port: str = "") -> None:
        if self.is_busy():
            self._on_line("[FLASH] Another build/upload job is already running.")
            return
        prof = PROFILE_BY_ID[profile_id]
        need = prof.required_tools_upload if upload else prof.required_tools_build
        missing = [t for t in need if shutil.which(t) is None]
        if missing:
            hint = (
                "Fedora install hint: sudo dnf install arm-none-eabi-gcc-cs arm-none-eabi-gcc-cs-c++ "
                "arm-none-eabi-newlib arm-none-eabi-binutils openocd dfu-util"
                if any(t in missing for t in ("arm-none-eabi-gcc", "openocd", "dfu-util"))
                else "Install missing CLI tool and ensure it is in PATH."
            )
            msg = f"Missing required tool(s): {', '.join(missing)}. {hint}"
            self._on_line(f"[FLASH ERROR] {msg}")
            self._on_done(False, profile_id, msg)
            return
        try:
            cmds = build_commands(profile_id, upload=upload, port=port)
        except Exception as exc:
            self._on_line(f"[FLASH ERROR] {exc}")
            self._on_done(False, profile_id, str(exc))
            return

        self._cancel.clear()
        self._thread = threading.Thread(
            target=self._worker,
            args=(profile_id, prof.title, upload, cmds),
            daemon=True,
            name="kati-flasher",
        )
        self._thread.start()

    def _worker(self, profile_id: str, title: str, upload: bool, cmds: list[tuple[Path, list[str]]]) -> None:
        verb = "BUILD + UPLOAD" if upload else "BUILD ONLY"
        self._on_line(f"=== {verb}: {title} ===")
        for idx, (cwd, argv) in enumerate(cmds, start=1):
            if self._cancel.is_set():
                self._on_done(False, profile_id, "Cancelled by user.")
                return
            self._on_line(f"[{idx}/{len(cmds)}] ({cwd.name}) $ {' '.join(argv)}")
            try:
                proc = subprocess.Popen(
                    argv,
                    cwd=str(cwd),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                )
                self._proc = proc
                assert proc.stdout is not None
                for line in proc.stdout:
                    self._on_line(line.rstrip("\r\n"))
                rc = proc.wait()
                self._proc = None
                if self._cancel.is_set():
                    self._on_done(False, profile_id, "Cancelled by user.")
                    return
                if rc != 0:
                    msg = f"Command failed with exit code {rc}."
                    self._on_line(f"[FLASH FAILED] {msg}")
                    self._on_done(False, profile_id, msg)
                    return
            except Exception as exc:
                self._proc = None
                msg = f"Failed to execute {argv[0]}: {exc}"
                self._on_line(f"[FLASH ERROR] {msg}")
                self._on_done(False, profile_id, msg)
                return

        done_msg = f"{verb} SUCCEEDED: {title}"
        self._on_line(f"=== {done_msg} ===")
        self._on_done(True, profile_id, done_msg)
