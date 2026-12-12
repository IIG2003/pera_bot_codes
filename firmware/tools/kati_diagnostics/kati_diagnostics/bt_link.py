"""Native Bluetooth Classic SPP (RFCOMM) link via PySide6.QtBluetooth.

Connects directly to KATI's ESP32-CAM Bluetooth SPP service ("KATI-BOT", UUID 0x1101)
through Linux BlueZ / macOS IOBluetooth / Windows Winsock without needing /dev/rfcomm0 setup.
Streams the exact same binary video + JSON + @T telemetry protocol and sends motor/servo/cam commands.
"""

from __future__ import annotations

import shutil
import subprocess
from typing import Callable

from PySide6.QtCore import QObject, QTimer, Signal

try:
    from PySide6.QtBluetooth import (
        QBluetoothAddress,
        QBluetoothDeviceDiscoveryAgent,
        QBluetoothDeviceInfo,
        QBluetoothServiceInfo,
        QBluetoothSocket,
        QBluetoothUuid,
    )

    QT_BT_AVAILABLE = True
except Exception:
    QT_BT_AVAILABLE = False

from .serial_link import StreamParser
from .state import CameraState

SPP_UUID_STR = "{00001101-0000-1000-8000-00805f9b34fb}"


def list_paired_bt_devices() -> list[tuple[str, str]]:
    """Return known/paired Bluetooth devices as (mac_address, display_label) via bluetoothctl."""
    out: list[tuple[str, str]] = []
    seen: set[str] = set()
    btctl = shutil.which("bluetoothctl")
    if not btctl:
        return out
    try:
        proc = subprocess.run(
            [btctl, "devices"],
            capture_output=True,
            text=True,
            timeout=3,
            check=False,
        )
        for line in proc.stdout.splitlines():
            # Format: "Device AA:BB:CC:DD:EE:FF KATI-BOT"
            parts = line.strip().split(None, 2)
            if len(parts) >= 2 and parts[0] == "Device":
                mac = parts[1].upper()
                name = parts[2].strip() if len(parts) > 2 else mac
                if mac not in seen:
                    out.append((mac, f"{name} [{mac}]"))
                    seen.add(mac)
    except Exception:
        pass
    # Put KATI / ESP32 devices at the top
    out.sort(key=lambda item: (0 if ("KATI" in item[1].upper() or "ESP32" in item[1].upper()) else 1, item[1].lower()))
    return out


class BluetoothLink(QObject):
    """Qt event-loop-driven Bluetooth Classic SPP client + nearby device scanner."""

    device_found = Signal(str, str)  # (mac, label)
    scan_finished = Signal()

    def __init__(
        self,
        on_camera: Callable[[CameraState], None],
        on_stm32_serial: Callable[[dict], None],
        on_log: Callable[[str], None],
        parent: QObject | None = None,
    ) -> None:
        super().__init__(parent)
        self._on_camera = on_camera
        self._on_stm32_serial = on_stm32_serial
        self._on_log = on_log
        self._cam = CameraState(mode="bt")
        self._parser = StreamParser(self._cam, on_camera, on_stm32_serial)
        self._sock = None
        self._agent = None
        self._connected = False
        self._active = False
        self._mac = ""

        self._fps_timer = QTimer(self)
        self._fps_timer.setInterval(500)
        self._fps_timer.timeout.connect(self._on_fps_tick)

    def available(self) -> bool:
        return QT_BT_AVAILABLE

    def is_running(self) -> bool:
        return self._active

    def start_scan(self) -> None:
        if not QT_BT_AVAILABLE:
            self._on_log("[BT] PySide6.QtBluetooth is not available on this system.")
            self.scan_finished.emit()
            return
        if self._agent is not None:
            try:
                self._agent.stop()
            except Exception:
                pass
        self._agent = QBluetoothDeviceDiscoveryAgent(self)
        self._agent.setLowEnergyDiscoveryTimeout(0)
        self._agent.deviceDiscovered.connect(self._on_device_discovered)
        self._agent.finished.connect(self._on_scan_done)
        self._agent.errorOccurred.connect(self._on_scan_error)
        self._on_log("[BT] Scanning for nearby Bluetooth devices (look for KATI-BOT)...")
        self._agent.start(QBluetoothDeviceDiscoveryAgent.DiscoveryMethod.ClassicMethod)

    def _on_device_discovered(self, info: QBluetoothDeviceInfo) -> None:
        mac = info.address().toString().upper()
        name = info.name().strip() or mac
        if mac:
            self.device_found.emit(mac, f"{name} [{mac}]")

    def _on_scan_done(self) -> None:
        self._on_log("[BT] Bluetooth scan finished.")
        self.scan_finished.emit()

    def _on_scan_error(self, err) -> None:
        self._on_log(f"[BT] Scan error: {err}")
        self.scan_finished.emit()

    def start(self, mac_address: str) -> None:
        self.stop()
        if not QT_BT_AVAILABLE:
            self._cam = CameraState(mode="bt", status="QtBluetooth unavailable")
            self._on_camera(self._cam)
            self._on_log("[BT] QtBluetooth unavailable.")
            return
        self._mac = mac_address.strip().upper()
        self._active = True
        self._connected = False
        self._cam = CameraState(mode="bt", port=self._mac, status=f"Connecting BT SPP to {self._mac}...")
        self._parser.reset(self._cam)
        self._on_camera(self._cam)

        sock = QBluetoothSocket(QBluetoothServiceInfo.Protocol.RfcommProtocol, self)
        sock.connected.connect(self._on_connected)
        sock.disconnected.connect(self._on_disconnected)
        sock.readyRead.connect(self._on_ready_read)
        sock.errorOccurred.connect(self._on_error)
        self._sock = sock

        self._on_log(f"[BT] Opening RFCOMM SPP connection to {self._mac}...")
        sock.connectToService(QBluetoothAddress(self._mac), QBluetoothUuid(SPP_UUID_STR))
        self._fps_timer.start()

    def stop(self) -> None:
        self._fps_timer.stop()
        self._active = False
        self._connected = False
        if self._sock is not None:
            try:
                self._sock.disconnectFromService()
                self._sock.close()
                self._sock.deleteLater()
            except Exception:
                pass
            self._sock = None
        self._cam.connected = False
        self._cam.streaming = False
        self._cam.status = "Disconnected"
        self._on_camera(self._cam)

    def send_bytes(self, data: bytes) -> None:
        if self._sock is not None and self._connected and data:
            self._sock.write(data)

    def send_cmd(self, ch: str) -> None:
        if ch:
            self.send_bytes(ch.encode("ascii", errors="ignore")[:1])

    def send_passthrough(self, line: str) -> None:
        self.send_bytes(f"!{line.strip()}\n".encode("ascii", errors="ignore"))

    def _on_connected(self) -> None:
        self._connected = True
        self._cam.connected = True
        self._cam.status = f"Connected (BT SPP · {self._mac})"
        self._parser.reset(self._cam)
        self._on_log(f"[BT] Connected to {self._mac} (SPP RFCOMM). Releasing USB hold ('N').")
        # Release any prior USB hold on ESP32-CAM so video & telemetry flow over Bluetooth
        self.send_bytes(b"N")
        self._on_camera(self._cam)

    def _on_disconnected(self) -> None:
        self._connected = False
        self._cam.connected = False
        self._cam.streaming = False
        self._cam.status = f"Bluetooth disconnected ({self._mac})"
        self._on_log(f"[BT] Disconnected from {self._mac}")
        self._on_camera(self._cam)

    def _on_error(self, err) -> None:
        msg = self._sock.errorString() if self._sock is not None else str(err)
        self._connected = False
        self._cam.connected = False
        self._cam.streaming = False
        self._cam.status = f"BT error: {msg}"
        self._on_log(f"[BT] Error: {msg} (pair 'KATI-BOT' in Bluetooth settings first if needed)")
        self._on_camera(self._cam)

    def _on_ready_read(self) -> None:
        if self._sock is None:
            return
        data = bytes(self._sock.readAll())
        if data:
            self._parser.feed(data)

    def _on_fps_tick(self) -> None:
        if self._connected:
            self._parser.tick_fps()
