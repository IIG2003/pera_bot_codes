"""KATI Full Hardware Diagnostics — unified Linux/cross-platform PySide6 app.

Checks every component on KATI in one window:
  - Live ESP32-CAM video feed + CV overlays (ESP-NOW Dongle 921600 or Wired USB 115200)
  - Riding controls (W/A/S/D, Arrow keys, Q/E spin, Space STOP) + Individual Left/Right motor test & 1s encoder checks
  - 8x VL53L0X ToF radar & table + Rescan
  - 8-ch Analog Line Bar (raw, volts, norm, position) + IR toggle + Calibrate
  - MPU-6050/9250 Gyro + 2D Odometry map
  - 4x Servos (Lift, Grip, Cam Tilt, Cam Pan) + competition & horn-fit presets
  - Live Component Self-Check table + microSD + OLED + 7-key Joystick + RGB LED + Console
"""

from __future__ import annotations

from datetime import datetime
from pathlib import Path
import sys
import time

from PySide6.QtCore import QEvent, QObject, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPushButton,
    QScrollArea,
    QSlider,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from .bt_link import BluetoothLink, list_paired_bt_devices
from .demo_sim import DemoRobot
from .flasher import FlashWorker, PROFILE_BY_ID, check_toolchains
from .serial_link import SerialLinkWorker, detect_usb_debuggers, list_serial_ports
from .state import (
    CameraState,
    FLOOR_NAMES,
    MM_PER_TICK,
    OBJ_NAMES,
    OLED_PAGES,
    PATH_NAMES,
    RESET_NAMES,
    SD_NAMES,
    SERVO_SPECS,
    Stm32State,
    TOF_NAMES,
    servo_deg_to_us,
)
from .stlink_link import StLinkWorker, default_elf_path
from .widgets import (
    CameraViewWidget,
    CompassOdomWidget,
    JoystickWidget,
    LineBarWidget,
    TofRadarWidget,
    tof_color,
)

STYLESHEET = """
QMainWindow, QWidget {
    background-color: #0b1120;
    color: #e2e8f0;
    font-family: "Inter", "Segoe UI", "Ubuntu", sans-serif;
    font-size: 12px;
}
QGroupBox {
    background-color: #111827;
    border: 1px solid #1e293b;
    border-radius: 8px;
    margin-top: 12px;
    padding: 10px 8px 8px 8px;
    font-weight: 600;
    color: #93c5fd;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 6px;
    background-color: #0b1120;
}
QPushButton {
    background-color: #1e293b;
    color: #f8fafc;
    border: 1px solid #334155;
    border-radius: 6px;
    padding: 6px 10px;
    font-weight: 600;
}
QPushButton:hover { background-color: #334155; border-color: #475569; }
QPushButton:pressed { background-color: #0284c7; border-color: #38bdf8; }
QPushButton:checked { background-color: #0369a1; border-color: #38bdf8; color: #ffffff; }
QPushButton#StopBtn {
    background-color: #b91c1c;
    border: 2px solid #ef4444;
    font-size: 14px;
    font-weight: 800;
    padding: 9px 14px;
}
QPushButton#StopBtn:hover { background-color: #dc2626; }
QPushButton#PrimaryBtn { background-color: #0284c7; border-color: #38bdf8; }
QPushButton#PrimaryBtn:hover { background-color: #0369a1; }
QPushButton#MotorBtn {
    min-height: 36px;
    font-size: 12px;
    font-weight: 700;
}
QComboBox, QLineEdit {
    background-color: #0f172a;
    color: #f8fafc;
    border: 1px solid #334155;
    border-radius: 5px;
    padding: 4px 8px;
}
QTabWidget::pane {
    border: 1px solid #1e293b;
    background-color: #0b1120;
    border-radius: 6px;
}
QTabBar::tab {
    background-color: #111827;
    color: #94a3b8;
    border: 1px solid #1e293b;
    border-bottom: none;
    padding: 7px 16px;
    margin-right: 4px;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    font-weight: 600;
}
QTabBar::tab:selected {
    background-color: #1e293b;
    color: #38bdf8;
    border-color: #334155;
}
QTableWidget {
    background-color: #0f172a;
    alternate-background-color: #111c33;
    gridline-color: #1e293b;
    border: 1px solid #1e293b;
    border-radius: 6px;
}
QHeaderView::section {
    background-color: #1e293b;
    color: #cbd5e1;
    border: none;
    padding: 4px 6px;
    font-weight: 700;
}
QTextEdit {
    background-color: #090d16;
    color: #cbd5e1;
    border: 1px solid #1e293b;
    border-radius: 6px;
    font-family: monospace;
    font-size: 11px;
}
QSlider::groove:horizontal {
    height: 6px;
    background: #1e293b;
    border-radius: 3px;
}
QSlider::handle:horizontal {
    background: #38bdf8;
    width: 14px;
    margin: -4px 0;
    border-radius: 7px;
}
"""


class _SignalBridge(QObject):
    camera_updated = Signal(object)
    stm32_stlink_updated = Signal(object)
    stm32_serial_event = Signal(object)
    log_line = Signal(str)
    flash_line = Signal(str)
    flash_done = Signal(bool, str, str)


class HoldButton(QPushButton):
    """Pushbutton with explicit press/release callbacks for safe hold-to-drive motor tests."""

    def __init__(self, text: str, on_press, on_release, parent: QWidget | None = None) -> None:
        super().__init__(text, parent)
        self.setObjectName("MotorBtn")
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.pressed.connect(on_press)
        self.released.connect(on_release)


def _pill_style(kind: str) -> str:
    colors = {
        "ok": ("#14532d", "#22c55e", "#dcfce7"),
        "warn": ("#78350f", "#f59e0b", "#fef3c7"),
        "err": ("#7f1d1d", "#ef4444", "#fee2e2"),
        "info": ("#0c4a6e", "#38bdf8", "#e0f2fe"),
        "off": ("#1e293b", "#334155", "#94a3b8"),
    }
    bg, bd, fg = colors.get(kind, colors["off"])
    return (
        f"background-color: {bg}; border: 1px solid {bd}; color: {fg};"
        "border-radius: 10px; padding: 2px 9px; font-weight: 700; font-size: 11px;"
    )


class KatiDiagnosticsWindow(QMainWindow):
    def __init__(self, start_demo: bool = False) -> None:
        super().__init__()
        self.setWindowTitle("KATI Full Hardware Diagnostics · Team Data_LABS")
        self.resize(1460, 880)

        self._bridge = _SignalBridge()
        self._bridge.camera_updated.connect(self._on_camera_state)
        self._bridge.stm32_stlink_updated.connect(self._on_stlink_state)
        self._bridge.stm32_serial_event.connect(self._on_serial_stm32_event)
        self._bridge.log_line.connect(self._append_log)
        self._bridge.flash_line.connect(self._on_flash_line)
        self._bridge.flash_done.connect(self._on_flash_done)

        self._flasher = FlashWorker(
            on_line=lambda s: self._bridge.flash_line.emit(s),
            on_done=lambda ok, pid, msg: self._bridge.flash_done.emit(ok, pid, msg),
        )
        self._flash_reconnect_port: str = ""
        self._flash_reconnect_stlink: bool = False

        self._serial = SerialLinkWorker(
            on_camera=lambda c: self._bridge.camera_updated.emit(c),
            on_stm32_serial=lambda ev: self._bridge.stm32_serial_event.emit(ev),
            on_log=lambda s: self._bridge.log_line.emit(s),
        )
        self._bt = BluetoothLink(
            on_camera=lambda c: self._bridge.camera_updated.emit(c),
            on_stm32_serial=lambda ev: self._bridge.stm32_serial_event.emit(ev),
            on_log=lambda s: self._bridge.log_line.emit(s),
            parent=self,
        )
        self._bt.device_found.connect(self._on_bt_device_found)
        self._bt.scan_finished.connect(self._on_bt_scan_done)
        self._stlink = StLinkWorker(
            on_update=lambda s: self._bridge.stm32_stlink_updated.emit(s),
            on_log=lambda s: self._bridge.log_line.emit(s),
        )

        self._cam = CameraState()
        self._stm = Stm32State()
        self._elf_path = default_elf_path()
        self._demo: DemoRobot | None = None
        self._prev_ser_enc: tuple[int, int, float] | None = None

        # Active drive state (hold-to-drive keepalive + 1 s motor pulse check)
        self._active_drive_mode: str = ""  # single char like 'w','s','a','d','q','e','L','l','J','j'
        self._active_raw_lr: tuple[int, int] | None = None
        self._base_speed: int = 130
        self._pulse_active: dict | None = None
        self._motor_test_results: dict[str, str] = {"left": "Not tested", "right": "Not tested", "both": "Not tested"}
        self._servo_touched = False
        self._servo_cal_active = False
        self._servo_cal_beat = 0
        self._servo_cal_caps: list[list[int | None]] = [[None, None] for _ in range(4)]

        self._build_ui()
        self._refresh_targets()

        # Global keyboard filter for smooth W/A/S/D/Arrows riding + Space STOP
        QApplication.instance().installEventFilter(self)

        # Keepalive timer (repeats held motor command every 180 ms; STM32 stops after 1000 ms)
        self._keepalive_timer = QTimer(self)
        self._keepalive_timer.setInterval(180)
        self._keepalive_timer.timeout.connect(self._send_drive_keepalive)
        self._keepalive_timer.start()

        # Servo raw-pulse calibration heartbeat (300 ms; STM32 drops overrides after 1500 ms without a beat)
        self._servo_beat_timer = QTimer(self)
        self._servo_beat_timer.setInterval(300)
        self._servo_beat_timer.timeout.connect(self._send_servo_cal_heartbeat)
        self._servo_beat_timer.start()

        # UI refresh timer (20 Hz)
        self._ui_timer = QTimer(self)
        self._ui_timer.setInterval(50)
        self._ui_timer.timeout.connect(self._tick_ui)
        self._ui_timer.start()

        self._append_log("KATI Diagnostics ready. Connect ESP-NOW/USB camera, ST-Link, or toggle Demo Mode.")
        if start_demo:
            self._btn_demo.setChecked(True)
            self._toggle_demo(True)

    # ------------------------------------------------------------------ UI Construction
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(6)

        root.addWidget(self._build_top_bar())
        root.addWidget(self._build_health_strip())

        self._tabs = QTabWidget()
        self._tabs.addTab(self._build_cockpit_tab(), "1. Live Cockpit (Camera · Sensors · Riding & Motors)")
        self._tabs.addTab(self._build_gyro_servo_tab(), "2. Gyro · Odometry · 4× Servos")
        self._tabs.addTab(self._build_selfcheck_tab(), "3. Full Component Check · Cockpit · Console")
        self._tabs.addTab(self._build_flash_tab(), "4. Wired Firmware Flash & Autonomous Drive")
        root.addWidget(self._tabs, 1)

    def _build_top_bar(self) -> QFrame:
        bar = QFrame()
        bar.setStyleSheet("QFrame { background-color: #111827; border: 1px solid #1e293b; border-radius: 8px; }")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(10, 6, 10, 6)
        lay.setSpacing(8)

        title = QLabel("KATI DIAGNOSTICS")
        title.setStyleSheet("font-size: 14px; font-weight: 800; color: #38bdf8; border: none;")
        lay.addWidget(title)

        # Camera / Telemetry Link controls (Wire USB, Bluetooth SPP, or ESP-NOW Dongle)
        self._cmb_mode = QComboBox()
        self._cmb_mode.addItem("Wired USB (115200)", "usb")
        self._cmb_mode.addItem("Bluetooth (KATI-BOT SPP)", "bt")
        self._cmb_mode.addItem("ESP-NOW Dongle (921600)", "espnow")
        self._cmb_mode.currentIndexChanged.connect(self._on_mode_changed)
        lay.addWidget(self._cmb_mode)

        self._cmb_port = QComboBox()
        self._cmb_port.setMinimumWidth(210)
        lay.addWidget(self._cmb_port)

        self._btn_refresh = QPushButton("↻")
        self._btn_refresh.setToolTip("Refresh serial ports or scan Bluetooth devices")
        self._btn_refresh.clicked.connect(self._refresh_targets)
        lay.addWidget(self._btn_refresh)

        self._btn_serial = QPushButton("Connect")
        self._btn_serial.setObjectName("PrimaryBtn")
        self._btn_serial.setCheckable(True)
        self._btn_serial.clicked.connect(self._toggle_link)
        lay.addWidget(self._btn_serial)

        sep = QFrame()
        sep.setFrameShape(QFrame.Shape.VLine)
        sep.setStyleSheet("color: #334155;")
        lay.addWidget(sep)

        # ST-Link controls
        self._btn_stlink = QPushButton("Connect ST-Link")
        self._btn_stlink.setCheckable(True)
        self._btn_stlink.clicked.connect(self._toggle_stlink)
        lay.addWidget(self._btn_stlink)

        btn_elf = QPushButton("ELF…")
        btn_elf.setToolTip(f"Select STM32 ELF (default: {self._elf_path})")
        btn_elf.clicked.connect(self._pick_elf)
        lay.addWidget(btn_elf)

        lay.addStretch(1)

        self._btn_demo = QPushButton("Demo Mode")
        self._btn_demo.setCheckable(True)
        self._btn_demo.setToolTip("Run synthetic live data to test every widget without hardware")
        self._btn_demo.clicked.connect(self._toggle_demo)
        lay.addWidget(self._btn_demo)

        btn_estop = QPushButton("STOP [Space]")
        btn_estop.setObjectName("StopBtn")
        btn_estop.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        btn_estop.clicked.connect(self._emergency_stop)
        lay.addWidget(btn_estop)

        return bar

    def _build_health_strip(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout(w)
        lay.setContentsMargins(2, 0, 2, 0)
        lay.setSpacing(6)

        self._pills: dict[str, QLabel] = {}
        for key, text in (
            ("stm32", "STM32: OFF"),
            ("cam", "CAM: OFF"),
            ("uart", "CAM→STM32: --"),
            ("tof", "ToF: 0/8"),
            ("line", "LINE: --"),
            ("gyro", "GYRO: --"),
            ("mot", "MOTORS: --"),
            ("servo", "SERVOS: --"),
            ("sd", "SD: --"),
            ("oled", "OLED: --"),
            ("joy", "JOY: --"),
        ):
            lbl = QLabel(text)
            lbl.setStyleSheet(_pill_style("off"))
            self._pills[key] = lbl
            lay.addWidget(lbl)
        lay.addStretch(1)
        return w

    # ---- TAB 1: Live Cockpit
    def _build_cockpit_tab(self) -> QWidget:
        page = QWidget()
        outer = QHBoxLayout(page)
        outer.setContentsMargins(6, 6, 6, 6)
        outer.setSpacing(8)

        # LEFT COLUMN: Live Camera Feed + Camera Controls + Vision Summary
        left_col = QVBoxLayout()
        left_col.setSpacing(6)

        cam_box = QGroupBox("ESP32-CAM Live Feed & Vision CV")
        cam_lay = QVBoxLayout(cam_box)
        self._cam_view = CameraViewWidget()
        cam_lay.addWidget(self._cam_view, 1)

        # Camera control row
        cctrl = QHBoxLayout()
        cctrl.addWidget(QLabel("Res:"))
        self._cmb_res = QComboBox()
        self._cmb_res.addItems(["160×120 (Fast)", "240×240 (Balanced)", "320×240 (Sharp)"])
        self._cmb_res.currentIndexChanged.connect(lambda i: self._send_cam_cmd(str(i + 1)))
        cctrl.addWidget(self._cmb_res)

        cctrl.addWidget(QLabel("Flash:"))
        self._cmb_flash = QComboBox()
        self._cmb_flash.addItems(["OFF", "LOW", "FULL"])
        self._cmb_flash.currentIndexChanged.connect(lambda i: self._send_cam_cmd(str(i + 4)))
        cctrl.addWidget(self._cmb_flash)

        btn_wb = QPushButton("WB Cal")
        btn_wb.clicked.connect(lambda: self._send_cam_cmd("W"))
        cctrl.addWidget(btn_wb)

        btn_snap = QPushButton("Snapshot")
        btn_snap.clicked.connect(self._save_snapshot)
        cctrl.addWidget(btn_snap)

        self._chk_ov = QCheckBox("Overlays")
        self._chk_ov.setChecked(True)
        self._chk_ov.toggled.connect(self._toggle_overlays)
        cctrl.addWidget(self._chk_ov)
        cam_lay.addLayout(cctrl)

        self._lbl_cam_meta = QLabel("Stage: -- | Object: -- | Path: -- | STM32 $PB RX: 0")
        self._lbl_cam_meta.setStyleSheet("font-family: monospace; color: #94a3b8;")
        cam_lay.addWidget(self._lbl_cam_meta)
        left_col.addWidget(cam_box, 3)

        # Line Bar under camera
        line_box = QGroupBox("8-Channel Analog Line Bar (3.3 V · ADC1)")
        line_lay = QVBoxLayout(line_box)
        self._line_widget = LineBarWidget()
        line_lay.addWidget(self._line_widget)

        lctrl = QHBoxLayout()
        self._lbl_line_info = QLabel("IR: -- | Pos: 0")
        self._lbl_line_info.setStyleSheet("font-family: monospace; color: #cbd5e1;")
        lctrl.addWidget(self._lbl_line_info, 1)

        btn_ir_on = QPushButton("IR ON")
        btn_ir_on.setToolTip("Force line-bar IR LEDs always ON (bench check, mode 2)")
        btn_ir_on.clicked.connect(lambda: self._cmd_ir_mode(2))
        lctrl.addWidget(btn_ir_on)
        btn_ir_auto = QPushButton("IR AUTO")
        btn_ir_auto.setToolTip("Power-saving default (mode 1): IR LEDs on only during line follow & calibration")
        btn_ir_auto.clicked.connect(lambda: self._cmd_ir_mode(1))
        lctrl.addWidget(btn_ir_auto)
        btn_ir_off = QPushButton("IR OFF")
        btn_ir_off.setToolTip("Turn line-bar IR LEDs OFF (mode 0)")
        btn_ir_off.clicked.connect(lambda: self._cmd_ir_mode(0))
        lctrl.addWidget(btn_ir_off)
        btn_cal = QPushButton("Calibrate (5s)")
        btn_cal.clicked.connect(self._cmd_ir_cal)
        lctrl.addWidget(btn_cal)
        line_lay.addLayout(lctrl)
        left_col.addWidget(line_box, 2)

        # MIDDLE COLUMN: 8x VL53L0X ToF Radar + Table
        mid_col = QVBoxLayout()
        tof_box = QGroupBox("8× VL53L0X ToF Laser Ring")
        tof_lay = QVBoxLayout(tof_box)

        self._tof_radar = TofRadarWidget()
        tof_lay.addWidget(self._tof_radar, 3)

        self._tof_table = QTableWidget(8, 5)
        self._tof_table.setHorizontalHeaderLabels(["#", "Sensor", "Dist (mm)", "Status", "Fails"])
        self._tof_table.verticalHeader().setVisible(False)
        self._tof_table.setAlternatingRowColors(True)
        self._tof_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self._tof_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self._tof_table.setMaximumHeight(235)
        for i in range(8):
            self._tof_table.setItem(i, 0, QTableWidgetItem(str(i + 1)))
            self._tof_table.setItem(i, 1, QTableWidgetItem(TOF_NAMES[i]))
            for c in range(2, 5):
                self._tof_table.setItem(i, c, QTableWidgetItem("--"))
        tof_lay.addWidget(self._tof_table, 2)

        tctrl = QHBoxLayout()
        self._lbl_tof_masks = QLabel("online: 0x00 · boot: 0x00")
        self._lbl_tof_masks.setStyleSheet("font-family: monospace; color: #94a3b8;")
        tctrl.addWidget(self._lbl_tof_masks, 1)
        btn_rescan = QPushButton("Rescan 8× ToF")
        btn_rescan.clicked.connect(self._cmd_tof_rescan)
        tctrl.addWidget(btn_rescan)
        tof_lay.addLayout(tctrl)
        mid_col.addWidget(tof_box)

        # RIGHT COLUMN: Riding Controls + Individual Left/Right Motor Tester
        right_col = QVBoxLayout()
        right_col.setSpacing(6)

        ride_box = QGroupBox("Riding Drive (Wheels Together · WASD / Arrows / Q-E)")
        ride_lay = QVBoxLayout(ride_box)

        hint = QLabel("Hold W/A/S/D or Arrows to ride, Q/E spin in place, release or Space = STOP")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #fbbf24; font-size: 11px;")
        ride_lay.addWidget(hint)

        spd_row = QHBoxLayout()
        self._lbl_speed = QLabel(f"Speed PWM: {self._base_speed}")
        self._lbl_speed.setStyleSheet("font-family: monospace; font-weight: 700;")
        spd_row.addWidget(self._lbl_speed)
        self._sld_speed = QSlider(Qt.Orientation.Horizontal)
        self._sld_speed.setRange(0, 255)
        self._sld_speed.setValue(self._base_speed)
        self._sld_speed.valueChanged.connect(self._on_speed_changed)
        spd_row.addWidget(self._sld_speed, 1)
        ride_lay.addLayout(spd_row)

        pad = QGridLayout()
        pad.setSpacing(6)
        self._btn_spin_l = HoldButton("↺ SPIN L [Q]", lambda: self._start_drive("q"), self._stop_drive)
        self._btn_fwd = HoldButton("▲ FWD [W]", lambda: self._start_drive("w"), self._stop_drive)
        self._btn_spin_r = HoldButton("↻ SPIN R [E]", lambda: self._start_drive("e"), self._stop_drive)
        self._btn_left = HoldButton("◄ LEFT [A]", lambda: self._start_drive("a"), self._stop_drive)
        self._btn_back = HoldButton("▼ BACK [S]", lambda: self._start_drive("s"), self._stop_drive)
        self._btn_right = HoldButton("► RIGHT [D]", lambda: self._start_drive("d"), self._stop_drive)
        pad.addWidget(self._btn_spin_l, 0, 0)
        pad.addWidget(self._btn_fwd, 0, 1)
        pad.addWidget(self._btn_spin_r, 0, 2)
        pad.addWidget(self._btn_left, 1, 0)
        pad.addWidget(self._btn_back, 1, 1)
        pad.addWidget(self._btn_right, 1, 2)
        ride_lay.addLayout(pad)

        # Live encoder & PWM telemetry table
        enc_grid = QGridLayout()
        enc_grid.setSpacing(4)
        enc_grid.addWidget(QLabel(""), 0, 0)
        hl = QLabel("LEFT (A)"); hl.setStyleSheet("font-weight:700; color:#38bdf8;")
        hr = QLabel("RIGHT (B)"); hr.setStyleSheet("font-weight:700; color:#a78bfa;")
        enc_grid.addWidget(hl, 0, 1); enc_grid.addWidget(hr, 0, 2)
        self._lbl_enc_l = QLabel("0"); self._lbl_enc_r = QLabel("0")
        self._lbl_pwm_l = QLabel("0"); self._lbl_pwm_r = QLabel("0")
        self._lbl_vel_l = QLabel("0 mm/s"); self._lbl_vel_r = QLabel("0 mm/s")
        self._lbl_dist_l = QLabel("0 mm"); self._lbl_dist_r = QLabel("0 mm")
        for row_i, (name, wl, wr) in enumerate((
            ("Encoder", self._lbl_enc_l, self._lbl_enc_r),
            ("PWM", self._lbl_pwm_l, self._lbl_pwm_r),
            ("Speed", self._lbl_vel_l, self._lbl_vel_r),
            ("Distance", self._lbl_dist_l, self._lbl_dist_r),
        ), start=1):
            enc_grid.addWidget(QLabel(name), row_i, 0)
            for w in (wl, wr):
                w.setStyleSheet("font-family: monospace; font-weight: 700;")
            enc_grid.addWidget(wl, row_i, 1)
            enc_grid.addWidget(wr, row_i, 2)
        ride_lay.addLayout(enc_grid)

        rbtns = QHBoxLayout()
        btn_rst_enc = QPushButton("Reset Encoders & Pose")
        btn_rst_enc.clicked.connect(lambda: self._send_motor_char("r"))
        rbtns.addWidget(btn_rst_enc)
        btn_stop2 = QPushButton("STOP")
        btn_stop2.setObjectName("StopBtn")
        btn_stop2.clicked.connect(self._emergency_stop)
        rbtns.addWidget(btn_stop2)
        ride_lay.addLayout(rbtns)
        right_col.addWidget(ride_box)

        # Individual Motor Tester ("even motors each")
        indiv_box = QGroupBox("Individual Motor Test (Left & Right Independently)")
        indiv_lay = QVBoxLayout(indiv_box)

        # Left motor hold buttons + 1s test
        l_row = QHBoxLayout()
        l_row.addWidget(QLabel("Left (A):"))
        l_row.addWidget(HoldButton("FWD", lambda: self._start_drive("L"), self._stop_drive))
        l_row.addWidget(HoldButton("REV", lambda: self._start_drive("l"), self._stop_drive))
        btn_pl = QPushButton("Pulse 1s")
        btn_pl.setToolTip("Drive Left motor forward for 1 s and verify Left encoder counts up")
        btn_pl.clicked.connect(lambda: self._start_motor_pulse("left"))
        l_row.addWidget(btn_pl)
        indiv_lay.addLayout(l_row)

        # Right motor hold buttons + 1s test
        r_row = QHBoxLayout()
        r_row.addWidget(QLabel("Right (B):"))
        r_row.addWidget(HoldButton("FWD", lambda: self._start_drive("J"), self._stop_drive))
        r_row.addWidget(HoldButton("REV", lambda: self._start_drive("j"), self._stop_drive))
        btn_pr = QPushButton("Pulse 1s")
        btn_pr.setToolTip("Drive Right motor forward for 1 s and verify Right encoder counts up")
        btn_pr.clicked.connect(lambda: self._start_motor_pulse("right"))
        r_row.addWidget(btn_pr)
        indiv_lay.addLayout(r_row)

        # Custom independent L / R PWM sliders
        sl_l = QHBoxLayout()
        self._lbl_raw_l = QLabel("L PWM:    0")
        self._lbl_raw_l.setStyleSheet("font-family: monospace;")
        sl_l.addWidget(self._lbl_raw_l)
        self._sld_raw_l = QSlider(Qt.Orientation.Horizontal)
        self._sld_raw_l.setRange(-255, 255)
        self._sld_raw_l.setValue(0)
        self._sld_raw_l.valueChanged.connect(lambda v: self._lbl_raw_l.setText(f"L PWM: {v:+4d}"))
        sl_l.addWidget(self._sld_raw_l, 1)
        indiv_lay.addLayout(sl_l)

        sl_r = QHBoxLayout()
        self._lbl_raw_r = QLabel("R PWM:    0")
        self._lbl_raw_r.setStyleSheet("font-family: monospace;")
        sl_r.addWidget(self._lbl_raw_r)
        self._sld_raw_r = QSlider(Qt.Orientation.Horizontal)
        self._sld_raw_r.setRange(-255, 255)
        self._sld_raw_r.setValue(0)
        self._sld_raw_r.valueChanged.connect(lambda v: self._lbl_raw_r.setText(f"R PWM: {v:+4d}"))
        sl_r.addWidget(self._sld_raw_r, 1)
        indiv_lay.addLayout(sl_r)

        raw_btns = QHBoxLayout()
        raw_btns.addWidget(
            HoldButton(
                "Hold: Run L/R PWM",
                lambda: self._start_raw_lr(self._sld_raw_l.value(), self._sld_raw_r.value()),
                self._stop_drive,
            )
        )
        btn_pb = QPushButton("Check Both FWD (1s)")
        btn_pb.setToolTip("Drive both wheels forward 1 s to verify matching positive encoder polarity")
        btn_pb.clicked.connect(lambda: self._start_motor_pulse("both"))
        raw_btns.addWidget(btn_pb)
        indiv_lay.addLayout(raw_btns)

        self._lbl_pulse_res = QLabel("Motor check: press Pulse 1s on Left / Right / Both (wheels off table!)")
        self._lbl_pulse_res.setWordWrap(True)
        self._lbl_pulse_res.setStyleSheet("font-family: monospace; color: #94a3b8; font-size: 11px;")
        indiv_lay.addWidget(self._lbl_pulse_res)

        right_col.addWidget(indiv_box)
        right_col.addStretch(1)

        outer.addLayout(left_col, 42)
        outer.addLayout(mid_col, 28)
        outer.addLayout(right_col, 30)
        return page

    # ---- TAB 2: Gyro, Odometry & 4x Servos
    def _build_gyro_servo_tab(self) -> QWidget:
        page = QWidget()
        lay = QHBoxLayout(page)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(10)

        # Left: Gyro & Odometry
        gyro_box = QGroupBox("MPU-6050 / MPU-9250 Gyro & Live Odometry")
        glay = QVBoxLayout(gyro_box)
        self._odom_widget = CompassOdomWidget()
        glay.addWidget(self._odom_widget, 1)

        ginfo = QGridLayout()
        self._lbl_gyro_ok = QLabel("--")
        self._lbl_gyro_rate = QLabel("0.0 °/s")
        self._lbl_pose_xy = QLabel("(0, 0) mm")
        self._lbl_hdg = QLabel("Gyro 90.0° · Enc 90.0°")
        for i, (k, w) in enumerate((
            ("Gyro Status:", self._lbl_gyro_ok),
            ("Yaw Rate (Z):", self._lbl_gyro_rate),
            ("Position (X, Y):", self._lbl_pose_xy),
            ("Heading:", self._lbl_hdg),
        )):
            ginfo.addWidget(QLabel(k), i, 0)
            w.setStyleSheet("font-family: monospace; font-weight: 700;")
            ginfo.addWidget(w, i, 1)
        glay.addLayout(ginfo)

        gbtns = QHBoxLayout()
        btn_clr = QPushButton("Clear Path Trail")
        btn_clr.clicked.connect(self._odom_widget.clear_trail)
        gbtns.addWidget(btn_clr)
        btn_rst = QPushButton("Reset Robot Odometry & Encoders")
        btn_rst.clicked.connect(lambda: (self._send_motor_char("r"), self._odom_widget.clear_trail()))
        gbtns.addWidget(btn_rst)
        glay.addLayout(gbtns)

        # Right: 4x Servos
        servo_box = QGroupBox("4× Servos (50 Hz PWM · Design 4 Calibration)")
        slay = QVBoxLayout(servo_box)

        warn = QLabel(
            "Power note: feed servo +5 V red wires from the XL4015 5 V buck (with 470-1000 µF cap), "
            "NOT the DevEBox 5V pin. Fit each horn at 1500 µs center!"
        )
        warn.setWordWrap(True)
        warn.setStyleSheet("color: #fbbf24; font-size: 11px;")
        slay.addWidget(warn)

        self._servo_sliders: list[QSlider] = []
        self._servo_val_lbls: list[QLabel] = []
        for ch, (name, dmin, dmax, umin, umax, mid) in enumerate(SERVO_SPECS):
            row_box = QFrame()
            row_box.setStyleSheet("QFrame { background-color: #0f172a; border: 1px solid #1e293b; border-radius: 6px; }")
            rl = QVBoxLayout(row_box)
            rl.setContentsMargins(8, 6, 8, 6)
            hdr = QHBoxLayout()
            n_lbl = QLabel(name)
            n_lbl.setStyleSheet("font-weight: 700; color: #e2e8f0; border: none;")
            hdr.addWidget(n_lbl)
            v_lbl = QLabel(f"live: --° | req: {mid}° ({servo_deg_to_us(ch, mid)} µs)")
            v_lbl.setStyleSheet("font-family: monospace; color: #38bdf8; border: none;")
            hdr.addStretch(1)
            hdr.addWidget(v_lbl)
            rl.addLayout(hdr)

            srow = QHBoxLayout()
            srow.addWidget(QLabel(f"{dmin}°"))
            sld = QSlider(Qt.Orientation.Horizontal)
            sld.setRange(dmin, dmax)
            sld.setValue(mid)
            sld.valueChanged.connect(lambda val, c=ch: self._on_servo_slider(c, val))
            srow.addWidget(sld, 1)
            srow.addWidget(QLabel(f"{dmax}°"))
            btn_mid = QPushButton("1500µs")
            btn_mid.setToolTip(f"Center servo at {mid}° (~1500 µs) for horn assembly")
            btn_mid.clicked.connect(lambda _=False, c=ch, m=mid: self._set_servo_target(c, m))
            srow.addWidget(btn_mid)
            rl.addLayout(srow)

            self._servo_sliders.append(sld)
            self._servo_val_lbls.append(v_lbl)
            slay.addWidget(row_box)

        # Quick pose presets
        pbox = QGroupBox("Competition & Bench Presets")
        pgrid = QGridLayout(pbox)
        presets = [
            ("Center ALL 1500µs (Horn Fit)", (7, 35, 38, 0)),
            ("Safe Stand / Travel", (-48, 60, 34, 0)),
            ("Stowed Compact", (62, 10, 34, 0)),
            ("Ready Grab (Floor Open)", (-48, 60, 50, 0)),
            ("Carry Block", (-20, 44, 34, 0)),
            ("Cam Ahead (0°)", (None, None, 0, 0)),
            ("Cam Arena Scan (34°)", (None, None, 34, 0)),
            ("Cam Line Follow (50°)", (None, None, 50, 0)),
            ("Pan Left (+90°)", (None, None, None, 90)),
            ("Pan Center (0°)", (None, None, None, 0)),
            ("Pan Right (-90°)", (None, None, None, -90)),
            ("Grip Close (10°)", (None, 10, None, None)),
        ]
        for idx, (label, vals) in enumerate(presets):
            b = QPushButton(label)
            b.clicked.connect(lambda _=False, v=vals: self._apply_servo_preset(v))
            pgrid.addWidget(b, idx // 3, idx % 3)
        slay.addWidget(pbox)

        # Raw Pulse Calibration Override (uses main's g_servo_us_req + g_servo_cal_beat / !SRVU)
        cbox = QGroupBox("Raw Pulse Calibration Override (500..2500 µs · Auto-drops after 1.5 s)")
        clay = QVBoxLayout(cbox)
        crow1 = QHBoxLayout()
        self._cmb_cal_ch = QComboBox()
        for ch, (name, *_) in enumerate(SERVO_SPECS):
            self._cmb_cal_ch.addItem(f"Ch {ch}: {name}", ch)
        self._cmb_cal_ch.currentIndexChanged.connect(self._on_servo_cal_ch_changed)
        crow1.addWidget(self._cmb_cal_ch, 1)

        self._chk_cal_ov = QCheckBox("Override Active")
        self._chk_cal_ov.toggled.connect(self._on_servo_cal_toggled)
        crow1.addWidget(self._chk_cal_ov)

        btn_rel = QPushButton("Release All")
        btn_rel.clicked.connect(self._release_all_servo_overrides)
        crow1.addWidget(btn_rel)
        clay.addLayout(crow1)

        crow2 = QHBoxLayout()
        self._lbl_cal_us = QLabel("1500 µs")
        self._lbl_cal_us.setStyleSheet("font-family: monospace; font-weight: 700; color: #f59e0b;")
        crow2.addWidget(self._lbl_cal_us)
        self._sld_cal_us = QSlider(Qt.Orientation.Horizontal)
        self._sld_cal_us.setRange(500, 2500)
        self._sld_cal_us.setValue(1500)
        self._sld_cal_us.valueChanged.connect(self._on_servo_cal_slider)
        crow2.addWidget(self._sld_cal_us, 1)
        btn_c1500 = QPushButton("1500")
        btn_c1500.clicked.connect(lambda: self._sld_cal_us.setValue(1500))
        crow2.addWidget(btn_c1500)
        btn_cmin = QPushButton("Mark Min")
        btn_cmin.clicked.connect(lambda: self._capture_servo_endpoint(0))
        crow2.addWidget(btn_cmin)
        btn_cmax = QPushButton("Mark Max")
        btn_cmax.clicked.connect(lambda: self._capture_servo_endpoint(1))
        crow2.addWidget(btn_cmax)
        clay.addLayout(crow2)

        self._txt_cal_out = QLineEdit()
        self._txt_cal_out.setReadOnly(True)
        self._txt_cal_out.setPlaceholderText("Mark Min & Max endpoints to generate servo.cppm Cal line...")
        clay.addWidget(self._txt_cal_out)
        slay.addWidget(cbox)
        slay.addStretch(1)

        lay.addWidget(gyro_box, 52)
        lay.addWidget(servo_box, 48)
        return page

    # ---- TAB 3: Full Component Self-Check, Cockpit & Console
    def _build_selfcheck_tab(self) -> QWidget:
        page = QWidget()
        lay = QHBoxLayout(page)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(10)

        # Left: Live Component Verification Matrix
        chk_box = QGroupBox("All-Component Hardware Verification Checklist")
        clay = QVBoxLayout(chk_box)

        self._chk_table = QTableWidget(12, 3)
        self._chk_table.setHorizontalHeaderLabels(["Component", "Status", "Live Measurement / Notes"])
        self._chk_table.verticalHeader().setVisible(False)
        self._chk_table.setAlternatingRowColors(True)
        self._chk_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self._chk_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self._chk_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        self._chk_table.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeMode.Stretch)

        self._chk_names = [
            "1. STM32H743 Core & Loop",
            "2. 8× VL53L0X ToF Ring",
            "3. 8-Ch Analog Line Bar (3.3 V)",
            "4. MPU-6050 / 9250 Gyro",
            "5. Left Motor (A) & Encoder",
            "6. Right Motor (B) & Encoder",
            "7. ESP32-CAM Live Video Feed",
            "8. ESP32-CAM ↔ STM32 UART ($PB)",
            "9. 4× Servos (Lift/Grip/Tilt/Pan)",
            "10. microSD Logger (SDMMC1)",
            "11. SSD1306 OLED Display",
            "12. 7-Key Joystick & RGB LED",
        ]
        for i, name in enumerate(self._chk_names):
            self._chk_table.setItem(i, 0, QTableWidgetItem(name))
            self._chk_table.setItem(i, 1, QTableWidgetItem("WAIT"))
            self._chk_table.setItem(i, 2, QTableWidgetItem("--"))
        clay.addWidget(self._chk_table)

        # Right: Cockpit + OLED + Joystick + Console
        right = QVBoxLayout()
        cockpit_box = QGroupBox("Cockpit (OLED · 7-Key Joystick · RGB LED · microSD · RF)")
        cplay = QGridLayout(cockpit_box)

        self._joy_widget = JoystickWidget()
        cplay.addWidget(self._joy_widget, 0, 0, 3, 1)

        self._lbl_rgb = QLabel("RGB LED: OFF")
        self._lbl_rgb.setStyleSheet(_pill_style("off"))
        cplay.addWidget(self._lbl_rgb, 0, 1)

        self._lbl_sd = QLabel("SD: --")
        self._lbl_sd.setStyleSheet("font-family: monospace;")
        cplay.addWidget(self._lbl_sd, 1, 1)

        self._lbl_rf = QLabel("RF / Cam Diag: --")
        self._lbl_rf.setStyleSheet("font-family: monospace; color: #94a3b8;")
        self._lbl_rf.setWordWrap(True)
        cplay.addWidget(self._lbl_rf, 2, 1)

        oled_row = QHBoxLayout()
        oled_row.addWidget(QLabel("OLED Page:"))
        for i, title in enumerate(OLED_PAGES):
            b = QPushButton(title)
            b.clicked.connect(lambda _=False, p=i: self._stlink.send_oled_page(p) if self._stlink.is_running() else self._demo_oled(p))
            oled_row.addWidget(b)
        cplay.addLayout(oled_row, 3, 0, 1, 2)
        right.addWidget(cockpit_box)

        # Console & Raw Command Box
        con_box = QGroupBox("Diagnostics Log & Raw Command Bar")
        con_lay = QVBoxLayout(con_box)
        self._log_edit = QTextEdit()
        self._log_edit.setReadOnly(True)
        con_lay.addWidget(self._log_edit, 1)

        cmd_row = QHBoxLayout()
        self._txt_cmd = QLineEdit()
        self._txt_cmd.setPlaceholderText("Raw command: e.g. !MOT,w  |  !RAW,120,-120  |  !SRV,0,0  |  W  |  T  (Enter to send)")
        self._txt_cmd.returnPressed.connect(self._send_console_cmd)
        cmd_row.addWidget(self._txt_cmd, 1)
        btn_send = QPushButton("Send")
        btn_send.clicked.connect(self._send_console_cmd)
        cmd_row.addWidget(btn_send)
        btn_clr_log = QPushButton("Clear")
        btn_clr_log.clicked.connect(self._log_edit.clear)
        cmd_row.addWidget(btn_clr_log)
        con_lay.addLayout(cmd_row)
        right.addWidget(con_box, 1)

        lay.addWidget(chk_box, 55)
        lay.addLayout(right, 45)
        return page

    # ---- TAB 4: Wired Firmware Flash & Autonomous Drive Launcher
    def _build_flash_tab(self) -> QWidget:
        page = QWidget()
        outer = QVBoxLayout(page)
        outer.setContentsMargins(8, 8, 8, 8)
        outer.setSpacing(8)

        # Top toolchain & wired port strip
        top_bar = QFrame()
        top_bar.setStyleSheet("QFrame { background-color: #111827; border: 1px solid #1e293b; border-radius: 8px; }")
        tlay = QHBoxLayout(top_bar)
        tlay.setContentsMargins(10, 6, 10, 6)
        tlay.setSpacing(8)

        tlay.addWidget(QLabel("Wired USB Flash Port:"))
        self._cmb_flash_port = QComboBox()
        self._cmb_flash_port.setMinimumWidth(220)
        tlay.addWidget(self._cmb_flash_port)

        btn_fp_ref = QPushButton("↻ Ports")
        btn_fp_ref.clicked.connect(self._refresh_flash_ports)
        tlay.addWidget(btn_fp_ref)

        self._chk_flash_reconn = QCheckBox("Auto-reconnect after wired upload")
        self._chk_flash_reconn.setChecked(True)
        tlay.addWidget(self._chk_flash_reconn)

        tlay.addStretch(1)

        tools = check_toolchains()
        for tname in ("arduino-cli", "arm-none-eabi-gcc", "openocd", "dfu-util"):
            ok = tools.get(tname) is not None
            lbl = QLabel(f"{tname}: {'OK' if ok else 'MISSING'}")
            lbl.setStyleSheet(_pill_style("ok" if ok else "warn"))
            tlay.addWidget(lbl)
        outer.addWidget(top_bar)

        body = QHBoxLayout()
        body.setSpacing(10)

        # LEFT: Scrollable Firmware Cards (Whole Autonomous vs App Test vs Accessories)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        cards_host = QWidget()
        clay = QVBoxLayout(cards_host)
        clay.setContentsMargins(0, 0, 4, 0)
        clay.setSpacing(8)

        self._flash_buttons: list[QPushButton] = []

        def add_fw_row(parent_lay: QVBoxLayout, title: str, desc: str, actions: list[tuple[str, str, bool, str]]) -> None:
            card = QFrame()
            card.setStyleSheet("QFrame { background-color: #0f172a; border: 1px solid #1e293b; border-radius: 6px; }")
            rl = QVBoxLayout(card)
            rl.setContentsMargins(10, 8, 10, 8)
            rl.setSpacing(4)
            t = QLabel(title)
            t.setStyleSheet("font-weight: 700; color: #f8fafc; border: none;")
            rl.addWidget(t)
            d = QLabel(desc)
            d.setWordWrap(True)
            d.setStyleSheet("color: #94a3b8; font-size: 11px; border: none;")
            rl.addWidget(d)
            brow = QHBoxLayout()
            for btn_lbl, pid, do_upload, obj_name in actions:
                b = QPushButton(btn_lbl)
                if obj_name:
                    b.setObjectName(obj_name)
                b.clicked.connect(lambda _=False, p=pid, u=do_upload: self._trigger_flash(p, u))
                self._flash_buttons.append(b)
                brow.addWidget(b)
            brow.addStretch(1)
            rl.addLayout(brow)
            parent_lay.addWidget(card)

        # Card Group 1: Whole Autonomous Drive Firmware (Competition Ready)
        auto_box = QGroupBox("A. Whole Autonomous Drive Firmware (Competition Mode · Wireless OFF)")
        auto_box.setStyleSheet(
            "QGroupBox { background-color: #111827; border: 1px solid #166534; border-radius: 8px; "
            "margin-top: 12px; padding: 10px 8px 8px 8px; font-weight: 700; color: #4ade80; }"
        )
        alay = QVBoxLayout(auto_box)
        add_fw_row(
            alay,
            "STM32H743 · Whole Autonomous Drive (PB_COMPETITION_MODE=ON)",
            "Auto-starts full run 'A' (Trial 1 → Maze → Trial 3 → END) 2 s after battery power-on (hold K1 to cancel), "
            "plus OLED/K2 start, right-encoder sign fix, runaway guard & late-boot ToF probing.",
            [
                ("Build Only", "stm32_auto_stlink", False, ""),
                ("Upload via ST-Link", "stm32_auto_stlink", True, "PrimaryBtn"),
                ("Upload via USB DFU", "stm32_auto_dfu", True, ""),
            ],
        )
        add_fw_row(
            alay,
            "ESP32-CAM · Whole Autonomous Vision (Wireless OFF · Competition Lockdown)",
            "ENABLE_BT=0 & ENABLE_ESPNOW=0. Wi-Fi & Bluetooth completely disabled at compile time per rulebook; "
            "OV3660 CV + STM32 UART2 ($PB) run at full speed.",
            [
                ("Build Only", "esp32cam_auto", False, ""),
                ("Upload via Wired USB", "esp32cam_auto", True, "PrimaryBtn"),
            ],
        )
        clay.addWidget(auto_box)

        # Card Group 2: App Test / Bench Debug Firmware
        test_box = QGroupBox("B. App Test / Bench Debug Firmware (Camera Feed · Riding · Individual Motors · Sensors)")
        tbox_lay = QVBoxLayout(test_box)
        add_fw_row(
            tbox_lay,
            "STM32H743 · App Test & Full Diagnostics (PB_COMPETITION_MODE=OFF)",
            "Bench-safe (2 s power-on auto-start OFF). Includes right-encoder sign fix, runaway guard, late-boot ToF probe, "
            "riding (WASD/Q/E), individual L/R motors, raw servo pulse cal & remote mission triggers.",
            [
                ("Build Only", "stm32_test_stlink", False, ""),
                ("Upload via ST-Link", "stm32_test_stlink", True, "PrimaryBtn"),
                ("Upload via USB DFU", "stm32_test_dfu", True, ""),
            ],
        )
        add_fw_row(
            tbox_lay,
            "ESP32-CAM · App Test (Bluetooth 'KATI-BOT' + Wired USB)",
            "ENABLE_BT=1, ENABLE_ESPNOW=0. Connect straight from laptop Bluetooth (no dongle) OR over wired USB "
            "for live camera video + all STM32 sensors & controls.",
            [
                ("Build Only", "esp32cam_bt", False, ""),
                ("Upload via Wired USB", "esp32cam_bt", True, "PrimaryBtn"),
            ],
        )
        add_fw_row(
            tbox_lay,
            "ESP32-CAM · App Test (ESP-NOW Dongle + Wired USB)",
            "ENABLE_ESPNOW=1, ENABLE_BT=0. High-FPS wireless video + dual-chip OTA via ESP32U dongle, plus wired USB.",
            [
                ("Build Only", "esp32cam_espnow", False, ""),
                ("Upload via Wired USB", "esp32cam_espnow", True, ""),
            ],
        )
        clay.addWidget(test_box)

        # Card Group 3: Bench Accessories
        acc_box = QGroupBox("C. Bench Accessories (Dongle & Standalone Motor Bench)")
        acclay = QVBoxLayout(acc_box)
        add_fw_row(
            acclay,
            "ESP32-WROOM-32U Dongle / Standalone ESP32 Motor Bench",
            "Flash the wireless USB bridge dongle (firmware/espnow-dongle) or standalone motor test rig (motor/motor.ino).",
            [
                ("Upload Dongle (USB)", "dongle", True, ""),
                ("Upload Motor Bench (USB)", "motor_bench", True, ""),
            ],
        )
        clay.addWidget(acc_box)
        clay.addStretch(1)
        scroll.setWidget(cards_host)

        # RIGHT: Autonomous Mission Runner + Live Flash Output Console
        right = QVBoxLayout()
        right.setSpacing(8)

        mis_box = QGroupBox("Live Autonomous Drive Launcher (over Wired USB / Bluetooth / ST-Link)")
        mlay = QVBoxLayout(mis_box)
        mwarn = QLabel(
            "Place KATI on the floor with space clear before starting an autonomous task. "
            "Press Space or STOP at any time to halt immediately."
        )
        mwarn.setWordWrap(True)
        mwarn.setStyleSheet("color: #fbbf24; font-size: 11px;")
        mlay.addWidget(mwarn)

        mgrid = QGridLayout()
        missions = [
            ("T · Test Drive", "T"),
            ("F · Line Follow", "F"),
            ("R · Safe 180° Turn", "R"),
            ("C · Calib Drive (SD)", "C"),
            ("O · Trial 1 (Obstacles)", "O"),
            ("M · Trial 2 (Maze)", "M"),
            ("P · Trial 3 (Lo Shu)", "P"),
            ("A · FULL AUTO RUN", "A"),
        ]
        for idx, (lbl, code) in enumerate(missions):
            b = QPushButton(lbl)
            if code == "A":
                b.setObjectName("PrimaryBtn")
            b.clicked.connect(lambda _=False, c=code, l=lbl: self._launch_autonomous_task(c, l))
            mgrid.addWidget(b, idx // 2, idx % 2)
        mlay.addLayout(mgrid)

        b_mstop = QPushButton("STOP AUTONOMOUS RUN [Space]")
        b_mstop.setObjectName("StopBtn")
        b_mstop.clicked.connect(self._emergency_stop)
        mlay.addWidget(b_mstop)
        right.addWidget(mis_box)

        log_box = QGroupBox("Build & Wired Upload Terminal")
        llay = QVBoxLayout(log_box)
        ltop = QHBoxLayout()
        self._lbl_flash_status = QLabel("IDLE · Ready for wired build/upload")
        self._lbl_flash_status.setStyleSheet(_pill_style("off"))
        ltop.addWidget(self._lbl_flash_status, 1)
        self._btn_flash_cancel = QPushButton("Cancel")
        self._btn_flash_cancel.setEnabled(False)
        self._btn_flash_cancel.clicked.connect(self._flasher.cancel)
        ltop.addWidget(self._btn_flash_cancel)
        btn_fclr = QPushButton("Clear")
        btn_fclr.clicked.connect(lambda: self._flash_log.clear())
        ltop.addWidget(btn_fclr)
        llay.addLayout(ltop)

        self._flash_log = QTextEdit()
        self._flash_log.setReadOnly(True)
        llay.addWidget(self._flash_log, 1)

        safety = QLabel(
            "Wired upload safety: ESP32-CAM USB flashing auto-closes the app's serial link first (never power ESP32-CAM "
            "from battery 5V and USB simultaneously; tie IO0 to GND if not using ESP32-CAM-MB). ST-Link flashing auto-closes "
            "OpenOCD first (keep ST-Link 3.3V wire disconnected when robot is on battery)."
        )
        safety.setWordWrap(True)
        safety.setStyleSheet("color: #94a3b8; font-size: 11px;")
        llay.addWidget(safety)
        right.addWidget(log_box, 1)

        body.addWidget(scroll, 54)
        body.addLayout(right, 46)
        outer.addLayout(body, 1)

        self._refresh_flash_ports()
        return page

    # ------------------------------------------------------------------ Connections
    def _active_stream_link(self):
        if self._bt.is_running():
            return self._bt
        if self._serial.is_running():
            return self._serial
        return None

    def _on_mode_changed(self) -> None:
        mode = self._cmb_mode.currentData()
        if mode == "bt":
            self._cmb_port.setEditable(True)
            self._cmb_port.lineEdit().setPlaceholderText("Select KATI-BOT or enter MAC (AA:BB:CC:DD:EE:FF)")
            self._btn_refresh.setText("Scan BT")
        else:
            self._cmb_port.setEditable(False)
            self._btn_refresh.setText("↻")
        self._refresh_targets(scan_bt=False)

    def _refresh_targets(self, scan_bt: bool = True) -> None:
        mode = self._cmb_mode.currentData()
        cur = self._cmb_port.currentData()
        self._cmb_port.clear()
        if mode == "bt":
            devs = list_paired_bt_devices()
            for mac, label in devs:
                self._cmb_port.addItem(label, mac)
            if not devs:
                self._cmb_port.addItem("(Click 'Scan BT' or type MAC)", "")
            if scan_bt:
                self._btn_refresh.setEnabled(False)
                self._btn_refresh.setText("Scanning...")
                self._bt.start_scan()
        else:
            ports = list_serial_ports()
            dbg = detect_usb_debuggers()
            if not self._btn_stlink.isChecked():
                self._btn_stlink.setText("Connect ST-Link (USB OK)" if dbg["stlink"] else "Connect ST-Link")
            if not ports:
                if dbg["stlink"]:
                    self._cmb_port.addItem(f"({dbg['stlink'][0]} — use 'Connect ST-Link' →)", "")
                elif dbg["dfu"]:
                    self._cmb_port.addItem(f"({dbg['dfu'][0]} — use Tab 4 USB DFU)", "")
                else:
                    self._cmb_port.addItem("(No USB serial port found)", "")
                return
            for dev, label in ports:
                self._cmb_port.addItem(label, dev)
        if cur:
            idx = self._cmb_port.findData(cur)
            if idx >= 0:
                self._cmb_port.setCurrentIndex(idx)

    def _on_bt_device_found(self, mac: str, label: str) -> None:
        if self._cmb_mode.currentData() != "bt":
            return
        if self._cmb_port.count() == 1 and self._cmb_port.itemData(0) == "":
            self._cmb_port.clear()
        if self._cmb_port.findData(mac) < 0:
            if "KATI" in label.upper() or "ESP32" in label.upper():
                self._cmb_port.insertItem(0, label, mac)
                self._cmb_port.setCurrentIndex(0)
            else:
                self._cmb_port.addItem(label, mac)

    def _on_bt_scan_done(self) -> None:
        self._btn_refresh.setEnabled(True)
        if self._cmb_mode.currentData() == "bt":
            self._btn_refresh.setText("Scan BT")

    def _toggle_link(self, checked: bool) -> None:
        if checked:
            mode = self._cmb_mode.currentData()
            if self._btn_demo.isChecked():
                self._btn_demo.setChecked(False)
                self._toggle_demo(False)
            if mode == "bt":
                mac = self._cmb_port.currentData() or self._cmb_port.currentText().strip()
                # Extract MAC if user selected/edited a "Name [AA:BB:CC:DD:EE:FF]" string
                if "[" in mac and "]" in mac:
                    mac = mac.split("[", 1)[1].split("]", 1)[0].strip()
                if not mac or ":" not in mac:
                    self._append_log("[BT] Select a Bluetooth device (click Scan BT) or type a MAC address like 58:2A:BD:79:06:90.")
                    self._btn_serial.setChecked(False)
                    return
                self._serial.stop()
                self._bt.start(mac)
                self._btn_serial.setText("Disconnect BT")
            else:
                port = self._cmb_port.currentData()
                if not port:
                    self._append_log("[SERIAL] No serial port selected. Plug in USB cable / dongle and click ↻.")
                    self._btn_serial.setChecked(False)
                    return
                self._bt.stop()
                self._serial.start(port, mode)
                self._btn_serial.setText("Disconnect")
        else:
            self._serial.stop()
            self._bt.stop()
            self._btn_serial.setText("Connect")

    def _toggle_stlink(self, checked: bool) -> None:
        if checked:
            if self._btn_demo.isChecked():
                self._btn_demo.setChecked(False)
                self._toggle_demo(False)
            self._stlink.start(self._elf_path)
            self._btn_stlink.setText("Disconnect ST-Link")
        else:
            self._stlink.stop()
            self._stm.stlink_connected = False
            self._stm.stlink_status = "Disconnected"
            self._btn_stlink.setText("Connect ST-Link")

    def _pick_elf(self) -> None:
        fn, _ = QFileDialog.getOpenFileName(
            self, "Select STM32H743 ELF", str(self._elf_path.parent), "ELF files (*.elf);;All files (*)"
        )
        if fn:
            self._elf_path = Path(fn)
            self._append_log(f"[ST-LINK] ELF set to {self._elf_path}")
            if self._btn_stlink.isChecked():
                self._stlink.start(self._elf_path)

    def _toggle_demo(self, checked: bool) -> None:
        if checked:
            if self._btn_serial.isChecked():
                self._btn_serial.setChecked(False)
                self._toggle_link(False)
            if self._btn_stlink.isChecked():
                self._btn_stlink.setChecked(False)
                self._toggle_stlink(False)
            self._demo = DemoRobot()
            self._demo.base_speed = self._base_speed
            self._append_log("[DEMO] Synthetic live KATI feed enabled.")
        else:
            self._demo = None
            self._cam = CameraState()
            self._stm = Stm32State()
            self._append_log("[DEMO] Demo mode stopped.")

    def _refresh_flash_ports(self) -> None:
        cur = self._cmb_flash_port.currentData()
        self._cmb_flash_port.clear()
        ports = [p for p in list_serial_ports() if "rfcomm" not in p[0]]
        dbg = detect_usb_debuggers()
        if not ports:
            if dbg["stlink"]:
                self._cmb_flash_port.addItem(f"({dbg['stlink'][0]} detected — use 'Upload via ST-Link')", "")
            elif dbg["dfu"]:
                self._cmb_flash_port.addItem(f"({dbg['dfu'][0]} detected — use 'Upload via USB DFU')", "")
            else:
                self._cmb_flash_port.addItem("(Plug in ESP32 USB serial & click ↻ Ports)", "")
            return
        for dev, label in ports:
            self._cmb_flash_port.addItem(label, dev)
        if cur:
            idx = self._cmb_flash_port.findData(cur)
            if idx >= 0:
                self._cmb_flash_port.setCurrentIndex(idx)

    def _trigger_flash(self, profile_id: str, upload: bool) -> None:
        if self._flasher.is_busy():
            self._append_log("[FLASH] A build/upload job is already running.")
            return
        prof = PROFILE_BY_ID[profile_id]
        port = self._cmb_flash_port.currentData() or ""
        if upload and prof.needs_serial_port and not port:
            self._on_flash_line("[FLASH ERROR] No wired USB port selected. Plug in the board and click '↻ Ports'.")
            self._lbl_flash_status.setText("ERROR · Select a wired USB port")
            self._lbl_flash_status.setStyleSheet(_pill_style("err"))
            return

        # Automatically release any active link that holds the wired USB port or ST-Link!
        self._flash_reconnect_port = ""
        self._flash_reconnect_stlink = False
        if upload:
            self._stop_drive()
            if prof.needs_serial_port and self._btn_serial.isChecked() and self._cmb_mode.currentData() != "bt":
                self._flash_reconnect_port = port
                self._btn_serial.setChecked(False)
                self._toggle_link(False)
                self._on_flash_line(f"[FLASH] Temporarily disconnected serial monitor on {port} for wired upload.")
            if prof.needs_stlink and self._btn_stlink.isChecked():
                self._flash_reconnect_stlink = True
                self._btn_stlink.setChecked(False)
                self._toggle_stlink(False)
                self._on_flash_line("[FLASH] Temporarily disconnected ST-Link OpenOCD session for wired upload.")

        for b in self._flash_buttons:
            b.setEnabled(False)
        self._btn_flash_cancel.setEnabled(True)
        verb = "UPLOADING" if upload else "BUILDING"
        self._lbl_flash_status.setText(f"{verb} · {prof.title}")
        self._lbl_flash_status.setStyleSheet(_pill_style("info"))
        self._flasher.run(profile_id, upload=upload, port=port)

    def _on_flash_line(self, line: str) -> None:
        self._flash_log.append(line)

    def _on_flash_done(self, ok: bool, profile_id: str, summary: str) -> None:
        for b in self._flash_buttons:
            b.setEnabled(True)
        self._btn_flash_cancel.setEnabled(False)
        self._lbl_flash_status.setText(("SUCCESS · " if ok else "FAILED · ") + summary)
        self._lbl_flash_status.setStyleSheet(_pill_style("ok" if ok else "err"))
        self._append_log(f"[FLASH] {summary}")

        # Auto-reconnect wired link if requested and upload succeeded
        if ok and self._chk_flash_reconn.isChecked():
            if self._flash_reconnect_port and profile_id.startswith("esp32cam"):
                self._cmb_mode.setCurrentIndex(0)  # Wired USB (115200)
                self._refresh_targets(scan_bt=False)
                idx = self._cmb_port.findData(self._flash_reconnect_port)
                if idx >= 0:
                    self._cmb_port.setCurrentIndex(idx)
                    self._btn_serial.setChecked(True)
                    self._toggle_link(True)
            if self._flash_reconnect_stlink and profile_id.startswith("stm32_"):
                self._btn_stlink.setChecked(True)
                self._toggle_stlink(True)

    def _launch_autonomous_task(self, code: str, label: str) -> None:
        self._active_drive_mode = ""
        self._active_raw_lr = None
        self._pulse_active = None
        self._send_motor_char(code)
        self._append_log(f"[AUTO] Launched mission '{code}' ({label}). Press Space to STOP.")

    def _demo_oled(self, page: int) -> None:
        if self._demo is not None:
            self._demo.oled_page = page

    # ------------------------------------------------------------------ Telemetry Handlers
    def _on_camera_state(self, cam: CameraState) -> None:
        self._cam = cam

    def _on_stlink_state(self, stm: Stm32State) -> None:
        self._stm = stm

    def _on_serial_stm32_event(self, ev: dict) -> None:
        # When ST-Link is active, it already provides higher-resolution data (raw ADC, ToF status, servos, SD)
        if self._stm.stlink_connected:
            return
        now = time.monotonic()
        self._stm.serial_telem_live = True
        self._stm.last_telem_ts = now
        self._stm.source = "BLUETOOTH" if self._bt.is_running() else ("ESP-NOW" if self._cam.mode == "espnow" else "USB WIRE")

        if ev["kind"] == "sensors":
            self._stm.ir_live = ev["ir_live"]
            self._stm.ir_on = ev["ir_on"]
            self._stm.ir_pos = ev["ir_pos"]
            self._stm.ir_norm = ev["ir_norm"]
            self._stm.ir_has_raw = False
            self._stm.tof_live = ev["tof_live"]
            self._stm.tof_online = ev["tof_mask"]
            self._stm.tof_present = ev["tof_mask"]
            self._stm.tof_mm = ev["tof_mm"]
            self._stm.tof_status = [11 if ((ev["tof_mask"] >> i) & 1) else 0 for i in range(8)]
        elif ev["kind"] == "enc":
            self._stm.mot_live = True
            el, er = ev["enc_l"], ev["enc_r"]
            if self._prev_ser_enc is not None:
                dt = max(1e-3, now - self._prev_ser_enc[2])
                self._stm.vel_l_mms = (el - self._prev_ser_enc[0]) * MM_PER_TICK / dt
                self._stm.vel_r_mms = (er - self._prev_ser_enc[1]) * MM_PER_TICK / dt
            self._prev_ser_enc = (el, er, now)
            self._stm.enc_l = el
            self._stm.enc_r = er
            self._stm.pwm_l = ev["pwm_l"]
            self._stm.pwm_r = ev["pwm_r"]
            self._stm.mot_base = ev["mot_base"]
            if ev.get("has_pose"):
                self._stm.pose_live = True
                self._stm.pose_x_mm = ev["pose_x_mm"]
                self._stm.pose_y_mm = ev["pose_y_mm"]
                self._stm.heading_deg = ev["heading_deg"]
                self._stm.gyro_ok = ev["gyro_ok"]
                self._stm.gyro_dps = ev["gyro_dps"]
                self._stm.heading_enc_deg = ev["heading_enc_deg"]

    # ------------------------------------------------------------------ Command Routing
    def _send_motor_char(self, ch: str) -> None:
        if self._demo is not None:
            self._demo.drive_cmd(ch)
            return
        if self._stlink.is_running() and self._stm.stlink_connected:
            self._stlink.send_motor(ch)
        elif (link := self._active_stream_link()) is not None:
            link.send_passthrough(f"MOT,{ch}")

    def _send_raw_lr(self, l_pwm: int, r_pwm: int) -> None:
        if self._demo is not None:
            self._demo.set_raw(l_pwm, r_pwm)
            return
        if self._stlink.is_running() and self._stm.stlink_connected:
            if self._stm.stlink_has_raw_motor:
                self._stlink.send_raw_lr(l_pwm, r_pwm)
            else:
                self._append_log("[MOTOR] Reflash STM32 firmware on this branch to enable direct L/R raw PWM over ST-Link.")
        elif (link := self._active_stream_link()) is not None:
            link.send_passthrough(f"RAW,{l_pwm},{r_pwm}")

    def _on_speed_changed(self, val: int) -> None:
        self._base_speed = val
        self._lbl_speed.setText(f"Speed PWM: {val}")
        if self._demo is not None:
            self._demo.base_speed = val
        elif self._stlink.is_running() and self._stm.stlink_connected:
            self._stlink.send_speed(val)
        elif (link := self._active_stream_link()) is not None:
            link.send_passthrough(f"SPD,{val}")

    def _start_drive(self, ch: str) -> None:
        self._pulse_active = None
        self._active_raw_lr = None
        self._active_drive_mode = ch
        self._send_motor_char(ch)

    def _start_raw_lr(self, l_pwm: int, r_pwm: int) -> None:
        self._pulse_active = None
        self._active_drive_mode = ""
        self._active_raw_lr = (l_pwm, r_pwm)
        self._send_raw_lr(l_pwm, r_pwm)

    def _stop_drive(self) -> None:
        self._active_drive_mode = ""
        self._active_raw_lr = None
        self._pulse_active = None
        self._send_motor_char("x")

    def _emergency_stop(self) -> None:
        self._stop_drive()
        self._append_log("[SAFETY] EMERGENCY STOP sent.")

    def _send_drive_keepalive(self) -> None:
        if self._pulse_active is not None:
            now = time.monotonic()
            if now >= self._pulse_active["end_t"]:
                self._finish_motor_pulse()
            else:
                self._send_motor_char(self._pulse_active["cmd"])
            return
        if self._active_raw_lr is not None:
            self._send_raw_lr(*self._active_raw_lr)
        elif self._active_drive_mode:
            self._send_motor_char(self._active_drive_mode)

    def _start_motor_pulse(self, which: str) -> None:
        cmd_map = {"left": "L", "right": "J", "both": "w"}
        cmd = cmd_map[which]
        self._active_drive_mode = ""
        self._active_raw_lr = None
        self._pulse_active = {
            "which": which,
            "cmd": cmd,
            "start_l": self._stm.enc_l,
            "start_r": self._stm.enc_r,
            "end_t": time.monotonic() + 1.0,
        }
        self._send_motor_char(cmd)
        self._lbl_pulse_res.setText(f"Pulsing {which.upper()} forward for 1.0 s (PWM {self._base_speed})...")
        self._append_log(f"[MOTOR TEST] Pulsing {which} forward for 1.0 s...")

    def _finish_motor_pulse(self) -> None:
        p = self._pulse_active
        self._pulse_active = None
        self._send_motor_char("x")
        if p is None:
            return
        dl = self._stm.enc_l - p["start_l"]
        dr = self._stm.enc_r - p["start_r"]
        which = p["which"]

        def _judge(delta: int, name: str) -> str:
            if delta > 20:
                return f"PASS ({name} +{delta} ticks)"
            if delta < -20:
                return f"INVERTED ({name} {delta} ticks — swap C1/C2 or motor leads)"
            return f"FAIL ({name} {delta} ticks — no movement/encoder)"

        if which == "left":
            res = _judge(dl, "L")
            self._motor_test_results["left"] = res
        elif which == "right":
            res = _judge(dr, "R")
            self._motor_test_results["right"] = res
        else:
            rl = _judge(dl, "L")
            rr = _judge(dr, "R")
            res = f"{rl} | {rr}"
            self._motor_test_results["left"] = rl
            self._motor_test_results["right"] = rr
            self._motor_test_results["both"] = res

        self._lbl_pulse_res.setText(f"Result: {res}")
        self._append_log(f"[MOTOR TEST] {which.upper()} -> {res}")

    def _on_servo_slider(self, ch: int, deg: int) -> None:
        self._servo_touched = True
        self._set_servo_target(ch, deg, update_slider=False)

    def _set_servo_target(self, ch: int, deg: int, update_slider: bool = True) -> None:
        self._servo_touched = True
        if update_slider:
            sld = self._servo_sliders[ch]
            sld.blockSignals(True)
            sld.setValue(deg)
            sld.blockSignals(False)
        if self._demo is not None:
            self._demo.set_servo(ch, float(deg))
        elif self._stlink.is_running() and self._stm.stlink_connected:
            self._stlink.send_servo(ch, deg)
        elif (link := self._active_stream_link()) is not None:
            link.send_passthrough(f"SRV,{ch},{deg}")

    def _apply_servo_preset(self, vals: tuple[int | None, ...]) -> None:
        if self._servo_cal_active:
            self._release_all_servo_overrides()
        for ch, v in enumerate(vals):
            if v is not None:
                self._set_servo_target(ch, v, update_slider=True)

    def _on_servo_cal_ch_changed(self, _idx: int) -> None:
        if self._servo_cal_active:
            self._release_all_servo_overrides()
        ch = self._cmb_cal_ch.currentData()
        if ch is not None:
            cur_us = self._stm.servo_us[ch] if (self._stm.servo_has_us and self._stm.servo_us[ch] >= 500) else 1500
            self._sld_cal_us.blockSignals(True)
            self._sld_cal_us.setValue(max(500, min(2500, cur_us)))
            self._sld_cal_us.blockSignals(False)
            self._lbl_cal_us.setText(f"{self._sld_cal_us.value()} µs")
            self._update_servo_cal_line()

    def _on_servo_cal_toggled(self, on: bool) -> None:
        self._servo_cal_active = on
        ch = self._cmb_cal_ch.currentData()
        if ch is None:
            return
        if on:
            self._servo_touched = True
            self._send_servo_us(ch, self._sld_cal_us.value())
            self._append_log(f"[SERVO CAL] Override ON for Ch {ch} @ {self._sld_cal_us.value()} µs.")
        else:
            self._send_servo_us(ch, 0)
            self._append_log(f"[SERVO CAL] Override released for Ch {ch}.")

    def _on_servo_cal_slider(self, us: int) -> None:
        self._lbl_cal_us.setText(f"{us} µs")
        if self._servo_cal_active:
            ch = self._cmb_cal_ch.currentData()
            if ch is not None:
                self._send_servo_us(ch, us)

    def _send_servo_us(self, ch: int, us: int) -> None:
        self._servo_cal_beat = (self._servo_cal_beat + 1) & 0xFF
        if self._demo is not None:
            self._demo.set_servo_override_us(ch, us)
        elif self._stlink.is_running() and self._stm.stlink_connected:
            self._stlink.send_servo_us_override(ch, us, self._servo_cal_beat)
        elif (link := self._active_stream_link()) is not None:
            link.send_passthrough(f"SRVU,{ch},{us}")

    def _send_servo_cal_heartbeat(self) -> None:
        if not self._servo_cal_active:
            return
        ch = self._cmb_cal_ch.currentData()
        if ch is None:
            return
        self._servo_cal_beat = (self._servo_cal_beat + 1) & 0xFF
        if self._stlink.is_running() and self._stm.stlink_connected:
            self._stlink.send_servo_cal_beat(self._servo_cal_beat)
        elif (link := self._active_stream_link()) is not None:
            link.send_passthrough(f"SRVU,{ch},{self._sld_cal_us.value()}")

    def _release_all_servo_overrides(self) -> None:
        self._servo_cal_active = False
        self._chk_cal_ov.blockSignals(True)
        self._chk_cal_ov.setChecked(False)
        self._chk_cal_ov.blockSignals(False)
        for ch in range(4):
            self._send_servo_us(ch, 0)
        self._append_log("[SERVO CAL] All raw pulse overrides released.")

    def _capture_servo_endpoint(self, slot: int) -> None:
        ch = self._cmb_cal_ch.currentData()
        if ch is None:
            return
        us = self._sld_cal_us.value()
        self._servo_cal_caps[ch][slot] = us
        self._update_servo_cal_line()
        self._append_log(f"[SERVO CAL] Ch {ch} {'MIN' if slot == 0 else 'MAX'} captured = {us} µs.")

    def _update_servo_cal_line(self) -> None:
        ch = self._cmb_cal_ch.currentData()
        if ch is None:
            return
        name, dmin, dmax, umin, umax, _ = SERVO_SPECS[ch]
        c0, c1 = self._servo_cal_caps[ch]
        lo = c0 if c0 is not None else umin
        hi = c1 if c1 is not None else umax
        inv = "true" if lo > hi else "false"
        u_lo, u_hi = (hi, lo) if lo > hi else (lo, hi)
        slew = (180, 240, 260, 360)[ch]
        self._txt_cal_out.setText(f"{{{dmin:.1f}f, {dmax:.1f}f, {u_lo}U, {u_hi}U, {slew}.0f, {inv}}}, // {name}")

    def _send_cam_cmd(self, ch: str) -> None:
        if self._demo is not None:
            if ch in ("1", "2", "3"):
                self._demo.res_mode = int(ch) - 1
            elif ch in ("4", "5", "6"):
                self._demo.flash = int(ch) - 4
            elif ch == "W":
                self._append_log("[DEMO] White balance calibrated.")
            return
        if (link := self._active_stream_link()) is not None:
            link.send_cmd(ch)
        elif self._stlink.is_running() and self._stm.stlink_connected:
            self._stlink.send_esp_cmd(ch)

    def _cmd_tof_rescan(self) -> None:
        self._append_log("[TOF] Rescan requested.")
        if self._stlink.is_running() and self._stm.stlink_connected:
            self._stlink.send_tof_rescan()
        elif (link := self._active_stream_link()) is not None:
            link.send_cmd("T")

    def _cmd_ir_mode(self, mode: int) -> None:
        if self._demo is not None:
            self._demo.ir_on = mode != 0
            return
        if self._stlink.is_running() and self._stm.stlink_connected:
            self._stlink.send_ir_mode(mode)
        elif (link := self._active_stream_link()) is not None:
            link.send_cmd("O" if mode != 0 else "X")

    def _cmd_ir_cal(self) -> None:
        self._append_log("[LINE] 5-second sweep calibration started — sweep bar over white floor & black tape.")
        if self._stlink.is_running() and self._stm.stlink_connected:
            self._stlink.send_ir_cal()
        elif (link := self._active_stream_link()) is not None:
            link.send_cmd("C")

    def _toggle_overlays(self, on: bool) -> None:
        self._cam_view.show_overlays = on
        self._cam_view.update()

    def _save_snapshot(self) -> None:
        jpg = self._cam_view.current_jpeg()
        if not jpg:
            self._append_log("[SNAP] No frame available yet.")
            return
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        out = Path.cwd() / f"kati_snap_{ts}.jpg"
        out.write_bytes(jpg)
        self._append_log(f"[SNAP] Saved {out}")

    def _send_console_cmd(self) -> None:
        txt = self._txt_cmd.text().strip()
        if not txt:
            return
        self._txt_cmd.clear()
        self._append_log(f"> {txt}")
        link = self._active_stream_link()
        if txt.startswith("!") and link is not None:
            link.send_passthrough(txt[1:])
        elif len(txt) == 1:
            self._send_cam_cmd(txt)
        elif link is not None:
            link.send_bytes((txt + "\n").encode("ascii", errors="ignore"))

    def _append_log(self, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self._log_edit.append(f"[{ts}] {msg}")

    # ------------------------------------------------------------------ Keyboard Riding
    def eventFilter(self, obj: QObject, event: QEvent) -> bool:
        if event.type() == QEvent.Type.WindowDeactivate:
            if self._active_drive_mode or self._active_raw_lr is not None:
                self._stop_drive()
            return False

        # Do not hijack typing inside text input boxes
        if isinstance(QApplication.focusWidget(), QLineEdit):
            return False

        if event.type() in (QEvent.Type.KeyPress, QEvent.Type.KeyRelease):
            if event.isAutoRepeat():
                return True
            key_map = {
                Qt.Key.Key_W: "w",
                Qt.Key.Key_Up: "w",
                Qt.Key.Key_S: "s",
                Qt.Key.Key_Down: "s",
                Qt.Key.Key_A: "a",
                Qt.Key.Key_Left: "a",
                Qt.Key.Key_D: "d",
                Qt.Key.Key_Right: "d",
                Qt.Key.Key_Q: "q",
                Qt.Key.Key_E: "e",
            }
            k = event.key()
            if k == Qt.Key.Key_Space and event.type() == QEvent.Type.KeyPress:
                self._emergency_stop()
                return True
            if k in key_map:
                ch = key_map[k]
                if event.type() == QEvent.Type.KeyPress:
                    self._start_drive(ch)
                elif self._active_drive_mode == ch:
                    self._stop_drive()
                return True
        return super().eventFilter(obj, event)

    # ------------------------------------------------------------------ Periodic UI Sync
    def _tick_ui(self) -> None:
        if self._demo is not None:
            self._cam, self._stm = self._demo.step()

        c = self._cam
        s = self._stm

        # Camera view & metadata
        self._cam_view.update_camera(c)
        fl = FLOOR_NAMES[s.vision_floor] if 0 <= s.vision_floor < len(FLOOR_NAMES) else "?"
        ob = OBJ_NAMES[s.vision_obj] if 0 <= s.vision_obj < len(OBJ_NAMES) else "?"
        pt = PATH_NAMES[s.vision_path] if 0 <= s.vision_path < len(PATH_NAMES) else "?"
        self._lbl_cam_meta.setText(
            f"Stage: {c.stage} ({c.obj_dist_cm}cm dx:{c.obj_dx:+d}) | Path: {c.path_state} | "
            f"STM32 $PB RX:{s.vision_rx_count} (floor:{fl} obj:{ob} path:{pt} gap:{s.vision_gap_deg:+d}°/{s.vision_gap_cm}cm)"
        )

        # ToF radar & table
        self._tof_radar.update_state(s)
        n_tof = bin(s.tof_online).count("1")
        self._lbl_tof_masks.setText(f"{n_tof}/8 online (0x{s.tof_online:02X}) · boot: 0x{s.tof_present:02X}")
        for i in range(8):
            on = bool((s.tof_online >> i) & 1)
            mm = s.tof_mm[i]
            mm_str = "OFF" if not on else ("--" if mm >= 2000 else str(mm))
            st_code = s.tof_status[i]
            st_str = "11 ok" if st_code == 11 else ("4 open" if st_code == 4 else str(st_code))
            it_mm = self._tof_table.item(i, 2)
            it_mm.setText(mm_str)
            it_mm.setForeground(tof_color(mm, on))
            self._tof_table.item(i, 3).setText(st_str if on else "--")
            self._tof_table.item(i, 4).setText(str(s.tof_fails[i]))

        # Line bar
        self._line_widget.update_state(s)
        raw_note = "raw 0..2500 (0..3.3V)" if s.ir_has_raw else "norm 0..1000 (via serial)"
        self._lbl_line_info.setText(f"IR: {'ON' if s.ir_on else 'OFF'} | Pos: {s.ir_pos:+d} | {raw_note}")

        # Motors & Encoders
        self._lbl_enc_l.setText(f"{s.enc_l:+d}")
        self._lbl_enc_r.setText(f"{s.enc_r:+d}")
        self._lbl_pwm_l.setText(f"{s.pwm_l:+d}")
        self._lbl_pwm_r.setText(f"{s.pwm_r:+d}")
        self._lbl_vel_l.setText(f"{s.vel_l_mms:+.0f} mm/s")
        self._lbl_vel_r.setText(f"{s.vel_r_mms:+.0f} mm/s")
        self._lbl_dist_l.setText(f"{s.enc_l * MM_PER_TICK:+.0f} mm")
        self._lbl_dist_r.setText(f"{s.enc_r * MM_PER_TICK:+.0f} mm")

        # Gyro & Odometry
        self._odom_widget.update_state(s)
        self._lbl_gyro_ok.setText("ONLINE + CALIBRATED" if s.gyro_ok else ("OFFLINE / CALIBRATING" if s.is_fresh() else "--"))
        self._lbl_gyro_ok.setStyleSheet(
            f"font-family: monospace; font-weight: 700; color: {'#22c55e' if s.gyro_ok else '#f59e0b'};"
        )
        self._lbl_gyro_rate.setText(f"{s.gyro_dps:+.2f} °/s")
        self._lbl_pose_xy.setText(f"({s.pose_x_mm:+d}, {s.pose_y_mm:+d}) mm")
        self._lbl_hdg.setText(f"Gyro {s.heading_deg:.1f}° · Enc {s.heading_enc_deg:.1f}°")

        # Servos
        for ch in range(4):
            req = self._servo_sliders[ch].value()
            live = s.servo_deg[ch] if s.servo_live else None
            live_us = s.servo_us[ch] if (s.servo_has_us and s.servo_us[ch] > 0) else None
            pwr = (" [PWR]" if ((s.servo_on_mask >> ch) & 1) else " [IDLE]") if s.servo_has_on_mask else ""
            live_str = f"{live:+d}°/{live_us}µs" if (live is not None and live_us is not None) else (f"{live:+d}°" if live is not None else "--")
            self._servo_val_lbls[ch].setText(f"live: {live_str}{pwr} | req: {req:+d}° ({servo_deg_to_us(ch, req)} µs)")

        # Cockpit
        self._joy_widget.set_keys(s.joy_keys)
        rgb_parts = [name for bit, name in ((0, "R"), (1, "G"), (2, "B")) if (s.rgb_led >> bit) & 1]
        self._lbl_rgb.setText(f"RGB LED: {'+'.join(rgb_parts) if rgb_parts else 'OFF'}")
        self._lbl_rgb.setStyleSheet(_pill_style("ok" if rgb_parts else "off"))
        sd_name = SD_NAMES[s.sd_state] if 0 <= s.sd_state < len(SD_NAMES) else "?"
        self._lbl_sd.setText(
            f"SD: {sd_name} · LOG{s.sd_file:05d}.CSV ({s.sd_bytes/1024:.1f} KB) · err:{s.sd_errors} drop:{s.sd_dropped}"
            if s.sd_live
            else "SD: (ST-Link needed)"
        )
        self._lbl_rf.setText(
            f"CAM up:{c.cam_up_s}s rst:{c.cam_rst or '--'} heap:{c.cam_heap//1024}KB BO:{c.cam_brownouts} "
            f"CV:{c.cam_cv_us}µs | Dongle paired:{int(c.dongle_paired)} RSSI:{c.dongle_rssi}dBm"
        )

        self._update_health_and_checklist()

    def _update_health_and_checklist(self) -> None:
        c = self._cam
        s = self._stm
        fresh = s.is_fresh()
        n_tof = bin(s.tof_online).count("1")

        # Top health strip
        def set_pill(key: str, text: str, kind: str) -> None:
            self._pills[key].setText(text)
            self._pills[key].setStyleSheet(_pill_style(kind))

        set_pill("stm32", f"STM32: {s.source}" if fresh else "STM32: OFF", "ok" if fresh else "off")
        set_pill(
            "cam",
            f"CAM: {c.fps:.0f} FPS" if c.streaming else ("CAM: WAIT" if c.connected else "CAM: OFF"),
            "ok" if c.streaming else ("warn" if c.connected else "off"),
        )
        set_pill(
            "uart",
            f"CAM→STM32: {s.vision_rx_count}" if s.stlink_connected else "CAM→STM32: --",
            "ok" if s.vision_rx_count > 0 else ("warn" if s.stlink_connected else "off"),
        )
        set_pill(
            "tof",
            f"ToF: {n_tof}/8",
            "ok" if (fresh and n_tof == 8) else ("warn" if (fresh and n_tof > 0) else ("err" if fresh else "off")),
        )
        lifted = s.ir_has_raw and all(v >= 2480 for v in s.ir_raw)
        set_pill(
            "line",
            "LINE: LIFTED" if (fresh and lifted) else ("LINE: OK" if (fresh and s.ir_live) else "LINE: --"),
            "warn" if (fresh and lifted) else ("ok" if (fresh and s.ir_live) else "off"),
        )
        set_pill(
            "gyro",
            "GYRO: OK" if (fresh and s.gyro_ok) else ("GYRO: NO" if fresh else "GYRO: --"),
            "ok" if (fresh and s.gyro_ok) else ("err" if fresh else "off"),
        )
        set_pill("mot", "MOTORS: LIVE" if (fresh and s.mot_live) else "MOTORS: --", "ok" if (fresh and s.mot_live) else "off")
        set_pill("servo", "SERVOS: LIVE" if s.servo_live else "SERVOS: --", "ok" if s.servo_live else "off")
        set_pill(
            "sd",
            f"SD: {SD_NAMES[s.sd_state]}" if s.sd_live else "SD: --",
            "ok" if (s.sd_live and s.sd_state == 1) else ("err" if (s.sd_live and s.sd_state == 2) else "off"),
        )
        set_pill("oled", "OLED: ON" if (s.stlink_connected and s.oled_on) else "OLED: --", "info" if (s.stlink_connected and s.oled_on) else "off")
        set_pill("joy", f"JOY: 0x{s.joy_keys:02X}" if s.stlink_connected else "JOY: --", "info" if s.joy_keys else "off")

        # Tab 3 full checklist rows
        rst_name = RESET_NAMES[s.reset_cause] if 0 <= s.reset_cause < len(RESET_NAMES) else "?"
        missing_tof = [TOF_NAMES[i] for i in range(8) if not ((s.tof_online >> i) & 1)]
        rows = [
            (
                "PASS" if fresh else "WAIT",
                f"{s.source} · loop {s.loop_hz} Hz (max {s.loop_max_us} µs) · reset={rst_name}" if fresh else "Connect ST-Link or ESP-NOW/USB",
            ),
            (
                "PASS" if (fresh and n_tof == 8) else ("WARN" if (fresh and n_tof > 0) else ("FAIL" if fresh else "WAIT")),
                f"8/8 online (status 11)" if n_tof == 8 else (f"{n_tof}/8 online — missing: {', '.join(missing_tof)}" if fresh else "--"),
            ),
            (
                "WARN" if (fresh and lifted) else ("PASS" if (fresh and s.ir_live) else "WAIT"),
                "All channels ~3.3 V (bar lifted or VCC check needed)"
                if (fresh and lifted)
                else (f"IR {'ON' if s.ir_on else 'OFF'} · pos {s.ir_pos:+d} · min/max {min(s.ir_raw)}..{max(s.ir_raw)}" if s.ir_has_raw else (f"norm pos {s.ir_pos:+d}" if fresh else "--")),
            ),
            (
                "PASS" if (fresh and s.gyro_ok) else ("FAIL" if fresh else "WAIT"),
                f"Calibrated · heading {s.heading_deg:.1f}° · rate {s.gyro_dps:+.1f}°/s" if s.gyro_ok else ("Not answering on I2C4 (PB6/PB7 0x68)" if fresh else "--"),
            ),
            (
                "PASS" if "PASS" in self._motor_test_results["left"] else ("FAIL" if ("FAIL" in self._motor_test_results["left"] or "INVERTED" in self._motor_test_results["left"]) else ("LIVE" if (fresh and s.mot_live) else "WAIT")),
                f"enc={s.enc_l} pwm={s.pwm_l} | {self._motor_test_results['left']}",
            ),
            (
                "PASS" if "PASS" in self._motor_test_results["right"] else ("FAIL" if ("FAIL" in self._motor_test_results["right"] or "INVERTED" in self._motor_test_results["right"]) else ("LIVE" if (fresh and s.mot_live) else "WAIT")),
                f"enc={s.enc_r} pwm={s.pwm_r} | {self._motor_test_results['right']}",
            ),
            (
                "PASS" if c.streaming else ("WARN" if c.connected else "WAIT"),
                f"{c.width}x{c.height} @ {c.fps:.1f} FPS · stage={c.stage} · BO={c.cam_brownouts}" if c.streaming else c.status,
            ),
            (
                "PASS" if s.vision_rx_count > 0 else ("FAIL" if s.stlink_connected else "WAIT"),
                f"{s.vision_rx_count} packets received on STM32 USART2 (PD6 ← IO13)" if s.vision_rx_count > 0 else ("0 packets — check IO13→PD6, IO14←PD5, GND, 5V" if s.stlink_connected else "Connect ST-Link to verify"),
            ),
            (
                "PASS" if (s.servo_live and self._servo_touched) else ("LIVE" if s.servo_live else "WAIT"),
                f"Angles: Lift {s.servo_deg[0]}° Grip {s.servo_deg[1]}° Tilt {s.servo_deg[2]}° Pan {s.servo_deg[3]}°" if s.servo_live else "Test in Tab 2",
            ),
            (
                "PASS" if (s.sd_live and s.sd_state == 1 and s.sd_errors == 0) else ("FAIL" if (s.sd_live and s.sd_state == 2) else ("WARN" if s.sd_live else "WAIT")),
                f"{SD_NAMES[s.sd_state]} · LOG{s.sd_file:05d}.CSV ({s.sd_bytes/1024:.1f} KB, err {s.sd_errors})" if s.sd_live else "Connect ST-Link",
            ),
            (
                "PASS" if (s.stlink_connected and s.oled_on) else "WAIT",
                f"Page {OLED_PAGES[s.oled_page] if s.oled_page < 5 else s.oled_page} · {'ON' if s.oled_on else 'SLEEP/UNPLUGGED'}" if s.stlink_connected else "Connect ST-Link",
            ),
            (
                "PASS" if s.stlink_connected else "WAIT",
                f"Joy mask 0x{s.joy_keys:02X} · RGB 0x{s.rgb_led:X}" if s.stlink_connected else "Connect ST-Link",
            ),
        ]
        col_map = {
            "PASS": QColor("#22c55e"),
            "LIVE": QColor("#38bdf8"),
            "WARN": QColor("#f59e0b"),
            "FAIL": QColor("#ef4444"),
            "WAIT": QColor("#64748b"),
        }
        for i, (st, note) in enumerate(rows):
            it_st = self._chk_table.item(i, 1)
            it_st.setText(st)
            it_st.setForeground(col_map.get(st, QColor("#94a3b8")))
            self._chk_table.item(i, 2).setText(note)

    def closeEvent(self, event) -> None:
        self._stop_drive()
        if self._servo_cal_active:
            self._release_all_servo_overrides()
        self._flasher.cancel()
        self._serial.stop()
        self._bt.stop()
        self._stlink.stop()
        super().closeEvent(event)


def main() -> None:
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLESHEET)
    start_demo = "--demo" in sys.argv
    win = KatiDiagnosticsWindow(start_demo=start_demo)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
