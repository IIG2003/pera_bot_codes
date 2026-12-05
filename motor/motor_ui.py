from __future__ import annotations

import math
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass

import numpy as np
import pyqtgraph as pg
import serial
from serial.tools import list_ports
from PySide6.QtCore import QEvent, QObject, Qt, QTimer, Signal
from PySide6.QtGui import QFont, QWheelEvent
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSizePolicy,
    QSlider,
    QSpinBox,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

# Configure pyqtgraph for a clean, light, antialiased appearance
pg.setConfigOptions(background="#ffffff", foreground="#1f2328", antialias=True)

LIGHT_STYLESHEET = """
QMainWindow, QWidget {
    background-color: #f6f8fa;
    color: #1f2328;
    font-family: "Inter", "Segoe UI", "Noto Sans", sans-serif;
    font-size: 13px;
}
QGroupBox {
    background-color: #ffffff;
    border: 1px solid #d0d7de;
    border-radius: 10px;
    margin-top: 10px;
    padding: 12px 10px 10px 10px;
    font-weight: 600;
    color: #24292f;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 12px;
    padding: 0 6px;
    background-color: #ffffff;
    color: #0969da;
}
QFrame#metricCard {
    background-color: #f6f8fa;
    border: 1px solid #d8dee4;
    border-radius: 8px;
    padding: 6px;
}
QPushButton {
    background-color: #ffffff;
    border: 1px solid #d0d7de;
    border-radius: 7px;
    padding: 7px 12px;
    font-weight: 600;
    color: #24292f;
}
QPushButton:hover {
    background-color: #f3f4f6;
    border-color: #8c959f;
}
QPushButton:pressed {
    background-color: #eaeef2;
}
QPushButton#primaryBtn {
    background-color: #0969da;
    border-color: #0969da;
    color: #ffffff;
}
QPushButton#primaryBtn:hover {
    background-color: #0860ca;
}
QPushButton#dangerBtn {
    background-color: #cf222e;
    border-color: #cf222e;
    color: #ffffff;
}
QPushButton#dangerBtn:hover {
    background-color: #a40e26;
}
QPushButton#driveBtn {
    min-width: 68px;
    min-height: 48px;
    font-size: 14px;
    font-weight: 700;
    border-radius: 9px;
}
QPushButton#driveBtn[active="true"] {
    background-color: #0969da;
    border-color: #0969da;
    color: #ffffff;
}
QPushButton#stopBtn {
    min-width: 68px;
    min-height: 48px;
    font-size: 13px;
    font-weight: 700;
    border-radius: 9px;
    background-color: #fff5f5;
    border-color: #f5b5b8;
    color: #cf222e;
}
QPushButton#stopBtn[active="true"] {
    background-color: #cf222e;
    border-color: #cf222e;
    color: #ffffff;
}
QComboBox, QSpinBox, QDoubleSpinBox {
    background-color: #ffffff;
    border: 1px solid #d0d7de;
    border-radius: 6px;
    padding: 4px 8px;
    color: #1f2328;
}
QSlider::groove:horizontal {
    height: 6px;
    background: #d8dee4;
    border-radius: 3px;
}
QSlider::sub-page:horizontal {
    background: #0969da;
    border-radius: 3px;
}
QSlider::handle:horizontal {
    background: #ffffff;
    border: 2px solid #0969da;
    width: 16px;
    height: 16px;
    margin: -6px 0;
    border-radius: 9px;
}
QLabel#statusBadge {
    padding: 4px 10px;
    border-radius: 12px;
    font-weight: 600;
    font-size: 12px;
}
QLabel#statusBadge[connected="false"] {
    background-color: #ffebe9;
    color: #cf222e;
    border: 1px solid #ffcecb;
}
QLabel#statusBadge[connected="true"] {
    background-color: #dafbe1;
    color: #1a7f37;
    border: 1px solid #aceebb;
}
QLabel#muted {
    color: #57606a;
    font-size: 12px;
}
QLabel#metricValue {
    font-size: 16px;
    font-weight: 700;
    color: #1f2328;
}
"""


class SerialManager(QObject):
    """Background serial reader/writer with ESP32-safe DTR/RTS handling."""

    telemetry_received = Signal(int, int, int, int, int, int)
    log_received = Signal(str)
    connection_changed = Signal(bool, str)

    def __init__(self) -> None:
        super().__init__()
        self._ser: serial.Serial | None = None
        self._lock = threading.Lock()
        self._running = False
        self._thread: threading.Thread | None = None

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def connect_port(self, port: str, baud: int = 115200) -> None:
        self.disconnect_port()
        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = baud
            ser.timeout = 0.05
            ser.write_timeout = 0.2
            # Keep DTR/RTS low before opening so ESP32 auto-reset does not stall the chip
            ser.dtr = False
            ser.rts = False
            ser.open()
        except Exception as exc:
            self.connection_changed.emit(False, f"Failed to open {port}: {exc}")
            return

        self._ser = ser
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        self.connection_changed.emit(True, f"Connected to {port} @ {baud}")

    def disconnect_port(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=0.5)
            self._thread = None
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
        self.connection_changed.emit(False, "Disconnected")

    def send(self, text: str) -> bool:
        with self._lock:
            if self._ser is None or not self._ser.is_open:
                return False
            try:
                self._ser.write(text.encode("ascii"))
                self._ser.flush()
                return True
            except Exception as exc:
                self.log_received.emit(f"Write error: {exc}")
                return False

    def _read_loop(self) -> None:
        buf = bytearray()
        while self._running and self._ser is not None and self._ser.is_open:
            try:
                chunk = self._ser.read(256)
                if not chunk:
                    continue
                buf.extend(chunk)
                while b"\n" in buf:
                    raw_line, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    line = raw_line.decode("utf-8", errors="ignore").strip()
                    if not line:
                        continue
                    self._parse_line(line)
            except serial.SerialException as exc:
                self._running = False
                self.connection_changed.emit(False, f"Serial lost: {exc}")
                break
            except Exception:
                continue

    def _parse_line(self, line: str) -> None:
        if line.startswith("T,"):
            parts = line.split(",")
            if len(parts) == 7:
                try:
                    t_ms = int(parts[1])
                    l_ticks = int(parts[2])
                    r_ticks = int(parts[3])
                    l_pwm = int(parts[4])
                    r_pwm = int(parts[5])
                    base_spd = int(parts[6])
                    self.telemetry_received.emit(
                        t_ms, l_ticks, r_ticks, l_pwm, r_pwm, base_spd
                    )
                    return
                except ValueError:
                    pass
        self.log_received.emit(line)


@dataclass
class RobotParams:
    wheel_diameter_mm: float = 44.0
    wheelbase_mm: float = 120.0
    ticks_per_rev: float = 350.0
    invert_left: bool = False
    invert_right: bool = False
    estimate_from_pwm: bool = False
    pwm_max_speed_cm_s: float = 28.0  # Approx no-load linear speed at PWM=255 for N20


class OdometryTracker:
    """Differential-drive kinematics + history buffers for plotting."""

    def __init__(self, max_time_samples: int = 600, max_path_points: int = 6000) -> None:
        self.params = RobotParams()
        self.max_time_samples = max_time_samples
        self.max_path_points = max_path_points
        self.reset()

    def reset(self) -> None:
        self.t0_ms: int | None = None
        self.prev_t_ms: int | None = None
        self.prev_l_ticks: int | None = None
        self.prev_r_ticks: int | None = None

        # Pose starts at origin facing UP (+Y = pi/2 rad) so 'W' moves up, 'A' left, 'D' right
        self.x_cm = 0.0
        self.y_cm = 0.0
        self.theta_rad = math.pi / 2.0

        self.dist_l_cm = 0.0
        self.dist_r_cm = 0.0
        self.total_path_cm = 0.0

        self.vel_l_cm_s = 0.0
        self.vel_r_cm_s = 0.0
        self.vel_linear_cm_s = 0.0

        self.last_l_ticks = 0
        self.last_r_ticks = 0
        self.last_l_pwm = 0
        self.last_r_pwm = 0

        self.times: deque[float] = deque(maxlen=self.max_time_samples)
        self.vel_l_hist: deque[float] = deque(maxlen=self.max_time_samples)
        self.vel_r_hist: deque[float] = deque(maxlen=self.max_time_samples)
        self.vel_lin_hist: deque[float] = deque(maxlen=self.max_time_samples)
        self.dist_l_hist: deque[float] = deque(maxlen=self.max_time_samples)
        self.dist_r_hist: deque[float] = deque(maxlen=self.max_time_samples)

        self.path_x: list[float] = [0.0]
        self.path_y: list[float] = [0.0]
        # Direction chevrons placed periodically along the path: (x, y, theta)
        self.path_arrows: list[tuple[float, float, float]] = []
        self._dist_since_arrow = 0.0

    @property
    def cm_per_tick(self) -> float:
        circ_cm = math.pi * (self.params.wheel_diameter_mm / 10.0)
        return circ_cm / max(1.0, self.params.ticks_per_rev)

    @property
    def wheelbase_cm(self) -> float:
        return max(1.0, self.params.wheelbase_mm / 10.0)

    def update(
        self,
        t_ms: int,
        raw_l_ticks: int,
        raw_r_ticks: int,
        l_pwm: int,
        r_pwm: int,
    ) -> None:
        l_ticks = -raw_l_ticks if self.params.invert_left else raw_l_ticks
        r_ticks = -raw_r_ticks if self.params.invert_right else raw_r_ticks

        self.last_l_ticks = l_ticks
        self.last_r_ticks = r_ticks
        self.last_l_pwm = l_pwm
        self.last_r_pwm = r_pwm

        if self.t0_ms is None:
            self.t0_ms = t_ms
            self.prev_t_ms = t_ms
            self.prev_l_ticks = l_ticks
            self.prev_r_ticks = r_ticks
            self.times.append(0.0)
            self.vel_l_hist.append(0.0)
            self.vel_r_hist.append(0.0)
            self.vel_lin_hist.append(0.0)
            self.dist_l_hist.append(0.0)
            self.dist_r_hist.append(0.0)
            return

        dt = (t_ms - self.prev_t_ms) / 1000.0 if self.prev_t_ms is not None else 0.0
        if dt <= 0.0 or dt > 2.0:
            # Handle ESP32 reboot / wraparound gracefully
            self.prev_t_ms = t_ms
            self.prev_l_ticks = l_ticks
            self.prev_r_ticks = r_ticks
            return

        if self.params.estimate_from_pwm:
            # Dead-reckoning preview directly from PWM when encoder wires are not attached
            scale = self.params.pwm_max_speed_cm_s / 255.0
            inst_vl = l_pwm * scale
            inst_vr = r_pwm * scale
            dl = inst_vl * dt
            dr = inst_vr * dt
        else:
            dl = (l_ticks - (self.prev_l_ticks or 0)) * self.cm_per_tick
            dr = (r_ticks - (self.prev_r_ticks or 0)) * self.cm_per_tick
            inst_vl = dl / dt
            inst_vr = dr / dt

        self.prev_t_ms = t_ms
        self.prev_l_ticks = l_ticks
        self.prev_r_ticks = r_ticks

        # Light EMA smoothing for clean velocity plots
        alpha = 0.35
        self.vel_l_cm_s = alpha * inst_vl + (1.0 - alpha) * self.vel_l_cm_s
        self.vel_r_cm_s = alpha * inst_vr + (1.0 - alpha) * self.vel_r_cm_s
        self.vel_linear_cm_s = 0.5 * (self.vel_l_cm_s + self.vel_r_cm_s)

        self.dist_l_cm += dl
        self.dist_r_cm += dr

        d_center = 0.5 * (dl + dr)
        d_theta = (dr - dl) / self.wheelbase_cm

        # Midpoint (RK2) integration
        theta_mid = self.theta_rad + 0.5 * d_theta
        self.x_cm += d_center * math.cos(theta_mid)
        self.y_cm += d_center * math.sin(theta_mid)
        self.theta_rad += d_theta
        self.total_path_cm += abs(d_center)

        t_rel = (t_ms - self.t0_ms) / 1000.0
        self.times.append(t_rel)
        self.vel_l_hist.append(self.vel_l_cm_s)
        self.vel_r_hist.append(self.vel_r_cm_s)
        self.vel_lin_hist.append(self.vel_linear_cm_s)
        self.dist_l_hist.append(self.dist_l_cm)
        self.dist_r_hist.append(self.dist_r_cm)

        if abs(d_center) > 0.02 or abs(d_theta) > 0.005:
            self.path_x.append(self.x_cm)
            self.path_y.append(self.y_cm)
            if len(self.path_x) > self.max_path_points:
                self.path_x = self.path_x[-self.max_path_points :]
                self.path_y = self.path_y[-self.max_path_points :]

            self._dist_since_arrow += abs(d_center)
            if self._dist_since_arrow >= 4.0:
                arrow_angle = self.theta_rad if d_center >= 0 else self.theta_rad + math.pi
                self.path_arrows.append((self.x_cm, self.y_cm, arrow_angle))
                if len(self.path_arrows) > 300:
                    self.path_arrows = self.path_arrows[-300:]
                self._dist_since_arrow = 0.0


class ZoomablePathPlot(pg.PlotWidget):
    """PlotWidget with reliable mouse-wheel and laptop-touchpad zooming."""

    user_interacted = Signal()

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.setMouseEnabled(x=True, y=True)
        self.getViewBox().sigRangeChangedManually.connect(self._on_manual_range)

    def _on_manual_range(self, _mask) -> None:
        self.user_interacted.emit()

    def wheelEvent(self, ev: QWheelEvent) -> None:
        # Support both standard mouse wheels (angleDelta) and Wayland/touchpad smooth scroll (pixelDelta)
        delta = ev.angleDelta().y()
        if delta == 0:
            delta = ev.angleDelta().x()
        if delta == 0:
            delta = ev.pixelDelta().y() * 2
        if delta == 0:
            super().wheelEvent(ev)
            return

        # Positive delta (scroll up) -> zoom in (<1), negative -> zoom out (>1)
        factor = 0.85 ** (delta / 120.0)
        factor = max(0.5, min(2.0, factor))

        vb = self.getViewBox()
        scene_pos = self.mapToScene(ev.position().toPoint())
        data_pos = vb.mapSceneToView(scene_pos)
        self.zoom_around(factor, center=(data_pos.x(), data_pos.y()))
        self.user_interacted.emit()
        ev.accept()

    def zoom_around(self, factor: float, center: tuple[float, float] | None = None) -> None:
        vb = self.getViewBox()
        vr = vb.viewRange()
        x0, x1 = vr[0]
        y0, y1 = vr[1]
        span_x = x1 - x0
        span_y = y1 - y0

        # Prevent zooming to degenerate or astronomically huge ranges
        new_span_x = span_x * factor
        new_span_y = span_y * factor
        if min(new_span_x, new_span_y) < 2.0 or max(new_span_x, new_span_y) > 20000.0:
            return

        if center is None:
            cx = 0.5 * (x0 + x1)
            cy = 0.5 * (y0 + y1)
        else:
            cx, cy = center

        nx0 = cx - (cx - x0) * factor
        nx1 = cx + (x1 - cx) * factor
        ny0 = cy - (cy - y0) * factor
        ny1 = cy + (y1 - cy) * factor
        vb.setRange(xRange=(nx0, nx1), yRange=(ny0, ny1), padding=0)


class MotorDashboard(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("ESP32 N20 Motor Controller & Path Telemetry")
        self.resize(1240, 780)
        self.setStyleSheet(LIGHT_STYLESHEET)

        self.serial_mgr = SerialManager()
        self.odom = OdometryTracker()
        self.active_mode = "x"
        self._last_speed_send = 0.0
        self._pending_speed: int | None = None

        self._build_ui()
        self._connect_signals()
        self._refresh_ports()

        # Plot refresh at 20 Hz (decoupled from serial thread for rock-solid UI smoothness)
        self._plot_timer = QTimer(self)
        self._plot_timer.setInterval(50)
        self._plot_timer.timeout.connect(self._refresh_visuals)
        self._plot_timer.start()

        # Debounced speed slider sender
        self._speed_timer = QTimer(self)
        self._speed_timer.setInterval(60)
        self._speed_timer.timeout.connect(self._flush_pending_speed)
        self._speed_timer.start()

        # Catch global WASD keypresses when not typing into a numeric spinbox
        QApplication.instance().installEventFilter(self)

    # ---------------- UI Construction ----------------
    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        main_layout = QVBoxLayout(root)
        main_layout.setContentsMargins(12, 10, 12, 10)
        main_layout.setSpacing(10)

        # ---- Top Connection Bar ----
        top_bar = QFrame()
        top_bar.setStyleSheet(
            "QFrame { background: #ffffff; border: 1px solid #d0d7de; border-radius: 10px; }"
        )
        top_layout = QHBoxLayout(top_bar)
        top_layout.setContentsMargins(12, 8, 12, 8)
        top_layout.setSpacing(8)

        title_lbl = QLabel("ESP32 Motor Studio")
        title_font = QFont()
        title_font.setPointSize(13)
        title_font.setBold(True)
        title_lbl.setFont(title_font)
        top_layout.addWidget(title_lbl)

        top_layout.addSpacing(12)
        top_layout.addWidget(QLabel("Port:"))
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(170)
        top_layout.addWidget(self.port_combo)

        self.refresh_btn = QPushButton("Refresh")
        top_layout.addWidget(self.refresh_btn)

        self.connect_btn = QPushButton("Connect")
        self.connect_btn.setObjectName("primaryBtn")
        top_layout.addWidget(self.connect_btn)

        self.status_badge = QLabel("Disconnected")
        self.status_badge.setObjectName("statusBadge")
        self.status_badge.setProperty("connected", False)
        top_layout.addWidget(self.status_badge)

        top_layout.addStretch()

        self.reset_btn = QPushButton("Reset Path & Distance")
        top_layout.addWidget(self.reset_btn)

        main_layout.addWidget(top_bar)

        # ---- Main Split Body ----
        splitter = QSplitter(Qt.Horizontal)
        splitter.setHandleWidth(6)

        left_panel = self._build_left_panel()
        right_panel = self._build_right_panel()

        splitter.addWidget(left_panel)
        splitter.addWidget(right_panel)
        splitter.setStretchFactor(0, 0)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([360, 860])

        main_layout.addWidget(splitter, 1)

        # Subtle bottom hint bar
        self.status_msg = QLabel(
            "Keys: W = Forward (CW)  |  S = Reverse (CCW)  |  A = Turn Left  |  D = Turn Right  |  Space/X = Stop  |  +/- = Speed"
        )
        self.status_msg.setObjectName("muted")
        main_layout.addWidget(self.status_msg)

    def _build_left_panel(self) -> QWidget:
        panel = QWidget()
        panel.setMinimumWidth(330)
        panel.setMaximumWidth(410)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        # 1. Drive Controls (WASD)
        drive_group = QGroupBox("Drive Control (W / A / S / D)")
        drive_layout = QVBoxLayout(drive_group)
        drive_layout.setSpacing(8)

        pad_grid = QGridLayout()
        pad_grid.setSpacing(8)

        self.btn_w = QPushButton("W\nForward")
        self.btn_w.setObjectName("driveBtn")
        self.btn_a = QPushButton("A\nLeft")
        self.btn_a.setObjectName("driveBtn")
        self.btn_stop = QPushButton("STOP\nSpace / X")
        self.btn_stop.setObjectName("stopBtn")
        self.btn_stop.setProperty("active", True)
        self.btn_d = QPushButton("D\nRight")
        self.btn_d.setObjectName("driveBtn")
        self.btn_s = QPushButton("S\nReverse")
        self.btn_s.setObjectName("driveBtn")

        pad_grid.addWidget(self.btn_w, 0, 1)
        pad_grid.addWidget(self.btn_a, 1, 0)
        pad_grid.addWidget(self.btn_stop, 1, 1)
        pad_grid.addWidget(self.btn_d, 1, 2)
        pad_grid.addWidget(self.btn_s, 2, 1)
        drive_layout.addLayout(pad_grid)

        self.hold_mode_chk = QCheckBox("Hold-to-drive (release key/button to stop)")
        drive_layout.addWidget(self.hold_mode_chk)

        layout.addWidget(drive_group)

        # 2. Speed Control
        speed_group = QGroupBox("Motor Speed (PWM 0 – 255)")
        speed_layout = QVBoxLayout(speed_group)
        speed_layout.setSpacing(6)

        slider_row = QHBoxLayout()
        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setRange(0, 255)
        self.speed_slider.setValue(160)
        self.speed_spin = QSpinBox()
        self.speed_spin.setRange(0, 255)
        self.speed_spin.setValue(160)
        self.speed_spin.setFixedWidth(72)
        slider_row.addWidget(self.speed_slider, 1)
        slider_row.addWidget(self.speed_spin)
        speed_layout.addLayout(slider_row)

        preset_row = QHBoxLayout()
        for label, val in [("Slow (100)", 100), ("Med (160)", 160), ("Fast (220)", 220), ("Max (255)", 255)]:
            btn = QPushButton(label)
            btn.clicked.connect(lambda _=False, v=val: self.speed_slider.setValue(v))
            preset_row.addWidget(btn)
        speed_layout.addLayout(preset_row)

        layout.addWidget(speed_group)

        # 3. Live Motor Telemetry
        telem_group = QGroupBox("Live Distance & Velocity")
        telem_grid = QGridLayout(telem_group)
        telem_grid.setSpacing(8)

        self.lbl_l_dist = self._make_metric_card(telem_grid, 0, 0, "Left Motor Distance", "0.0 cm", "#0969da")
        self.lbl_r_dist = self._make_metric_card(telem_grid, 0, 1, "Right Motor Distance", "0.0 cm", "#e16f24")
        self.lbl_l_vel = self._make_metric_card(telem_grid, 1, 0, "Left Velocity", "0.0 cm/s", "#0969da")
        self.lbl_r_vel = self._make_metric_card(telem_grid, 1, 1, "Right Velocity", "0.0 cm/s", "#e16f24")
        self.lbl_pose = self._make_metric_card(telem_grid, 2, 0, "Position (X, Y)", "0.0, 0.0 cm", "#1a7f37")
        self.lbl_heading = self._make_metric_card(telem_grid, 2, 1, "Heading / Path", "90° | 0.0 cm", "#1a7f37")

        self.lbl_raw_info = QLabel("Ticks: L=0  R=0   |   PWM: L=0  R=0")
        self.lbl_raw_info.setObjectName("muted")
        self.lbl_raw_info.setAlignment(Qt.AlignCenter)
        telem_grid.addWidget(self.lbl_raw_info, 3, 0, 1, 2)

        layout.addWidget(telem_group)

        # 4. Calibration & Options
        cal_group = QGroupBox("Robot Geometry & Encoder Options")
        cal_grid = QGridLayout(cal_group)
        cal_grid.setSpacing(6)

        cal_grid.addWidget(QLabel("Wheel Ø (mm):"), 0, 0)
        self.spin_wheel_d = QDoubleSpinBox()
        self.spin_wheel_d.setRange(10.0, 200.0)
        self.spin_wheel_d.setValue(44.0)
        self.spin_wheel_d.setSingleStep(1.0)
        cal_grid.addWidget(self.spin_wheel_d, 0, 1)

        cal_grid.addWidget(QLabel("Wheelbase (mm):"), 1, 0)
        self.spin_wheelbase = QDoubleSpinBox()
        self.spin_wheelbase.setRange(30.0, 500.0)
        self.spin_wheelbase.setValue(120.0)
        self.spin_wheelbase.setSingleStep(5.0)
        cal_grid.addWidget(self.spin_wheelbase, 1, 1)

        cal_grid.addWidget(QLabel("Ticks / Rev:"), 2, 0)
        self.spin_cpr = QDoubleSpinBox()
        self.spin_cpr.setRange(1.0, 10000.0)
        self.spin_cpr.setDecimals(0)
        self.spin_cpr.setValue(350.0)
        self.spin_cpr.setSingleStep(10.0)
        cal_grid.addWidget(self.spin_cpr, 2, 1)

        inv_row = QHBoxLayout()
        self.chk_inv_l = QCheckBox("Invert Left Enc")
        self.chk_inv_r = QCheckBox("Invert Right Enc")
        inv_row.addWidget(self.chk_inv_l)
        inv_row.addWidget(self.chk_inv_r)
        cal_grid.addLayout(inv_row, 3, 0, 1, 2)

        self.chk_pwm_est = QCheckBox("Estimate path/velocity from PWM (no encoders)")
        self.chk_pwm_est.setToolTip(
            "Enable if encoder wires are not connected yet — estimates motion from PWM commands."
        )
        cal_grid.addWidget(self.chk_pwm_est, 4, 0, 1, 2)

        layout.addWidget(cal_group)
        layout.addStretch()
        return panel

    def _make_metric_card(
        self, grid: QGridLayout, row: int, col: int, title: str, initial: str, accent: str
    ) -> QLabel:
        card = QFrame()
        card.setObjectName("metricCard")
        vbox = QVBoxLayout(card)
        vbox.setContentsMargins(8, 6, 8, 6)
        vbox.setSpacing(2)

        t_lbl = QLabel(title)
        t_lbl.setStyleSheet(f"color: {accent}; font-size: 11px; font-weight: 600;")
        v_lbl = QLabel(initial)
        v_lbl.setObjectName("metricValue")
        vbox.addWidget(t_lbl)
        vbox.addWidget(v_lbl)

        grid.addWidget(card, row, col)
        return v_lbl

    def _build_right_panel(self) -> QWidget:
        panel = QWidget()
        vbox = QVBoxLayout(panel)
        vbox.setContentsMargins(0, 0, 0, 0)
        vbox.setSpacing(8)

        # ---- Top: 2D Path & Direction Map ----
        path_group = QGroupBox("2D Robot Path & Direction (Top-Down Map)")
        path_layout = QVBoxLayout(path_group)
        path_layout.setContentsMargins(8, 12, 8, 8)
        path_layout.setSpacing(6)

        path_toolbar = QHBoxLayout()
        path_toolbar.setSpacing(6)

        self.btn_zoom_in = QPushButton("Zoom In (+)")
        self.btn_zoom_out = QPushButton("Zoom Out (-)")
        self.btn_fit_path = QPushButton("Fit Path")
        self.btn_center_robot = QPushButton("Center Robot")
        self.chk_auto_fit = QCheckBox("Auto-Fit")
        self.chk_auto_fit.setChecked(True)
        self.chk_auto_fit.setToolTip("Automatically zoom out as the robot moves beyond the view")

        for b in (self.btn_zoom_in, self.btn_zoom_out, self.btn_fit_path, self.btn_center_robot):
            b.setStyleSheet("padding: 4px 10px; font-size: 12px;")

        path_toolbar.addWidget(self.btn_zoom_in)
        path_toolbar.addWidget(self.btn_zoom_out)
        path_toolbar.addWidget(self.btn_fit_path)
        path_toolbar.addWidget(self.btn_center_robot)
        path_toolbar.addSpacing(8)
        path_toolbar.addWidget(self.chk_auto_fit)
        path_toolbar.addStretch()

        hint_lbl = QLabel("Scroll to zoom · Drag to pan")
        hint_lbl.setObjectName("muted")
        path_toolbar.addWidget(hint_lbl)

        path_layout.addLayout(path_toolbar)

        self.path_plot = ZoomablePathPlot()
        self.path_plot.setLabel("left", "Y Position", units="cm")
        self.path_plot.setLabel("bottom", "X Position", units="cm")
        self.path_plot.showGrid(x=True, y=True, alpha=0.25)
        self.path_plot.setAspectLocked(True)
        self.path_plot.enableAutoRange(False)
        self.path_plot.setRange(xRange=(-25, 25), yRange=(-15, 35), padding=0)

        # Origin crosshair
        self.path_plot.addLine(x=0, pen=pg.mkPen("#d0d7de", style=Qt.DashLine))
        self.path_plot.addLine(y=0, pen=pg.mkPen("#d0d7de", style=Qt.DashLine))

        # Start point marker
        self.start_marker = self.path_plot.plot(
            [0.0],
            [0.0],
            pen=None,
            symbol="o",
            symbolSize=9,
            symbolBrush="#1a7f37",
            symbolPen=pg.mkPen("#ffffff", width=1.5),
            name="Start",
        )

        # Path curve
        self.path_curve = self.path_plot.plot(
            [0.0], [0.0], pen=pg.mkPen("#0969da", width=2.5), name="Path"
        )

        # Direction chevrons along the path (drawn in one fast batch)
        self.path_dir_chevrons = self.path_plot.plot(
            [], [], pen=pg.mkPen("#1f6feb", width=1.6)
        )

        # Live robot body triangle + heading arrow
        self.robot_body = self.path_plot.plot(
            [],
            [],
            pen=pg.mkPen("#cf222e", width=2.2),
            fillLevel=None,
        )
        self.robot_heading_line = self.path_plot.plot(
            [], [], pen=pg.mkPen("#cf222e", width=2.5)
        )

        path_layout.addWidget(self.path_plot)

        # ---- Bottom: Velocity & Distance Graphs Side-by-Side ----
        bottom_split = QSplitter(Qt.Horizontal)

        vel_group = QGroupBox("Motor Velocities vs Time")
        vel_layout = QVBoxLayout(vel_group)
        vel_layout.setContentsMargins(8, 12, 8, 8)
        self.vel_plot = pg.PlotWidget()
        self.vel_plot.setLabel("left", "Velocity", units="cm/s")
        self.vel_plot.setLabel("bottom", "Time", units="s")
        self.vel_plot.showGrid(x=True, y=True, alpha=0.25)
        self.vel_plot.addLegend(offset=(10, 10))
        self.vel_l_curve = self.vel_plot.plot(pen=pg.mkPen("#0969da", width=2), name="Left")
        self.vel_r_curve = self.vel_plot.plot(pen=pg.mkPen("#e16f24", width=2), name="Right")
        self.vel_lin_curve = self.vel_plot.plot(
            pen=pg.mkPen("#1a7f37", width=1.8, style=Qt.DashLine), name="Linear"
        )
        vel_layout.addWidget(self.vel_plot)

        dist_group = QGroupBox("Motor Distance Traveled vs Time")
        dist_layout = QVBoxLayout(dist_group)
        dist_layout.setContentsMargins(8, 12, 8, 8)
        self.dist_plot = pg.PlotWidget()
        self.dist_plot.setLabel("left", "Distance", units="cm")
        self.dist_plot.setLabel("bottom", "Time", units="s")
        self.dist_plot.showGrid(x=True, y=True, alpha=0.25)
        self.dist_plot.addLegend(offset=(10, 10))
        self.dist_l_curve = self.dist_plot.plot(pen=pg.mkPen("#0969da", width=2), name="Left")
        self.dist_r_curve = self.dist_plot.plot(pen=pg.mkPen("#e16f24", width=2), name="Right")
        dist_layout.addWidget(self.dist_plot)

        bottom_split.addWidget(vel_group)
        bottom_split.addWidget(dist_group)

        v_split = QSplitter(Qt.Vertical)
        v_split.addWidget(path_group)
        v_split.addWidget(bottom_split)
        v_split.setSizes([430, 290])

        vbox.addWidget(v_split, 1)
        return panel

    # ---------------- Signal Wiring ----------------
    def _connect_signals(self) -> None:
        self.refresh_btn.clicked.connect(self._refresh_ports)
        self.connect_btn.clicked.connect(self._toggle_connection)
        self.reset_btn.clicked.connect(self._reset_odometry)

        # Path zoom / pan toolbar controls
        self.btn_zoom_in.clicked.connect(self._zoom_path_in)
        self.btn_zoom_out.clicked.connect(self._zoom_path_out)
        self.btn_fit_path.clicked.connect(self._fit_path_view)
        self.btn_center_robot.clicked.connect(self._center_on_robot)
        self.path_plot.user_interacted.connect(self._on_path_manual_interaction)

        # Drive button wiring (supports both toggle click and hold-to-drive)
        self._drive_buttons = {
            "w": self.btn_w,
            "s": self.btn_s,
            "a": self.btn_a,
            "d": self.btn_d,
            "x": self.btn_stop,
        }
        for cmd, btn in self._drive_buttons.items():
            btn.pressed.connect(lambda c=cmd: self._send_drive(c))
            if cmd != "x":
                btn.released.connect(self._on_drive_released)

        # Speed sync
        self.speed_slider.valueChanged.connect(self._on_speed_changed)
        self.speed_spin.valueChanged.connect(self.speed_slider.setValue)

        # Geometry params
        self.spin_wheel_d.valueChanged.connect(self._sync_params)
        self.spin_wheelbase.valueChanged.connect(self._sync_params)
        self.spin_cpr.valueChanged.connect(self._sync_params)
        self.chk_inv_l.toggled.connect(self._sync_params)
        self.chk_inv_r.toggled.connect(self._sync_params)
        self.chk_pwm_est.toggled.connect(self._sync_params)

        # Serial callbacks
        self.serial_mgr.telemetry_received.connect(self._on_telemetry)
        self.serial_mgr.connection_changed.connect(self._on_connection_changed)
        self.serial_mgr.log_received.connect(self._on_serial_log)

    def _refresh_ports(self) -> None:
        current = self.port_combo.currentText()
        self.port_combo.clear()
        ports = sorted(list_ports.comports(), key=lambda p: p.device)
        for p in ports:
            self.port_combo.addItem(f"{p.device}  ({p.description})", p.device)
        if not ports:
            self.port_combo.addItem("/dev/ttyUSB0", "/dev/ttyUSB0")
        elif current:
            idx = self.port_combo.findText(current)
            if idx >= 0:
                self.port_combo.setCurrentIndex(idx)

    def _toggle_connection(self) -> None:
        if self.serial_mgr.is_connected:
            self._send_drive("x")
            self.serial_mgr.disconnect_port()
        else:
            port = self.port_combo.currentData() or self.port_combo.currentText().split()[0]
            self.serial_mgr.connect_port(port, 115200)

    def _on_connection_changed(self, connected: bool, message: str) -> None:
        self.status_badge.setText("Connected" if connected else "Disconnected")
        self.status_badge.setProperty("connected", connected)
        self.status_badge.style().unpolish(self.status_badge)
        self.status_badge.style().polish(self.status_badge)

        self.connect_btn.setText("Disconnect" if connected else "Connect")
        self.connect_btn.setObjectName("dangerBtn" if connected else "primaryBtn")
        self.connect_btn.style().unpolish(self.connect_btn)
        self.connect_btn.style().polish(self.connect_btn)

        self.status_msg.setText(message)
        if connected:
            # Sync current UI speed slider to ESP32
            self.serial_mgr.send(f"V{self.speed_slider.value()}\n")

    def _on_serial_log(self, line: str) -> None:
        self.status_msg.setText(f"ESP32: {line}")

    def _sync_params(self) -> None:
        self.odom.params.wheel_diameter_mm = self.spin_wheel_d.value()
        self.odom.params.wheelbase_mm = self.spin_wheelbase.value()
        self.odom.params.ticks_per_rev = self.spin_cpr.value()
        self.odom.params.invert_left = self.chk_inv_l.isChecked()
        self.odom.params.invert_right = self.chk_inv_r.isChecked()
        self.odom.params.estimate_from_pwm = self.chk_pwm_est.isChecked()

    def _reset_odometry(self) -> None:
        self.odom.reset()
        if self.serial_mgr.is_connected:
            self.serial_mgr.send("r")
        self.chk_auto_fit.setChecked(True)
        self.path_plot.setRange(xRange=(-25, 25), yRange=(-15, 35), padding=0)
        self._refresh_visuals()

    def _on_path_manual_interaction(self) -> None:
        if self.chk_auto_fit.isChecked():
            self.chk_auto_fit.setChecked(False)

    def _zoom_path_in(self) -> None:
        self.chk_auto_fit.setChecked(False)
        self.path_plot.zoom_around(0.72)

    def _zoom_path_out(self) -> None:
        self.chk_auto_fit.setChecked(False)
        self.path_plot.zoom_around(1.38)

    def _fit_path_view(self) -> None:
        o = self.odom
        if not o.path_x:
            self.path_plot.setRange(xRange=(-25, 25), yRange=(-15, 35), padding=0)
            return
        min_x = min(o.path_x)
        max_x = max(o.path_x)
        min_y = min(o.path_y)
        max_y = max(o.path_y)
        cx = 0.5 * (min_x + max_x)
        cy = 0.5 * (min_y + max_y)
        half = max(20.0, 0.65 * max(max_x - min_x, max_y - min_y) + 8.0)
        self.path_plot.setRange(
            xRange=(cx - half, cx + half),
            yRange=(cy - half, cy + half),
            padding=0,
        )

    def _center_on_robot(self) -> None:
        self.chk_auto_fit.setChecked(False)
        vr = self.path_plot.viewRange()
        hx = 0.5 * (vr[0][1] - vr[0][0])
        hy = 0.5 * (vr[1][1] - vr[1][0])
        cx, cy = self.odom.x_cm, self.odom.y_cm
        self.path_plot.setRange(
            xRange=(cx - hx, cx + hx),
            yRange=(cy - hy, cy + hy),
            padding=0,
        )

    # ---------------- Controls ----------------
    def _set_active_button(self, cmd: str) -> None:
        self.active_mode = cmd
        for key, btn in self._drive_buttons.items():
            btn.setProperty("active", key == cmd)
            btn.style().unpolish(btn)
            btn.style().polish(btn)

    def _send_drive(self, cmd: str) -> None:
        self._set_active_button(cmd)
        if self.serial_mgr.is_connected:
            self.serial_mgr.send(cmd)
        else:
            self.status_msg.setText("Not connected — select your ESP32 port and click Connect.")

    def _on_drive_released(self) -> None:
        if self.hold_mode_chk.isChecked():
            self._send_drive("x")

    def _on_speed_changed(self, value: int) -> None:
        if self.speed_spin.value() != value:
            self.speed_spin.blockSignals(True)
            self.speed_spin.setValue(value)
            self.speed_spin.blockSignals(False)
        self._pending_speed = value

    def _flush_pending_speed(self) -> None:
        if self._pending_speed is None:
            return
        now = time.monotonic()
        if now - self._last_speed_send >= 0.05:
            val = self._pending_speed
            self._pending_speed = None
            self._last_speed_send = now
            if self.serial_mgr.is_connected:
                self.serial_mgr.send(f"V{val}\n")

    # ---------------- Keyboard Shortcuts ----------------
    def eventFilter(self, obj: QObject, event: QEvent) -> bool:
        # Don't intercept keys while editing numeric calibration inputs
        focused = QApplication.focusWidget()
        if isinstance(focused, (QSpinBox, QDoubleSpinBox, QComboBox)):
            return super().eventFilter(obj, event)

        if event.type() == QEvent.KeyPress and not event.isAutoRepeat():
            key = event.key()
            mapping = {
                Qt.Key_W: "w",
                Qt.Key_Up: "w",
                Qt.Key_S: "s",
                Qt.Key_Down: "s",
                Qt.Key_A: "a",
                Qt.Key_Left: "a",
                Qt.Key_D: "d",
                Qt.Key_Right: "d",
                Qt.Key_X: "x",
                Qt.Key_Space: "x",
            }
            if key in mapping:
                self._send_drive(mapping[key])
                return True
            if key in (Qt.Key_Plus, Qt.Key_Equal):
                self.speed_slider.setValue(min(255, self.speed_slider.value() + 15))
                return True
            if key == Qt.Key_Minus:
                self.speed_slider.setValue(max(0, self.speed_slider.value() - 15))
                return True

        elif event.type() == QEvent.KeyRelease and not event.isAutoRepeat():
            if self.hold_mode_chk.isChecked() and event.key() in (
                Qt.Key_W,
                Qt.Key_S,
                Qt.Key_A,
                Qt.Key_D,
                Qt.Key_Up,
                Qt.Key_Down,
                Qt.Key_Left,
                Qt.Key_Right,
            ):
                self._send_drive("x")
                return True

        return super().eventFilter(obj, event)

    # ---------------- Telemetry & Rendering ----------------
    def _on_telemetry(
        self,
        t_ms: int,
        l_ticks: int,
        r_ticks: int,
        l_pwm: int,
        r_pwm: int,
        _base_spd: int,
    ) -> None:
        self.odom.update(t_ms, l_ticks, r_ticks, l_pwm, r_pwm)

    def _refresh_visuals(self) -> None:
        o = self.odom

        # Update numeric metric cards
        self.lbl_l_dist.setText(f"{o.dist_l_cm:+.1f} cm")
        self.lbl_r_dist.setText(f"{o.dist_r_cm:+.1f} cm")
        self.lbl_l_vel.setText(f"{o.vel_l_cm_s:+.1f} cm/s")
        self.lbl_r_vel.setText(f"{o.vel_r_cm_s:+.1f} cm/s")
        self.lbl_pose.setText(f"{o.x_cm:+.1f}, {o.y_cm:+.1f} cm")
        heading_deg = math.degrees(o.theta_rad) % 360.0
        self.lbl_heading.setText(f"{heading_deg:.0f}°  |  {o.total_path_cm:.1f} cm")
        self.lbl_raw_info.setText(
            f"Ticks: L={o.last_l_ticks}  R={o.last_r_ticks}   |   "
            f"PWM: L={o.last_l_pwm}  R={o.last_r_pwm}"
        )

        # Update 2D Path
        self.path_curve.setData(o.path_x, o.path_y)
        if self.chk_auto_fit.isChecked():
            vr = self.path_plot.viewRange()
            margin_x = 0.12 * (vr[0][1] - vr[0][0])
            margin_y = 0.12 * (vr[1][1] - vr[1][0])
            if (
                o.x_cm < vr[0][0] + margin_x
                or o.x_cm > vr[0][1] - margin_x
                or o.y_cm < vr[1][0] + margin_y
                or o.y_cm > vr[1][1] - margin_y
            ):
                self._fit_path_view()
        self._draw_robot_pose(o.x_cm, o.y_cm, o.theta_rad)
        self._draw_path_chevrons(o.path_arrows)

        # Update time-series plots
        if o.times:
            t_arr = np.fromiter(o.times, dtype=float)
            self.vel_l_curve.setData(t_arr, np.fromiter(o.vel_l_hist, dtype=float))
            self.vel_r_curve.setData(t_arr, np.fromiter(o.vel_r_hist, dtype=float))
            self.vel_lin_curve.setData(t_arr, np.fromiter(o.vel_lin_hist, dtype=float))

            self.dist_l_curve.setData(t_arr, np.fromiter(o.dist_l_hist, dtype=float))
            self.dist_r_curve.setData(t_arr, np.fromiter(o.dist_r_hist, dtype=float))

    def _draw_robot_pose(self, x: float, y: float, theta: float) -> None:
        # Scale triangle gently with current view span so it always stays readable
        vr = self.path_plot.viewRange()
        span = max(10.0, min(vr[0][1] - vr[0][0], vr[1][1] - vr[1][0]))
        size = span * 0.045

        cos_t = math.cos(theta)
        sin_t = math.sin(theta)

        # Oriented isosceles triangle (nose forward, two rear corners)
        local_pts = [
            (size * 1.2, 0.0),
            (-size * 0.8, size * 0.65),
            (-size * 0.8, -size * 0.65),
            (size * 1.2, 0.0),
        ]
        xs = [x + px * cos_t - py * sin_t for px, py in local_pts]
        ys = [y + px * sin_t + py * cos_t for px, py in local_pts]
        self.robot_body.setData(xs, ys)

        # Heading pointer extending from the nose
        tip_x = x + size * 2.1 * cos_t
        tip_y = y + size * 2.1 * sin_t
        self.robot_heading_line.setData([x, tip_x], [y, tip_y])

    def _draw_path_chevrons(self, arrows: list[tuple[float, float, float]]) -> None:
        if not arrows:
            self.path_dir_chevrons.setData([], [])
            return

        vr = self.path_plot.viewRange()
        span = max(10.0, min(vr[0][1] - vr[0][0], vr[1][1] - vr[1][0]))
        arm = span * 0.02

        xs: list[float] = []
        ys: list[float] = []
        for ax, ay, angle in arrows:
            back_l = angle + math.radians(145)
            back_r = angle - math.radians(145)
            xs.extend([ax + arm * math.cos(back_l), ax, ax + arm * math.cos(back_r), math.nan])
            ys.extend([ay + arm * math.sin(back_l), ay, ay + arm * math.sin(back_r), math.nan])
        self.path_dir_chevrons.setData(xs, ys)

    def closeEvent(self, event) -> None:  # type: ignore[override]
        if self.serial_mgr.is_connected:
            self.serial_mgr.send("x")
            self.serial_mgr.disconnect_port()
        super().closeEvent(event)


def main() -> None:
    app = QApplication(sys.argv)
    win = MotorDashboard()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
