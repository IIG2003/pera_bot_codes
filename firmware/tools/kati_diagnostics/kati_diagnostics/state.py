"""Unified state container for every KATI hardware subsystem."""

from __future__ import annotations

from dataclasses import dataclass, field
import time


TOF_NAMES = ("F", "FL45", "FR45", "FL70", "FR70", "L", "R", "B")
TOF_DEG = (0.0, 45.0, -45.0, 70.0, -70.0, 90.0, -90.0, 180.0)  # + = left (CCW)
RESET_NAMES = ("POWERON", "NRST", "SW", "IWDG", "BROWNOUT", "OTHER")
FLOOR_NAMES = ("UNK", "BLACK", "WHITE", "RED", "BLUE", "GREEN")
OBJ_NAMES = ("NONE", "RED", "GREEN", "YELLOW", "BLUE")
PATH_NAMES = (
    "STRAIGHT",
    "CURVE_L",
    "CURVE_R",
    "LEFT_TURN",
    "RIGHT_TURN",
    "T_JUNC",
    "CROSS",
    "DEAD_END",
)
SD_NAMES = ("NO CARD", "LOGGING", "ERROR", "PAUSED")
OLED_PAGES = ("SYSTEM", "LINE", "TOF", "DRIVE", "VISION")
JOY_BITS = ("UP", "DWN", "LFT", "RHT", "MID", "SET", "RST")

# Exact Design 4 servo limits & pulse calibration from servo.cppm
SERVO_SPECS = (
    ("Lift (PB4 · MG90S)", -48, 62, 919, 2081, 7),
    ("Grip (PB5 · MG90S)", 10, 60, 1060, 1940, 35),
    ("Cam Tilt (PB3 · SG90)", 0, 75, 1104, 1896, 38),
    ("Cam Pan (PA15 · SG90)", -90, 90, 550, 2450, 0),
)

# Design 4 drive geometry from robot_geometry.hpp / motor.cppm
WHEEL_DIAMETER_MM = 43.8
TICKS_PER_REV = 1400.0
MM_PER_TICK = (3.141592653589793 * WHEEL_DIAMETER_MM) / TICKS_PER_REV


def servo_deg_to_us(ch: int, deg: float) -> int:
    _, dmin, dmax, umin, umax, _ = SERVO_SPECS[ch]
    d = max(dmin, min(dmax, deg))
    u = (d - dmin) / (dmax - dmin) if dmax > dmin else 0.5
    return int(round(umin + u * (umax - umin)))


@dataclass
class CameraState:
    connected: bool = False
    streaming: bool = False
    mode: str = "espnow"  # "espnow" | "usb"
    port: str = ""
    status: str = "Disconnected"
    fps: float = 0.0
    frame_seq: int = 0
    last_frame_ts: float = 0.0
    jpeg: bytes = b""
    width: int = 0
    height: int = 0
    res_mode: int = 0  # 0=160x120, 1=240x240, 2=320x240
    flash_level: int = 0  # 0=OFF, 1=LOW, 2=FULL
    stage: str = "WAITING"
    msg: str = ""
    avg_r: int = 0
    avg_g: int = 0
    avg_b: int = 0
    hue: float = 0.0
    sat: float = 0.0
    val: float = 0.0
    pct_red: float = 0.0
    pct_yellow: float = 0.0
    pct_green: float = 0.0
    pct_blue: float = 0.0
    obj_found: bool = False
    bx: int = 0
    by: int = 0
    bw: int = 0
    bh: int = 0
    obj_dx: int = 0
    obj_dist_cm: int = 0
    far_f: bool = False
    mid_f: bool = False
    near_f: bool = False
    far_x: int = 0
    mid_x: int = 0
    near_x: int = 0
    line_err: int = 0
    line_angle: int = 0
    path_state: str = "STRAIGHT"
    # ESP32-CAM & Dongle RF diagnostics
    cam_up_s: int = 0
    cam_rst: str = ""
    cam_heap: int = 0
    cam_psram: int = 0
    cam_cv_us: int = 0
    cam_jpg_us: int = 0
    cam_brownouts: int = 0
    cam_rssi: int = 0
    cam_paired: bool = False
    cam_out: str = ""
    dongle_valid: bool = False
    dongle_paired: bool = False
    dongle_rssi: int = 0
    dongle_fok: int = 0
    dongle_finc: int = 0
    dongle_cmd_ok: int = 0
    dongle_cmd_fail: int = 0
    bytes_rx: int = 0
    bad_headers: int = 0


@dataclass
class Stm32State:
    stlink_connected: bool = False
    stlink_status: str = "Not connected"
    stlink_hz: float = 0.0
    stlink_has_raw_motor: bool = False
    serial_telem_live: bool = False
    last_telem_ts: float = 0.0
    source: str = "NONE"  # "ST-LINK" | "ESP-NOW/USB" | "DEMO" | "NONE"

    # 8x VL53L0X ToF
    tof_live: bool = False
    tof_online: int = 0
    tof_present: int = 0
    tof_mm: list[int] = field(default_factory=lambda: [0xFFFF] * 8)
    tof_status: list[int] = field(default_factory=lambda: [0] * 8)
    tof_fails: list[int] = field(default_factory=lambda: [0] * 8)

    # 8-ch Analog Line Bar
    ir_live: bool = False
    ir_on: bool = True
    ir_raw: list[int] = field(default_factory=lambda: [0] * 8)
    ir_norm: list[int] = field(default_factory=lambda: [0] * 8)
    ir_pos: int = 0
    ir_has_raw: bool = False  # True over ST-Link/Demo; serial @T sends norm only

    # Motors & Encoders
    mot_live: bool = False
    enc_l: int = 0
    enc_r: int = 0
    pwm_l: int = 0
    pwm_r: int = 0
    mot_base: int = 160
    mot_mode: str = "x"
    vel_l_mms: float = 0.0
    vel_r_mms: float = 0.0

    # Gyro & Odometry
    pose_live: bool = False
    pose_x_mm: int = 0
    pose_y_mm: int = 0
    heading_deg: float = 90.0
    heading_enc_deg: float = 90.0
    gyro_dps: float = 0.0
    gyro_ok: bool = False

    # 4x Servos
    servo_live: bool = False
    servo_deg: list[int] = field(default_factory=lambda: [62, 10, 34, 0])
    servo_us: list[int] = field(default_factory=lambda: [0, 0, 0, 0])
    servo_has_us: bool = False
    servo_on_mask: int = 0  # bit i = servo i powered (idle servos auto-off after 10 s)
    servo_has_on_mask: bool = False

    # STM32-side ESP32-CAM UART link
    vision_rx_count: int = 0
    vision_obj: int = 0
    vision_path: int = 0
    vision_floor: int = 0
    vision_gap_deg: int = 0
    vision_gap_cm: int = 0
    vision_obj_dx: int = 0
    vision_line_err: int = 0

    # Cockpit & System Health
    sd_live: bool = False
    sd_state: int = 0
    sd_file: int = 0
    sd_bytes: int = 0
    sd_errors: int = 0
    sd_dropped: int = 0
    sd_max_write_us: int = 0
    loop_hz: int = 0
    loop_max_us: int = 0
    oled_page: int = 0
    oled_on: bool = False
    oled_menu: bool = False
    joy_keys: int = 0
    rgb_led: int = 0
    reset_cause: int = 0

    def is_fresh(self, max_age_s: float = 2.0) -> bool:
        return self.last_telem_ts > 0 and (time.monotonic() - self.last_telem_ts) < max_age_s
