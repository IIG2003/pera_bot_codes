"""Synthetic live robot simulator for testing the UI without hardware connected."""

from __future__ import annotations

import math
import time

from PySide6.QtCore import QBuffer, QIODevice, QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QImage, QPainter, QPen

from .state import CameraState, MM_PER_TICK, SERVO_SPECS, Stm32State, servo_deg_to_us


class DemoRobot:
    """Generates realistic camera JPEG frames, ToF, analog line bar, motors, gyro, and servos."""

    def __init__(self) -> None:
        self.t0 = time.monotonic()
        self.last_t = self.t0
        self.base_speed = 130
        self.pwm_l = 0
        self.pwm_r = 0
        self.target_l = 0
        self.target_r = 0
        self.mode = "x"
        self.last_cmd_t = self.t0
        self.enc_l = 0.0
        self.enc_r = 0.0
        self.x_mm = 0.0
        self.y_mm = 0.0
        self.heading_deg = 90.0
        self.heading_enc_deg = 90.0
        self.servo_deg = [62.0, 10.0, 34.0, 0.0]
        self.servo_tgt = [62.0, 10.0, 34.0, 0.0]
        self.servo_ov_us = [0, 0, 0, 0]
        self.ir_on = True
        self.flash = 0
        self.res_mode = 0
        self.oled_page = 0
        self.frame_seq = 0
        self.vis_rx = 0

    def drive_cmd(self, c: str) -> None:
        b = self.base_speed
        self.last_cmd_t = time.monotonic()
        self.mode = c
        if c == "w":
            self.target_l, self.target_r = b, b
        elif c == "s":
            self.target_l, self.target_r = -b, -b
        elif c == "a":
            self.target_l, self.target_r = max(0, b - 70), min(255, b + 60)
        elif c == "d":
            self.target_l, self.target_r = min(255, b + 60), max(0, b - 70)
        elif c == "q":
            self.target_l, self.target_r = -b, b
        elif c == "e":
            self.target_l, self.target_r = b, -b
        elif c == "L":
            self.target_l, self.target_r = b, 0
        elif c == "l":
            self.target_l, self.target_r = -b, 0
        elif c == "J":
            self.target_l, self.target_r = 0, b
        elif c == "j":
            self.target_l, self.target_r = 0, -b
        elif c == "r":
            self.enc_l = self.enc_r = 0.0
            self.x_mm = self.y_mm = 0.0
            self.heading_deg = self.heading_enc_deg = 90.0
        else:
            self.target_l = self.target_r = 0
            self.mode = "x"

    def set_raw(self, l: int, r: int) -> None:
        self.last_cmd_t = time.monotonic()
        self.target_l = max(-255, min(255, l))
        self.target_r = max(-255, min(255, r))
        self.mode = "x" if (l == 0 and r == 0) else "m"

    def set_servo(self, ch: int, deg: float) -> None:
        if 0 <= ch < 4:
            _, lo, hi, _, _, _ = SERVO_SPECS[ch]
            self.servo_tgt[ch] = max(lo, min(hi, deg))

    def set_servo_override_us(self, ch: int, us: int) -> None:
        if 0 <= ch < 4:
            self.servo_ov_us[ch] = 0 if us <= 0 else max(500, min(2500, us))

    def step(self) -> tuple[CameraState, Stm32State]:
        now = time.monotonic()
        dt = min(0.1, max(0.005, now - self.last_t))
        self.last_t = now
        elapsed = now - self.t0

        # 1 s failsafe matching real firmware
        if self.mode != "x" and (now - self.last_cmd_t) > 1.0:
            self.target_l = self.target_r = 0
            self.mode = "x"

        # Slew-limit PWM
        step_pwm = int(2000 * dt)
        for attr, tgt in (("pwm_l", self.target_l), ("pwm_r", self.target_r)):
            cur = getattr(self, attr)
            if cur < tgt:
                cur = min(tgt, cur + step_pwm)
            elif cur > tgt:
                cur = max(tgt, cur - step_pwm)
            setattr(self, attr, cur)

        # Kinematics (280 mm/s at 255 PWM, 89 mm track)
        vl = (self.pwm_l / 255.0) * 280.0
        vr = (self.pwm_r / 255.0) * 280.0
        self.enc_l += (vl * dt) / MM_PER_TICK
        self.enc_r += (vr * dt) / MM_PER_TICK
        v = 0.5 * (vl + vr)
        omega_rad = (vr - vl) / 89.0
        omega_deg = math.degrees(omega_rad)
        self.heading_deg = (self.heading_deg + omega_deg * dt) % 360.0
        self.heading_enc_deg = (self.heading_enc_deg + omega_deg * 0.98 * dt) % 360.0
        rad = math.radians(self.heading_deg)
        self.x_mm += v * math.cos(rad) * dt
        self.y_mm += v * math.sin(rad) * dt

        for i in range(4):
            diff = self.servo_tgt[i] - self.servo_deg[i]
            mx = 220.0 * dt
            if abs(diff) <= mx:
                self.servo_deg[i] = self.servo_tgt[i]
            else:
                self.servo_deg[i] += mx if diff > 0 else -mx

        # Synthetic 8x ToF distances
        tof_mm = [
            int(260 + 90 * math.sin(elapsed * 0.8)),
            int(195 + 40 * math.cos(elapsed * 0.7)),
            int(210 + 40 * math.sin(elapsed * 0.6)),
            int(140 + 25 * math.sin(elapsed * 0.9)),
            int(135 + 25 * math.cos(elapsed * 0.9)),
            int(118 + 18 * math.sin(elapsed * 1.1)),
            int(120 - 18 * math.sin(elapsed * 1.1)),
            int(340 + 60 * math.cos(elapsed * 0.5)),
        ]

        # Synthetic analog line bar (20 mm black line drifting softly across center)
        line_center = 3.5 + 1.4 * math.sin(elapsed * 0.9)
        ir_raw = []
        ir_norm = []
        num = den = 0.0
        for i in range(8):
            d = abs(i - line_center)
            bump = math.exp(-((d / 0.85) ** 2)) if self.ir_on else 0.0
            raw = int(1720 + 580 * bump)
            norm = int(max(0, min(1000, (raw - 1720) / 580 * 1000)))
            ir_raw.append(raw)
            ir_norm.append(norm)
            num += norm * (i * 1000 - 3500)
            den += norm
        ir_pos = int(num / den) if den > 50 else 0

        # Render synthetic camera frame JPEG
        self.frame_seq += 1
        self.vis_rx += 1
        w, h = ((160, 120), (240, 240), (320, 240))[self.res_mode]
        bx = int(420 + 180 * math.sin(elapsed * 0.7))
        by = 300
        bw, bh = 180, 220
        jpg = self._render_jpeg(w, h, elapsed, bx, by, bw, bh)

        cam = CameraState(
            connected=True,
            streaming=True,
            mode="demo",
            port="DEMO",
            status="DEMO MODE (no hardware connected)",
            fps=20.0,
            frame_seq=self.frame_seq,
            last_frame_ts=now,
            jpeg=jpg,
            width=w,
            height=h,
            res_mode=self.res_mode,
            flash_level=self.flash,
            stage="BLUE",
            msg="Demo CV Feed Active",
            avg_r=42,
            avg_g=88,
            avg_b=195,
            hue=215.0,
            sat=78.0,
            val=76.0,
            pct_blue=34.2,
            pct_green=4.1,
            pct_red=1.2,
            pct_yellow=0.5,
            obj_found=True,
            bx=bx,
            by=by,
            bw=bw,
            bh=bh,
            obj_dx=int((bx + bw / 2 - 500) * 0.2),
            obj_dist_cm=24,
            far_f=True,
            mid_f=True,
            near_f=True,
            far_x=int(500 + 80 * math.sin(elapsed * 0.9)),
            mid_x=int(500 + 50 * math.sin(elapsed * 0.9)),
            near_x=int(500 + 25 * math.sin(elapsed * 0.9)),
            line_err=int(40 * math.sin(elapsed * 0.9)),
            line_angle=int(12 * math.cos(elapsed * 0.9)),
            path_state="STRAIGHT",
            cam_up_s=int(elapsed),
            cam_rst="POWERON",
            cam_heap=118_000,
            cam_psram=3_900_000,
            cam_cv_us=1420,
            cam_jpg_us=4800,
            cam_rssi=-54,
            cam_paired=True,
            cam_out="DEMO",
            dongle_valid=True,
            dongle_paired=True,
            dongle_rssi=-54,
            dongle_fok=self.frame_seq,
        )

        stm = Stm32State(
            stlink_connected=True,
            stlink_status="DEMO MODE (20 Hz)",
            stlink_hz=20.0,
            stlink_has_raw_motor=True,
            last_telem_ts=now,
            source="DEMO",
            tof_live=True,
            tof_online=0xFF,
            tof_present=0xFF,
            tof_mm=tof_mm,
            tof_status=[11] * 8,
            tof_fails=[0] * 8,
            ir_live=True,
            ir_on=self.ir_on,
            ir_raw=ir_raw,
            ir_norm=ir_norm,
            ir_pos=ir_pos,
            ir_has_raw=True,
            mot_live=True,
            enc_l=int(self.enc_l),
            enc_r=int(self.enc_r),
            pwm_l=self.pwm_l,
            pwm_r=self.pwm_r,
            mot_base=self.base_speed,
            mot_mode=self.mode,
            vel_l_mms=vl,
            vel_r_mms=vr,
            pose_live=True,
            pose_x_mm=int(self.x_mm),
            pose_y_mm=int(self.y_mm),
            heading_deg=self.heading_deg,
            heading_enc_deg=self.heading_enc_deg,
            gyro_dps=omega_deg,
            gyro_ok=True,
            servo_live=True,
            servo_deg=[int(round(x)) for x in self.servo_deg],
            servo_us=[self.servo_ov_us[i] if self.servo_ov_us[i] > 0 else servo_deg_to_us(i, self.servo_deg[i]) for i in range(4)],
            servo_has_us=True,
            servo_on_mask=0x0F,
            servo_has_on_mask=True,
            vision_rx_count=self.vis_rx,
            vision_obj=4,
            vision_path=0,
            vision_floor=2,
            vision_gap_deg=int(8 * math.sin(elapsed)),
            vision_gap_cm=65,
            vision_obj_dx=cam.obj_dx,
            vision_line_err=cam.line_err,
            sd_live=True,
            sd_state=1,
            sd_file=12,
            sd_bytes=int(elapsed * 420),
            sd_errors=0,
            sd_dropped=0,
            sd_max_write_us=680,
            loop_hz=245,
            loop_max_us=4100,
            oled_page=self.oled_page,
            oled_on=True,
            oled_menu=False,
            joy_keys=0,
            rgb_led=0b110,  # Green + Blue (camera link up)
            reset_cause=0,
        )
        return cam, stm

    def _render_jpeg(self, w: int, h: int, t: float, bx: int, by: int, bw: int, bh: int) -> bytes:
        img = QImage(w, h, QImage.Format.Format_RGB32)
        p = QPainter(img)
        p.fillRect(0, 0, w, h, QColor("#18202c"))
        # Arena floor + white maze walls
        p.fillRect(0, int(h * 0.42), w, int(h * 0.58), QColor("#d9dde4"))
        p.fillRect(0, 0, int(w * 0.14), h, QColor("#eceff4"))
        p.fillRect(int(w * 0.86), 0, int(w * 0.14), h, QColor("#eceff4"))
        # Black line
        lx_top = w * (0.5 + 0.08 * math.sin(t * 0.9))
        lx_bot = w * (0.5 + 0.025 * math.sin(t * 0.9))
        p.setPen(QPen(QColor("#111418"), max(3, w // 22)))
        p.drawLine(QPointF(lx_top, h * 0.45), QPointF(lx_bot, h))
        # Blue cylinder piece
        rx = bx / 1000.0 * w
        ry = by / 1000.0 * h
        rw = bw / 1000.0 * w
        rh = bh / 1000.0 * h
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#2563eb"))
        p.drawRoundedRect(QRectF(rx, ry, rw, rh), 5, 5)
        p.setBrush(QColor("#60a5fa"))
        p.drawEllipse(QRectF(rx, ry - rh * 0.1, rw, rh * 0.22))
        p.end()

        buf = QBuffer()
        buf.open(QIODevice.OpenModeFlag.WriteOnly)
        img.save(buf, "JPG", 75)
        return bytes(buf.data())
