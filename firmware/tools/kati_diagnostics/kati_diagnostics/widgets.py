"""Custom Qt6 QPainter visualization widgets for KATI Diagnostics."""

from __future__ import annotations

from collections import deque
import math

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QBrush, QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QSizePolicy, QWidget

from .state import CameraState, JOY_BITS, Stm32State, TOF_DEG, TOF_NAMES


def tof_color(mm: int, online: bool) -> QColor:
    if not online:
        return QColor("#475569")
    if mm >= 2000:
        return QColor("#38bdf8")
    if mm <= 80:
        return QColor("#ef4444")
    if mm <= 200:
        return QColor("#f59e0b")
    return QColor("#22c55e")


class CameraViewWidget(QWidget):
    """Live ESP32-CAM JPEG feed with CV bounding-box & 3-row maze path overlays."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(320, 240)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._cam = CameraState()
        self._image: QImage | None = None
        self._last_seq = -1
        self.show_overlays = True

    def update_camera(self, cam: CameraState) -> None:
        self._cam = cam
        if cam.frame_seq != self._last_seq and cam.jpeg:
            img = QImage()
            if img.loadFromData(cam.jpeg, "JPG"):
                self._image = img
                self._last_seq = cam.frame_seq
        self.update()

    def current_jpeg(self) -> bytes:
        return self._cam.jpeg

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = self.rect()
        p.fillRect(r, QColor("#090d16"))

        if self._image is None or self._image.isNull():
            p.setPen(QColor("#64748b"))
            p.setFont(QFont("Sans", 11))
            msg = self._cam.status or "No camera feed — connect ESP-NOW Dongle or ESP32-CAM USB (or toggle Demo)"
            p.drawText(r.adjusted(16, 16, -16, -16), Qt.AlignmentFlag.AlignCenter | Qt.TextFlag.TextWordWrap, msg)
            p.end()
            return

        # Aspect-fit video frame
        iw, ih = self._image.width(), self._image.height()
        scale = min(r.width() / max(1, iw), r.height() / max(1, ih))
        dw, dh = iw * scale, ih * scale
        ox = (r.width() - dw) * 0.5
        oy = (r.height() - dh) * 0.5
        dst = QRectF(ox, oy, dw, dh)
        p.drawImage(dst, self._image)

        if self.show_overlays:
            c = self._cam
            # Center crosshair
            cx = ox + dw * 0.5
            p.setPen(QPen(QColor(255, 255, 255, 55), 1, Qt.PenStyle.DashLine))
            p.drawLine(QPointF(cx, oy), QPointF(cx, oy + dh))

            # 3-row look-ahead path dots (50%, 68%, 85% rows matching vision_cv.cpp)
            pts: list[QPointF] = []
            for found, xnorm, yfrac in ((c.far_f, c.far_x, 0.50), (c.mid_f, c.mid_x, 0.68), (c.near_f, c.near_x, 0.85)):
                if found:
                    pt = QPointF(ox + (xnorm / 1000.0) * dw, oy + yfrac * dh)
                    pts.append(pt)
            if len(pts) >= 2:
                p.setPen(QPen(QColor("#38bdf8"), 2.5))
                for i in range(len(pts) - 1):
                    p.drawLine(pts[i], pts[i + 1])
            for pt in pts:
                p.setPen(QPen(QColor("#0ea5e9"), 2))
                p.setBrush(QColor("#e0f2fe"))
                p.drawEllipse(pt, 4.5, 4.5)

            # Detected color object bounding box (normalized 0..1000)
            if c.obj_found and c.bw > 0 and c.bh > 0:
                stage_col = {
                    "RED": QColor("#ef4444"),
                    "GREEN": QColor("#22c55e"),
                    "YELLOW": QColor("#eab308"),
                    "BLUE": QColor("#3b82f6"),
                }.get(c.stage.upper(), QColor("#f97316"))
                box = QRectF(
                    ox + (c.bx / 1000.0) * dw,
                    oy + (c.by / 1000.0) * dh,
                    (c.bw / 1000.0) * dw,
                    (c.bh / 1000.0) * dh,
                )
                p.setPen(QPen(stage_col, 2.5))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawRoundedRect(box, 4, 4)
                lbl = f"{c.stage}  dx:{c.obj_dx:+d}  {c.obj_dist_cm}cm"
                p.setFont(QFont("Monospace", 9, QFont.Weight.Bold))
                fm = p.fontMetrics()
                tw = fm.horizontalAdvance(lbl) + 10
                th = fm.height() + 4
                tag_rect = QRectF(box.left(), max(oy, box.top() - th - 2), tw, th)
                p.fillRect(tag_rect, stage_col)
                p.setPen(QColor("#ffffff"))
                p.drawText(tag_rect, Qt.AlignmentFlag.AlignCenter, lbl)

            # Top-left HUD pill (FPS, resolution, path state)
            hud = f"{c.width}x{c.height} · {c.fps:.1f} FPS · {c.path_state} · lerr:{c.line_err:+d}"
            p.setFont(QFont("Monospace", 9, QFont.Weight.Bold))
            fm = p.fontMetrics()
            hw = fm.horizontalAdvance(hud) + 14
            hh = fm.height() + 6
            p.fillRect(QRectF(ox + 6, oy + 6, hw, hh), QColor(9, 13, 22, 185))
            p.setPen(QColor("#e2e8f0"))
            p.drawText(QRectF(ox + 6, oy + 6, hw, hh), Qt.AlignmentFlag.AlignCenter, hud)

        p.end()


class TofRadarWidget(QWidget):
    """Polar 8x VL53L0X laser ring visualization around KATI."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(250, 250)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._stm = Stm32State()

    def update_state(self, stm: Stm32State) -> None:
        self._stm = stm
        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = self.rect()
        p.fillRect(r, QColor("#0f172a"))

        cx, cy = r.width() * 0.5, r.height() * 0.5
        max_r = min(r.width(), r.height()) * 0.42
        max_mm = 600.0
        scale = (max_r - 20.0) / max_mm

        # Concentric distance rings
        p.setFont(QFont("Monospace", 8))
        for ring_mm in (100, 300, 600):
            rr = 18.0 + ring_mm * scale
            p.setPen(QPen(QColor("#1e293b"), 1, Qt.PenStyle.DashLine))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(QPointF(cx, cy), rr, rr)
            p.setPen(QColor("#475569"))
            p.drawText(QPointF(cx + 4, cy - rr + 11), f"{ring_mm}")

        # Robot body silhouette
        body = QRectF(cx - 13, cy - 17, 26, 34)
        p.setPen(QPen(QColor("#94a3b8"), 1.5))
        p.setBrush(QColor("#1e293b"))
        p.drawRoundedRect(body, 4, 4)
        # Front arrow
        tri = QPolygonF([QPointF(cx, cy - 13), QPointF(cx - 5, cy - 4), QPointF(cx + 5, cy - 4)])
        p.setBrush(QColor("#38bdf8"))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawPolygon(tri)

        # 8 ToF rays
        p.setFont(QFont("Monospace", 8, QFont.Weight.Bold))
        for i in range(8):
            online = bool((self._stm.tof_online >> i) & 1)
            mm_raw = self._stm.tof_mm[i]
            ang = math.radians(TOF_DEG[i])
            dx = -math.sin(ang)
            dy = -math.cos(ang)
            mm_clamped = min(max_mm, float(mm_raw)) if (online and mm_raw < 8000) else max_mm
            p0 = QPointF(cx + dx * 18.0, cy + dy * 18.0)
            p1 = QPointF(cx + dx * (18.0 + mm_clamped * scale), cy + dy * (18.0 + mm_clamped * scale))
            col = tof_color(mm_raw, online)
            p.setPen(QPen(col, 3.0 if online else 1.2, Qt.PenStyle.SolidLine if online else Qt.PenStyle.DotLine))
            p.drawLine(p0, p1)
            if online and mm_raw < 2000:
                p.setBrush(col)
                p.setPen(Qt.PenStyle.NoPen)
                p.drawEllipse(p1, 3.5, 3.5)

            lp = QPointF(cx + dx * (max_r + 12.0), cy + dy * (max_r + 12.0))
            txt = f"{TOF_NAMES[i]} OFF" if not online else (f"{TOF_NAMES[i]} --" if mm_raw >= 2000 else f"{TOF_NAMES[i]} {mm_raw}")
            tr = QRectF(lp.x() - 36, lp.y() - 9, 72, 18)
            p.setPen(col)
            p.drawText(tr, Qt.AlignmentFlag.AlignCenter, txt)

        p.end()


class LineBarWidget(QWidget):
    """8-channel analog line bar display (raw 0..2500, volts 0..3.3V, norm 0..1000, line center)."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(170)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self._stm = Stm32State()

    def update_state(self, stm: Stm32State) -> None:
        self._stm = stm
        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = self.rect()
        p.fillRect(r, QColor("#0f172a"))

        margin_x = 12.0
        top_y = 22.0
        bot_y = r.height() - 40.0
        bar_area_h = max(20.0, bot_y - top_y)
        col_w = (r.width() - 2 * margin_x) / 8.0

        p.setFont(QFont("Monospace", 8))
        for i in range(8):
            x0 = margin_x + i * col_w + 6.0
            bw = max(12.0, col_w - 12.0)
            norm = max(0, min(1000, self._stm.ir_norm[i]))
            raw = max(0, min(2500, self._stm.ir_raw[i]))

            frac = (raw / 2500.0) if self._stm.ir_has_raw else (norm / 1000.0)
            fill_h = bar_area_h * frac

            # Background track
            track = QRectF(x0, top_y, bw, bar_area_h)
            p.setPen(QPen(QColor("#334155"), 1))
            p.setBrush(QColor("#1e293b"))
            p.drawRoundedRect(track, 4, 4)

            # Active bar: darker = higher reading (black line highlighted cyan/amber)
            if norm >= 600:
                col = QColor("#38bdf8")
            elif norm >= 250:
                col = QColor("#818cf8")
            else:
                col = QColor("#64748b")
            bar = QRectF(x0 + 1, bot_y - fill_h, bw - 2, fill_h)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(col)
            p.drawRoundedRect(bar, 3, 3)

            # Top numeric label (raw or norm)
            top_txt = f"{raw}" if self._stm.ir_has_raw else f"n{norm}"
            p.setPen(QColor("#e2e8f0"))
            p.drawText(QRectF(x0 - 4, 3, bw + 8, 16), Qt.AlignmentFlag.AlignCenter, top_txt)

            # Bottom labels: D# + voltage (if raw) + norm
            if self._stm.ir_has_raw:
                volts = raw / 2500.0 * 3.3
                p.setPen(QColor("#cbd5e1"))
                p.drawText(QRectF(x0 - 6, bot_y + 3, bw + 12, 16), Qt.AlignmentFlag.AlignCenter, f"D{i+1} {volts:.2f}V")
                p.setPen(QColor("#94a3b8"))
                p.drawText(QRectF(x0 - 4, bot_y + 19, bw + 8, 15), Qt.AlignmentFlag.AlignCenter, f"n:{norm}")
            else:
                p.setPen(QColor("#cbd5e1"))
                p.drawText(QRectF(x0 - 4, bot_y + 4, bw + 8, 16), Qt.AlignmentFlag.AlignCenter, f"D{i+1}")
                p.setPen(QColor("#94a3b8"))
                p.drawText(QRectF(x0 - 4, bot_y + 20, bw + 8, 15), Qt.AlignmentFlag.AlignCenter, f"{norm}")

        # Weighted line-center marker along the top of the bars
        pos_norm = max(-1.0, min(1.0, self._stm.ir_pos / 3500.0))
        px = margin_x + (r.width() - 2 * margin_x) * (0.5 + 0.44 * pos_norm)
        p.setPen(QPen(QColor("#f59e0b"), 2))
        p.setBrush(QColor("#f59e0b"))
        tri = QPolygonF([QPointF(px, top_y + 6), QPointF(px - 5, top_y - 3), QPointF(px + 5, top_y - 3)])
        p.drawPolygon(tri)

        p.end()


class CompassOdomWidget(QWidget):
    """Combined 2D Odometry trajectory map + Gyro vs Encoder heading compass."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(320, 260)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._stm = Stm32State()
        self._trail: deque[tuple[float, float]] = deque(maxlen=1200)

    def clear_trail(self) -> None:
        self._trail.clear()
        self.update()

    def update_state(self, stm: Stm32State) -> None:
        self._stm = stm
        if stm.pose_live:
            pt = (float(stm.pose_x_mm), float(stm.pose_y_mm))
            if not self._trail or math.hypot(pt[0] - self._trail[-1][0], pt[1] - self._trail[-1][1]) >= 2.0:
                self._trail.append(pt)
        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = self.rect()
        p.fillRect(r, QColor("#0f172a"))

        # Split: left 62% = 2D path map, right 38% = compass dial
        map_w = int(r.width() * 0.62)
        map_rect = QRectF(8, 8, map_w - 12, r.height() - 16)
        cmp_rect = QRectF(map_w + 4, 8, r.width() - map_w - 12, r.height() - 16)

        # ---- 2D Odometry Path
        p.setPen(QPen(QColor("#1e293b"), 1))
        p.setBrush(QColor("#090d16"))
        p.drawRoundedRect(map_rect, 6, 6)

        mx, my = map_rect.center().x(), map_rect.center().y()
        max_abs = 250.0
        for tx, ty in self._trail:
            max_abs = max(max_abs, abs(tx) + 60.0, abs(ty) + 60.0)
        scale = (min(map_rect.width(), map_rect.height()) * 0.44) / max_abs

        # Grid axes
        p.setPen(QPen(QColor("#1e293b"), 1, Qt.PenStyle.DashLine))
        p.drawLine(QPointF(map_rect.left(), my), QPointF(map_rect.right(), my))
        p.drawLine(QPointF(mx, map_rect.top()), QPointF(mx, map_rect.bottom()))

        # Path polyline
        if len(self._trail) >= 2:
            p.setPen(QPen(QColor("#22c55e"), 2.0))
            pts = [QPointF(mx + x * scale, my - y * scale) for x, y in self._trail]
            for i in range(len(pts) - 1):
                p.drawLine(pts[i], pts[i + 1])

        # Current robot pose arrow
        rx = mx + self._stm.pose_x_mm * scale
        ry = my - self._stm.pose_y_mm * scale
        hr = math.radians(self._stm.heading_deg)
        tip = QPointF(rx + math.cos(hr) * 14, ry - math.sin(hr) * 14)
        p.setPen(QPen(QColor("#38bdf8"), 2.5))
        p.drawLine(QPointF(rx, ry), tip)
        p.setBrush(QColor("#38bdf8"))
        p.drawEllipse(QPointF(rx, ry), 4.5, 4.5)

        p.setFont(QFont("Monospace", 8))
        p.setPen(QColor("#94a3b8"))
        p.drawText(
            map_rect.adjusted(8, 6, -8, -6),
            Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignLeft,
            f"ODOM PATH  X:{self._stm.pose_x_mm:+d}mm  Y:{self._stm.pose_y_mm:+d}mm",
        )

        # ---- Heading Compass
        p.setPen(QPen(QColor("#1e293b"), 1))
        p.setBrush(QColor("#090d16"))
        p.drawRoundedRect(cmp_rect, 6, 6)

        cc = cmp_rect.center()
        rad = min(cmp_rect.width(), cmp_rect.height()) * 0.36
        p.setPen(QPen(QColor("#334155"), 1.5))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(cc, rad, rad)

        # Encoder-only heading (purple)
        er = math.radians(self._stm.heading_enc_deg)
        p.setPen(QPen(QColor("#a855f7"), 2.0, Qt.PenStyle.DashLine))
        p.drawLine(cc, QPointF(cc.x() + math.cos(er) * rad * 0.85, cc.y() - math.sin(er) * rad * 0.85))

        # Gyro fused heading (green if gyro_ok else amber)
        gcol = QColor("#22c55e") if self._stm.gyro_ok else QColor("#f59e0b")
        p.setPen(QPen(gcol, 3.0))
        p.drawLine(cc, QPointF(cc.x() + math.cos(hr) * rad * 0.92, cc.y() - math.sin(hr) * rad * 0.92))
        p.setBrush(gcol)
        p.drawEllipse(cc, 4.0, 4.0)

        p.setPen(QColor("#e2e8f0"))
        p.drawText(
            cmp_rect.adjusted(6, 6, -6, -6),
            Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignHCenter,
            f"HEADING {self._stm.heading_deg:.1f}°",
        )
        p.setPen(QColor("#94a3b8"))
        p.drawText(
            cmp_rect.adjusted(6, 6, -6, -6),
            Qt.AlignmentFlag.AlignBottom | Qt.AlignmentFlag.AlignHCenter,
            f"Gyro {self._stm.gyro_dps:+.1f}°/s · Enc {self._stm.heading_enc_deg:.1f}°",
        )
        p.end()


class JoystickWidget(QWidget):
    """Live 7-key MD1073 cockpit joystick indicator."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(210, 110)
        self._mask = 0

    def set_keys(self, mask: int) -> None:
        if mask != self._mask:
            self._mask = mask
            self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = self.rect()
        p.fillRect(r, QColor("#0f172a"))

        coords = {
            0: (48, 22),   # UP
            1: (48, 84),   # DWN
            2: (16, 53),   # LFT
            3: (80, 53),   # RHT
            4: (48, 53),   # MID
            5: (146, 36),  # SET
            6: (146, 72),  # RST
        }
        p.setFont(QFont("Monospace", 8, QFont.Weight.Bold))
        for bit, (x, y) in coords.items():
            pressed = bool((self._mask >> bit) & 1)
            rect = QRectF(x, y - 12, 30 if bit < 5 else 46, 24)
            p.setPen(QPen(QColor("#38bdf8" if pressed else "#334155"), 1.5))
            p.setBrush(QBrush(QColor("#0284c7" if pressed else "#1e293b")))
            p.drawRoundedRect(rect, 5, 5)
            p.setPen(QColor("#ffffff" if pressed else "#94a3b8"))
            p.drawText(rect, Qt.AlignmentFlag.AlignCenter, JOY_BITS[bit])
        p.end()
