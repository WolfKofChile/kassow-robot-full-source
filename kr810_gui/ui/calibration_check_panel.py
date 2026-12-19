"""Cards "Kiểm tra hiệu chuẩn" and "So sánh & lịch sử" of the camera tab (spec 2026-12-16 §5.4/§5.5).

Display and confirmation only: every check, photo comparison and history read is done by the application.
The checks never write a calibration.
"""

import math
from pathlib import Path

from PySide6.QtCore import QSize, Qt
from PySide6.QtGui import QColor, QImage, QPainter, QPen, QPixmap
from PySide6.QtWidgets import (
    QDialog,
    QSizePolicy,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ..settings.camera_pick import (
    BACKGROUND_MAX_SHIFT_MM,
    BACKGROUND_MIN_MATCH,
    CHECK_REPEATS,
    CHECK_SCALE_MOVE_MM,
    CHECK_SCALE_PASS_MM,
)
from .theme import button, card, chip, label, set_state, show_text

STRIP_WIDTH = 340
BAND_COLOR = "#facc15"
OUTSIDE_DIM = QColor(0, 0, 0, 120)
KINDS = (("on_site", "Tại chỗ"), ("scale", "Tỉ lệ"), ("repeat", "Lặp lại"))
HISTORY_COLUMNS = ("Lúc", "Pixel", "px/mm", "KC", "Nền")


def strip_overlay(calibration_photo, now_photo, rows, width=STRIP_WIDTH):
    """The fixed-background strip: calibration photo in red, the photo now in cyan (grey where they agree)."""
    a = QImage(str(calibration_photo))
    b = QImage(str(now_photo)) if now_photo else QImage()
    if a.isNull():
        return None
    top, bottom = int(rows[0]), int(rows[1])
    out = QImage(a.width(), bottom - top, QImage.Format_RGB32)
    out.fill(QColor(0, 0, 0))
    p = QPainter(out)
    p.setCompositionMode(QPainter.CompositionMode_Plus)
    p.drawImage(0, 0, _tinted(a.copy(0, top, a.width(), bottom - top), QColor(255, 0, 0)))
    if not b.isNull():
        p.drawImage(0, 0, _tinted(b.copy(0, top, b.width(), bottom - top), QColor(0, 255, 255)))
    p.end()
    return out.scaledToWidth(width, Qt.SmoothTransformation)


def compare_image(calibration_photo, now_photo, rows, width=None):
    """The whole frame: calibration photo in red, the photo now in cyan (grey where they agree), outside the
    fixed-background band darkened and the band boxed. ``width`` None = the photo's own width; None if unreadable."""
    a = QImage(str(calibration_photo))
    if a.isNull():
        return None
    full = strip_overlay(calibration_photo, now_photo, [0, a.height()], width=width or a.width())
    scale = full.height() / a.height()
    top, bottom = round(int(rows[0]) * scale), round(int(rows[1]) * scale)
    p = QPainter(full)
    p.fillRect(0, 0, full.width(), top, OUTSIDE_DIM)
    p.fillRect(0, bottom, full.width(), full.height() - bottom, OUTSIDE_DIM)
    p.setPen(QPen(QColor(BAND_COLOR), 2))
    p.drawRect(1, top + 1, full.width() - 3, max(2, bottom - top - 3))
    p.end()
    return full


class FittedImage(QLabel):
    """A picture that takes the label's whole width and the height that goes with it (never clipped)."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._make, self._aspect, self._width = None, 0.0, 0
        self.setAlignment(Qt.AlignCenter)
        policy = QSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        policy.setHeightForWidth(True)
        self.setSizePolicy(policy)

    def set_source(self, make, aspect):
        """``make(width) -> QImage``; ``aspect`` = height / width."""
        self._make, self._aspect, self._width = make, float(aspect), 0
        self._fit()
        self.updateGeometry()

    def clear(self):
        self._make, self._aspect, self._width = None, 0.0, 0
        self.setMinimumHeight(0)
        super().clear()
        self.updateGeometry()

    def hasHeightForWidth(self):
        return self._make is not None

    def heightForWidth(self, width):
        return round(width * self._aspect) if self._make is not None else super().heightForWidth(width)

    def sizeHint(self):
        if self._make is None:
            return super().sizeHint()
        width = max(self.width(), 100)
        return QSize(width, self.heightForWidth(width))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._fit()

    def _fit(self):
        width = self.width()
        if self._make is None or width <= 0 or width == self._width:
            return
        image = self._make(width)
        if image is None:
            return
        self._width = width
        self.setPixmap(QPixmap.fromImage(image))
        self.setMinimumHeight(image.height())


def _tinted(image, color):
    """Grey levels of ``image`` in ``color`` only."""
    grey = image.convertToFormat(QImage.Format_Grayscale8).convertToFormat(QImage.Format_RGB32)
    out = QImage(grey.size(), QImage.Format_RGB32)
    out.fill(color)
    p = QPainter(out)
    p.setCompositionMode(QPainter.CompositionMode_Multiply)
    p.drawImage(0, 0, grey)
    p.end()
    return out


def method_text(row, target):
    """The live formula of the current calibration, with its numbers."""
    if not row:
        return "Chưa có hiệu chuẩn."
    part = "khuôn" if target == "mold" else "vật"
    ref = row.get("reference_pixel") or [0, 0]
    A = row.get("px_per_mm") or [[0, 0], [0, 0]]
    M = row.get("mm_per_px") or [[0, 0], [0, 0]]
    N = row.get("pick_tcp") or [0, 0, 0]
    return (
        f"1. Ở tư thế chụp C, camera thấy tâm {part} tại pixel p.\n"
        f"2. Lệch so với lúc hiệu chuẩn: d = M·(p − p_ref), p_ref = ({ref[0]:.1f}, {ref[1]:.1f}),\n"
        f"   M = [[{M[0][0]:.4f}, {M[0][1]:.4f}], [{M[1][0]:.4f}, {M[1][1]:.4f}]] mm/px.\n"
        f"3. Điểm gắp = N + d, N = ({N[0]:.1f}, {N[1]:.1f}, {N[2]:.1f}) mm (điểm gắp chuẩn đã dạy).\n"
        f"4. M = A⁻¹; A = [[{A[0][0]:.3f}, {A[0][1]:.3f}], [{A[1][0]:.3f}, {A[1][1]:.3f}]] px/mm đo bằng cách "
        f"dịch robot theo X/Y và xem {part} chạy bao nhiêu pixel (bước Đo tỉ lệ).\n"
        f"5. Trước khi gắp: dải nền cố định (dòng {row['rows'][0]}–{row['rows'][1]}) so với ảnh hiệu chuẩn; "
        f"lệch ≤ {BACKGROUND_MAX_SHIFT_MM:g} mm (pixel quy ra mm bằng M) và độ khớp ≥ {BACKGROUND_MIN_MATCH:g} "
        "mới chạy.\n"
        "Khi camera lệch: nền lệch → kiểm tra Tại chỗ TRƯỢT (app từ chối gắp); tỉ lệ đổi (camera cao/thấp, nghiêng) → "
        "Tỉ lệ TRƯỢT; nền chạy giữa các lần về tư thế chụp → Lặp lại cho biết do gá camera hay do robot.")


def _vision_error(text):
    """The worker's English reason in operator words when it is just "not running"."""
    return "camera chưa chạy" if "not running" in str(text) else str(text).strip()


def _short_time(at):
    """"2026-12-19 10:00:00" -> "19/12 10:00"; anything else unchanged."""
    at = str(at or "")
    if len(at) >= 16 and at[4] == "-" and at[7] == "-":
        return f"{at[8:10]}/{at[5:7]} {at[11:16]}"
    return at


def _shift_mm(mm_per_px, shift_px):
    """Belt-plane mm of a background shift (None without a valid 2x2 mm_per_px)."""
    try:
        M = [[float(v) for v in row] for row in mm_per_px]
        dx, dy = float(shift_px[0]), float(shift_px[1])
        return math.hypot(M[0][0] * dx + M[0][1] * dy, M[1][0] * dx + M[1][1] * dy)
    except (TypeError, ValueError, IndexError):
        return None


class CalibrationCheckPanel:
    def __init__(self, ros, parent=None, target=lambda: "disc", speed=lambda: None):
        self.ros = ros
        self._target, self._speed = target, speed
        self._status, self._shown = {}, None
        self._history_key = None
        self._auto_read = set()
        self.widget = QWidget(parent)
        root = QVBoxLayout(self.widget)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(10)

        check, lay = card("Kiểm tra hiệu chuẩn")
        self.buttons = {}
        row = QHBoxLayout()
        row.setSpacing(6)
        tips = {"on_site": "Robot đứng ở tư thế chụp: chỉ chụp 15 ảnh, không chạy.",
                "scale": f"Dịch +{CHECK_SCALE_MOVE_MM:g} X rồi +{CHECK_SCALE_MOVE_MM:g} Y ở độ cao chụp, về lại.",
                "repeat": f"{CHECK_REPEATS} lần: HOME → tư thế chụp, chụp mỗi lần."}
        for key, text in KINDS:
            b = button(text, "ghost", "sm", tips[key])
            b.clicked.connect(lambda _=False, k=key: self.run(k))
            row.addWidget(b, 1)
            self.buttons[key] = b
        lay.addLayout(row)
        self.message = label("", "Hint", wrap=True)
        lay.addWidget(self.message)
        self.message.hide()
        self.result_chips, self.result_labels = {}, {}
        for key, text in KINDS:
            line = QHBoxLayout()
            c = chip(text, "idle")
            c.setMinimumWidth(70)
            line.addWidget(c)
            lab = label("—", "RowLabel", wrap=True)
            line.addWidget(lab, 1)
            lay.addLayout(line)
            self.result_chips[key], self.result_labels[key] = c, lab
        root.addWidget(check)

        comp, clay = card("So sánh với ảnh hiệu chuẩn")
        self.strip = FittedImage()
        clay.addWidget(self.strip)
        self.compare_label = label("Bấm Tại chỗ để so sánh.", "Hint", wrap=True)
        clay.addWidget(self.compare_label)
        self.full_button = button("Xem cả ảnh", "ghost", "sm")
        self.full_button.setEnabled(False)
        self.full_button.clicked.connect(self.show_full)
        clay.addWidget(self.full_button)
        head = QHBoxLayout()
        head.addWidget(label("Lịch sử hiệu chuẩn", "RowLabel"))
        head.addStretch(1)
        self.history_button = button("Làm mới", "ghost", "sm")
        self.history_button.clicked.connect(self.refresh_history)
        head.addWidget(self.history_button)
        clay.addLayout(head)
        self.table = QTableWidget(0, len(HISTORY_COLUMNS))
        self.table.setHorizontalHeaderLabels(HISTORY_COLUMNS)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setSelectionMode(QTableWidget.NoSelection)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.table.setToolTip("Pixel = pixel chuẩn của vật/khuôn; px/mm = tỉ lệ X / Y; KC = đã kiểm chứng; "
                              "Nền = dải nền lúc đó lệch bao nhiêu so với ảnh nền hiện tại")
        self.table.setMinimumHeight(150)
        clay.addWidget(self.table)
        self.history_label = label("", "Hint", wrap=True)
        clay.addWidget(self.history_label)
        method_head = QHBoxLayout()
        method_head.addWidget(label("Phương pháp", "RowLabel"))
        method_head.addStretch(1)
        self.method_button = button("Hiện", "ghost", "sm")
        self.method_button.clicked.connect(self._toggle_method)
        method_head.addWidget(self.method_button)
        clay.addLayout(method_head)
        self.method_label = label("", "Hint", wrap=True)
        self.method_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.method_label.hide()
        clay.addWidget(self.method_label)
        root.addWidget(comp)

    # ------------------------------------------------------------------ actions
    def target(self):
        return self._target()

    def _part(self):
        return "khuôn" if self.target() == "mold" else "vật"

    def run(self, kind):
        target = self.target()
        if kind == "on_site":
            result = self.ros.calibration_check_on_site(target)
        elif kind == "scale":
            plan = self.ros.calibration_check_scale_plan(target)
            if not plan.get("moves"):
                show_text(self.message, f"Từ chối: {plan.get('reason')}")
                return
            text = (f"Dịch +{CHECK_SCALE_MOVE_MM:g} X, +{CHECK_SCALE_MOVE_MM:g} Y rồi về, chụp mỗi điểm. Chạy?")
            if QMessageBox.question(self.widget, "Kiểm tra tỉ lệ", text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) != QMessageBox.Yes:
                return
            result = self.ros.calibration_check_scale(target)
        else:
            speed = self._speed()
            text = (f"{CHECK_REPEATS} lần HOME ↔ tư thế chụp" + (f" ({speed:g}°/s)" if speed else "")
                    + ". Để trống đường đi. Chạy?")
            if QMessageBox.question(self.widget, "Kiểm tra lặp lại", text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) != QMessageBox.Yes:
                return
            result = self.ros.calibration_check_repeat(target, speed)
        ok, reason = result
        if not ok:
            show_text(self.message, f"Từ chối: {reason}")

    def refresh_history(self):
        self.ros.camera_calibration_history_refresh(self.target())
        self._history_key = None
        self.render(self._status)

    def _toggle_method(self):
        show = not self.method_label.isVisible()
        self.method_label.setVisible(show)
        self.method_button.setText("Ẩn" if show else "Hiện")

    def show_full(self):
        r = self._shown
        if not r:
            return
        dialog = QDialog(self.widget)
        dialog.setWindowTitle("Ảnh hiệu chuẩn (trái) và bây giờ (phải)")
        lay = QHBoxLayout(dialog)
        for path in (r.get("calibration_photo"), (r.get("photos") or [None])[0]):
            lab = QLabel()
            img = QImage(str(path)) if path else QImage()
            if not img.isNull():
                lab.setPixmap(QPixmap.fromImage(img.scaledToWidth(560, Qt.SmoothTransformation)))
            else:
                lab.setText("(không có ảnh)")
            lay.addWidget(lab)
        dialog.show()
        self._dialog = dialog

    # ------------------------------------------------------------------ render
    def render(self, status):
        self._status = status = status or {}
        target = self.target()
        check = status.get("calibration_check") or {}
        idle = (bool(status.get("app_enabled")) and not status.get("motion_busy")
                and status.get("command_owner") is None and not check.get("busy")
                and status.get("camera_pick_state", "idle") not in ("starting", "running"))
        self.buttons["on_site"].setEnabled(not check.get("busy") and status.get("command_owner") is None)
        self.buttons["scale"].setEnabled(idle)
        self.buttons["repeat"].setEnabled(idle)
        show_text(self.message, check.get("message", "") if check.get("target") == target else "")
        results = (check.get("results") or {}).get(target) or {}
        for key, _text in KINDS:
            r = results.get(key)
            set_state(self.result_chips[key], "idle" if not r else ("ok" if r.get("passed") else "bad"))
            self.result_labels[key].setText(r.get("summary", "—") if r else "—")
        self._render_compare(results.get("on_site"))
        self._render_history(target)

    def _render_compare(self, r):
        if r is self._shown or (r and self._shown and r.get("at") == self._shown.get("at")
                                and r.get("target") == self._shown.get("target")):
            return
        self._shown = r
        self.full_button.setEnabled(bool(r))
        if not r:
            self.strip.clear()
            self.compare_label.setText("Bấm Tại chỗ để so sánh.")
            return
        photo = (r.get("photos") or [None])[0]
        rows = r.get("rows") or [0, 105]
        calibration = r.get("calibration_photo")
        size = QImage(str(calibration)).size() if calibration and Path(calibration).is_file() else QSize()
        if size.isValid() and size.width() > 0:
            self.strip.set_source(lambda width: compare_image(calibration, photo, rows, width),
                                  size.height() / size.width())
        else:
            self.strip.clear()
            self.strip.setText("(không đọc được ảnh)")
        bg = r.get("background")
        if bg:
            self.compare_label.setText(
                f"{'ĐẠT' if bg['ok'] else 'TRƯỢT'} · lệch {bg['shift']:.2f} mm · khớp {bg['match']:.2f} · "
                f"{_short_time(r.get('at', ''))} · đỏ cũ, xanh nay")
        else:
            self.compare_label.setText("Không có kết quả so nền.")

    def _render_history(self, target):
        h = self.ros.camera_calibration_history(target)
        if not h.get("state") and target not in self._auto_read:     # first look at this target: read it once
            self._auto_read.add(target)
            self.ros.camera_calibration_history_refresh(target)
            h = self.ros.camera_calibration_history(target)
        key = (target, h.get("state"), len(h.get("rows") or []))
        if key == self._history_key:
            return
        self._history_key = key
        rows = list(reversed(h.get("rows") or []))          # newest first
        current = next((r for r in rows if r.get("current")), None)
        M = (current or {}).get("mm_per_px")              # the run's gate converts with the current calibration
        self.table.setRowCount(len(rows))
        for i, r in enumerate(rows):
            ref, A = r.get("reference_pixel"), r.get("px_per_mm")
            vs = r.get("vs_current") or {}
            mm = _shift_mm(M, vs["shift_px"]) if "shift_px" in vs else None
            shift = ((f"{mm:.2f} mm" if mm is not None else
                      f"{(vs['shift_px'][0] ** 2 + vs['shift_px'][1] ** 2) ** 0.5:.1f} px") if "shift_px" in vs
                     else ("lỗi" if "error" in vs else "—"))
            cells = (r["created"][5:16] + (" ●" if r.get("current") else ""),
                     f"{ref[0]:.0f},{ref[1]:.0f}" if ref else "—",
                     f"{A[0][0]:.2f}/{A[1][1]:.2f}" if A else "—",
                     "✓" if r.get("verified") else "—", shift)
            for j, text in enumerate(cells):
                item = QTableWidgetItem(text)
                if j == 0:
                    item.setToolTip(f"{r['created']}\nsai số khớp tỉ lệ: {r.get('residual_px')} px\n{r.get('source')}")
                if j == 4 and mm is not None and r.get("current") is False:
                    item.setForeground(QColor("#fca5a5") if mm > BACKGROUND_MAX_SHIFT_MM else QColor("#86efac"))
                self.table.setItem(i, j, item)
        state = h.get("state") or ""
        self.history_label.setText(
            "Đang so ảnh nền…" if state == "computing" else
            (f"Chưa so được ảnh nền: {_vision_error(state[7:])}" if state.startswith("error") else
             ("Bấm Làm mới để đọc lịch sử." if not rows else
              "● = đang dùng.")))
        current = next((r for r in rows if r.get("current")), None)
        self.method_label.setText(method_text(current, target))


__all__ = ["CalibrationCheckPanel", "FittedImage", "compare_image", "strip_overlay", "method_text",
           "CHECK_SCALE_PASS_MM"]
