"""Guarded robot-only and MQTT process controls (the "Vận hành" tab).

The operator flow is three explicit choices followed by one start button:

    1. teach points ready?   2. direction A->B / B->A   3. run now / wait MQTT

``start_pick_place`` keeps every existing gate: taught points, APP ENABLE,
vertical-pair geometry, and an explicit confirmation that defaults to *No*.
"""

import time

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QDoubleSpinBox,
    QFrame,
    QScrollArea,
    QGridLayout,
    QHBoxLayout,
    QMessageBox,
    QVBoxLayout,
    QWidget,
)

from ..config import (
    DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S,
    MAX_PHASE1_CARTESIAN_SPEED_MM_S,
)
from ..runtime.validation import validate_vertical_pair
from .readiness import evaluate_readiness, joint_feedback_stale
from .readiness_panel import ReadinessPanel
from .teach_controls import CustomMotionDialog
from .theme import button, card, label, segmented, set_state


POINT_NAMES = ("A", "A'", "B", "B'")  # teaching order, same as the teach dialog
# (badge name, saved-file key prefix, teach-dialog attribute prefix)
POINT_KEYS = (("A", "point_a"), ("A'", "point_a_prime"), ("B", "point_b"), ("B'", "point_b_prime"))
START_POSE_RECHECK_SEC = 0.5


class ProcessControls:
    def __init__(self, gui):
        self.gui = gui
        self.direction = "A_TO_B"
        self.mode = "robot"
        self.readiness_panel = None
        self._last_status = {}
        self._saved_points = {}
        self._start_pose_cache = (None, 0.0, None, None)  # (direction, checked_at, stale, result)

    # ------------------------------------------------------------------
    # Panel
    # ------------------------------------------------------------------
    def build_panel(self):
        gui = self.gui
        # Container = scrolling configuration + an action footer that never scrolls.
        container = QWidget(gui)
        outer = QVBoxLayout(container)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(8)
        panel = QWidget(container)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 6, 0)
        layout.setSpacing(10)

        # Run conditions (display of existing checks only) -----------------
        self.readiness_panel = ReadinessPanel(panel)
        layout.addWidget(self.readiness_panel.frame)

        # 1. Taught points ------------------------------------------------
        points_card, points = card("① Điểm dạy")
        badges = QHBoxLayout()
        badges.setSpacing(6)
        gui.point_badges = {}
        for name in POINT_NAMES:
            badge = label(f"{name}\nchưa có", "Badge")
            badge.setAlignment(Qt.AlignCenter)
            set_state(badge, "warn")
            gui.point_badges[name] = badge
            badges.addWidget(badge, 1)
        points.addLayout(badges)
        teach_btn = button("Dạy / chỉnh điểm A · A' · B · B'", "ghost")
        teach_btn.clicked.connect(gui.open_custom)
        points.addWidget(teach_btn)
        layout.addWidget(points_card)

        # 2. Direction ------------------------------------------------------
        direction_card, direction = card("② Chiều gắp")
        self.direction_buttons, self.direction_group = segmented(
            (("A_TO_B", "A → B   (EXPORT)"), ("B_TO_A", "B → A   (IMPORT)")), panel
        )
        row = QHBoxLayout()
        row.setSpacing(0)
        for key, btn in self.direction_buttons.items():
            btn.clicked.connect(lambda _checked=False, k=key: self._set_direction(k))
            row.addWidget(btn, 1)
        direction.addLayout(row)
        gui.direction_hint = label("", "Hint", wrap=True)
        direction.addWidget(gui.direction_hint)
        layout.addWidget(direction_card)

        # 3. Start mode -------------------------------------------------------
        mode_card, mode = card("③ Cách bắt đầu")
        self.mode_buttons, self.mode_group = segmented(
            (("robot", "Chạy ngay"), ("mqtt", "Chờ tín hiệu MQTT")), panel
        )
        row = QHBoxLayout()
        row.setSpacing(0)
        for key, btn in self.mode_buttons.items():
            btn.clicked.connect(lambda _checked=False, k=key: self._set_mode(k))
            row.addWidget(btn, 1)
        mode.addLayout(row)
        gui.route_summary_label = label("", "Hint", wrap=True)
        mode.addWidget(gui.route_summary_label)
        gui.phase1_mqtt_label = label("Luồng MQTT: chưa kích hoạt", "Banner", wrap=True)
        set_state(gui.phase1_mqtt_label, "idle")
        mode.addWidget(gui.phase1_mqtt_label)
        layout.addWidget(mode_card)

        # Speeds --------------------------------------------------------------
        speed_card, speed = card("Tốc độ")
        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.addWidget(label("Di chuyển xa (MoveJoint)", "Muted"), 0, 0)
        initial_joint_speed = gui.get_speed()
        gui.phase1_speed = QDoubleSpinBox()
        gui.phase1_speed.setRange(1.0, 30.0)
        gui.phase1_speed.setDecimals(1)
        gui.phase1_speed.setSingleStep(1.0)
        gui.phase1_speed.setSuffix(" deg/s")
        gui.phase1_speed.setValue(initial_joint_speed)
        gui.phase1_speed.valueChanged.connect(gui.set_speed)
        grid.addWidget(gui.phase1_speed, 0, 1)
        grid.addWidget(label("Lên/xuống trạm (MoveLinear)", "Muted"), 1, 0)
        gui.phase1_cart_speed = QDoubleSpinBox()
        gui.phase1_cart_speed.setRange(1.0, MAX_PHASE1_CARTESIAN_SPEED_MM_S)
        gui.phase1_cart_speed.setDecimals(1)
        gui.phase1_cart_speed.setSingleStep(5.0)
        gui.phase1_cart_speed.setSuffix(" mm/s")
        gui.phase1_cart_speed.setValue(DEFAULT_PHASE1_CARTESIAN_SPEED_MM_S)
        grid.addWidget(gui.phase1_cart_speed, 1, 1)
        grid.setColumnStretch(0, 1)
        speed.addLayout(grid)
        speed.addWidget(
            label("Lần đầu nên chạy với Master Speed thấp trên Teach Pendant.", "Hint", wrap=True)
        )
        saved = gui.load_phase1_points()
        self._saved_points = dict(saved or {})
        if saved.get("cartesian_speed_mm_s") is not None:
            gui.phase1_cart_speed.setValue(float(saved["cartesian_speed_mm_s"]))
        layout.addWidget(speed_card)

        layout.addStretch(1)
        self.scroll = QScrollArea(container)
        self.scroll.setWidgetResizable(True)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.scroll.setWidget(panel)
        outer.addWidget(self.scroll, 1)

        # Pinned action footer -------------------------------------------------
        self.footer = QFrame(container)
        self.footer.setObjectName("ActionFooter")
        footer = QVBoxLayout(self.footer)
        footer.setContentsMargins(14, 12, 14, 12)
        footer.setSpacing(6)
        gui.start_button = button("BẮT ĐẦU", "success", "lg")
        gui.start_button.setMinimumHeight(46)
        gui.start_button.clicked.connect(self._start_clicked)
        footer.addWidget(gui.start_button)
        gui.reset_button = button("RESET tác vụ", "ghost", "sm")
        gui.reset_button.setToolTip(
            "Xác nhận lỗi / dừng để quay về trạng thái sẵn sàng.\n"
            "Kiểm tra robot và Teach Pendant trước khi RESET."
        )
        gui.reset_button.clicked.connect(gui.ros.reset_task)
        footer.addWidget(gui.reset_button)
        gui.start_hint = label("", "Hint", wrap=True)
        gui.start_hint.setAlignment(Qt.AlignCenter)
        footer.addWidget(gui.start_hint)
        outer.addWidget(self.footer, 0)

        self.direction_buttons[self.direction].setChecked(True)
        self.mode_buttons[self.mode].setChecked(True)
        self._refresh_texts()
        self._refresh_phase1_ready_label()
        return container

    def open_pick_place(self):
        """Compatibility entry point: bring the operation tab to the front."""
        show = getattr(self.gui, "show_operation_tab", None)
        if callable(show):
            show()

    def _set_direction(self, key):
        self.direction = key
        self.gui.progress_direction_hint = key
        self._refresh_texts()
        self.render_readiness(self._last_status, force=True)

    def _set_mode(self, key):
        self.mode = key
        self._refresh_texts()
        self.render_readiness(self._last_status, force=True)

    # ------------------------------------------------------------------
    # Run conditions (read-only mirror of existing checks)
    # ------------------------------------------------------------------
    def _taught_points(self):
        """Return ``{name: (ready, joints, tcp)}`` from the teach dialog or the saved file."""
        dialog = self.gui.custom_dialog
        points = {}
        for name, key in POINT_KEYS:
            if dialog is not None:
                ready = bool(getattr(dialog, f"{key}_ready", False))
                tcp = getattr(dialog, f"{key}_tcp", None)
                getter = getattr(dialog, f"get_{key}", None)
                joints = getter() if callable(getter) else None
            else:
                ready = bool(self._saved_points.get(f"{key}_ready", False))
                tcp = self._saved_points.get(f"{key}_tcp")
                tcp = tcp if isinstance(tcp, dict) else None
                joints = self._saved_points.get(key)
            points[name] = (ready and tcp is not None, joints, tcp)
        return points

    def _start_pose(self, source_joints, force, stale=None):
        checker = getattr(self.gui.ros, "check_start_pose", None)
        try:
            joints = [float(value) for value in source_joints]
        except (TypeError, ValueError):
            return None
        if not callable(checker) or len(joints) != 7:
            return None
        cached_direction, checked_at, cached_stale, result = self._start_pose_cache
        now = time.monotonic()
        # Re-check at once when feedback freshness changed, so a "cannot verify"
        # answer is never shown next to fresh feedback.
        if (not force and cached_direction == self.direction and cached_stale == stale
                and now - checked_at < START_POSE_RECHECK_SEC):
            return result
        try:
            ok, detail = checker(self.direction, joints)
            result = (bool(ok), str(detail))
        except Exception:  # a display check must never break the panel
            result = None
        self._start_pose_cache = (self.direction, now, stale, result)
        return result

    def render_readiness(self, status, force=False):
        self._last_status = dict(status or {})
        if self.readiness_panel is None:
            return
        points = self._taught_points()
        points_ready = {name: entry[0] for name, entry in points.items()}
        geometry = {}
        if all(points_ready.values()):
            for low, high in (("A", "A'"), ("B", "B'")):
                try:
                    ok, detail = validate_vertical_pair(low, points[low][2], high, points[high][2])
                except Exception as exc:  # corrupt saved data must not break every status tick
                    ok, detail = False, f"không đọc được điểm dạy: {exc}"
                geometry[low] = (bool(ok), str(detail))
        source = "B'" if self.direction == "B_TO_A" else "A'"
        stale = joint_feedback_stale(self._last_status)
        start_pose = self._start_pose(points[source][1], force, stale) if points_ready.get(source) else None
        checks = evaluate_readiness(self._last_status, points_ready, geometry, start_pose, self.mode)
        self.readiness_panel.render(checks)

    def _refresh_texts(self):
        gui = self.gui
        reverse = self.direction == "B_TO_A"
        arrow = "B → A" if reverse else "A → B"
        if hasattr(gui, "direction_hint"):
            gui.direction_hint.setText(
                "Gắp ở B, đặt ở A, rồi về HOME." if reverse else "Gắp ở A, đặt ở B, rồi về HOME."
            )
        if hasattr(gui, "route_summary_label"):
            gui.route_summary_label.setVisible(self.mode == "mqtt")
        if hasattr(gui, "phase1_mqtt_label"):
            gui.phase1_mqtt_label.setVisible(self.mode == "mqtt")
        if hasattr(gui, "start_button"):
            if self.mode == "mqtt":
                process = "IMPORT" if reverse else "EXPORT"
                gui.start_button.setText(f"KÍCH HOẠT {process}   {arrow}")
            else:
                gui.start_button.setText(f"BẮT ĐẦU   {arrow}")

    def _start_clicked(self):
        self.gui.start_pick_place(
            reverse=self.direction == "B_TO_A",
            mqtt_process=self.mode == "mqtt",
        )

    # ------------------------------------------------------------------
    # Taught point readiness
    # ------------------------------------------------------------------
    def _ensure_custom_points(self):
        if self.gui.custom_dialog is None:
            self.gui.custom_dialog = CustomMotionDialog(self.gui.ros, self.gui)
        ready = (
            self.gui.custom_dialog.point_a_prime_ready
            and self.gui.custom_dialog.point_a_ready
            and self.gui.custom_dialog.point_b_prime_ready
            and self.gui.custom_dialog.point_b_ready
            and self.gui.custom_dialog.point_a_prime_tcp is not None
            and self.gui.custom_dialog.point_a_tcp is not None
            and self.gui.custom_dialog.point_b_prime_tcp is not None
            and self.gui.custom_dialog.point_b_tcp is not None
        )
        if not ready:
            self.gui.custom_dialog.show()
            self.gui.custom_dialog.raise_()
            self.gui.custom_dialog.activateWindow()
            QMessageBox.warning(
                self.gui,
                "Chưa đủ điểm dạy",
                "Cần lưu đủ 4 điểm: A', A, B' và B.\n\n"
                "A' phải nằm thẳng phía trên A; B' phải nằm thẳng phía trên B.",
            )
            return False
        return True

    def _refresh_phase1_ready_label(self):
        badges = getattr(self.gui, "point_badges", None)
        if not badges:
            return
        dialog = self.gui.custom_dialog
        if dialog is None:
            data = self.gui.load_phase1_points()
            self._saved_points = dict(data or {})
            checks = {
                "A'": bool(data.get("point_a_prime_ready", False)) and isinstance(data.get("point_a_prime_tcp"), dict),
                "A": bool(data.get("point_a_ready", False)) and isinstance(data.get("point_a_tcp"), dict),
                "B'": bool(data.get("point_b_prime_ready", False)) and isinstance(data.get("point_b_prime_tcp"), dict),
                "B": bool(data.get("point_b_ready", False)) and isinstance(data.get("point_b_tcp"), dict),
            }
        else:
            checks = {
                "A'": bool(dialog.point_a_prime_ready) and dialog.point_a_prime_tcp is not None,
                "A": bool(dialog.point_a_ready) and dialog.point_a_tcp is not None,
                "B'": bool(dialog.point_b_prime_ready) and dialog.point_b_prime_tcp is not None,
                "B": bool(dialog.point_b_ready) and dialog.point_b_tcp is not None,
            }
        for name, ok in checks.items():
            badge = badges.get(name)
            if badge is None:
                continue
            badge.setText(f"{name}\n{'đã dạy' if ok else 'chưa có'}")
            set_state(badge, "ok" if ok else "warn")
        self.render_readiness(self._last_status, force=True)

    def _validate_vertical_pair(self, low_name, low_tcp, high_name, high_tcp):
        return validate_vertical_pair(low_name, low_tcp, high_name, high_tcp)

    # ------------------------------------------------------------------
    # Start (all safety gates preserved)
    # ------------------------------------------------------------------
    def _route_text(self):
        getter = getattr(self.gui.ros, "get_mqtt_flow_config", None)
        if not callable(getter):
            return "tín hiệu kích hoạt đã cấu hình"
        route = getter()
        return (
            f"{route.trigger_topic} = {route.trigger_payload}"
            f"  (xong sẽ gửi {route.done_topic} = {route.done_payload})"
        )

    def start_pick_place(self, reverse=False, mqtt_process=False):
        if not self.gui._ensure_custom_points():
            return
        if not self.gui.ros.app_enabled:
            QMessageBox.warning(
                self.gui,
                "Điều khiển đang TẮT",
                "Nhấn nút ĐIỀU KHIỂN ở góc trên bên phải để bật trước khi chạy.",
            )
            return
        if not self.gui.ros.kord_feedback_live():
            self.gui.add_log(
                "Kiểm tra trước khi chạy: KORD chưa live; tác vụ sẽ tự kết nối và "
                "xác minh trước khi robot chuyển động."
            )

        point_a_prime = self.gui.custom_dialog.get_point_a_prime()
        point_a = self.gui.custom_dialog.get_point_a()
        point_b_prime = self.gui.custom_dialog.get_point_b_prime()
        point_b = self.gui.custom_dialog.get_point_b()
        a_prime_tcp = self.gui.custom_dialog.point_a_prime_tcp
        a_tcp = self.gui.custom_dialog.point_a_tcp
        b_prime_tcp = self.gui.custom_dialog.point_b_prime_tcp
        b_tcp = self.gui.custom_dialog.point_b_tcp

        ok, detail_a = self.gui._validate_vertical_pair("A", a_tcp, "A'", a_prime_tcp)
        if not ok:
            QMessageBox.warning(self.gui, "Hình học A / A'", detail_a + "\nDạy lại A' thẳng phía trên A.")
            return
        ok, detail_b = self.gui._validate_vertical_pair("B", b_tcp, "B'", b_prime_tcp)
        if not ok:
            QMessageBox.warning(self.gui, "Hình học B / B'", detail_b + "\nDạy lại B' thẳng phía trên B.")
            return

        # Start-pose gate (no motion planning): the first MoveJoint must start
        # from HOME or the source approach pose. The backend re-checks it.
        checker = getattr(self.gui.ros, "check_start_pose", None)
        if callable(checker):
            ok, detail = checker(
                "B_TO_A" if reverse else "A_TO_B",
                point_b_prime if reverse else point_a_prime,
            )
            if not ok:
                QMessageBox.warning(
                    self.gui,
                    "Robot chưa ở vị trí xuất phát",
                    f"{detail}\n\nĐưa robot về HOME (tab Thủ công) rồi chạy lại.",
                )
                return

        speed = (
            float(self.gui.phase1_speed.value())
            if hasattr(self.gui, "phase1_speed")
            else self.gui.get_speed()
        )
        cart_speed = float(self.gui.phase1_cart_speed.value())
        self.gui.set_speed(speed)
        self.gui.save_phase1_points(
            point_a=point_a, point_b=point_b,
            point_a_prime=point_a_prime, point_b_prime=point_b_prime,
            speed=speed, ready_a=True, ready_b=True, ready_a_prime=True, ready_b_prime=True,
            point_a_tcp=a_tcp, point_b_tcp=b_tcp,
            point_a_prime_tcp=a_prime_tcp, point_b_prime_tcp=b_prime_tcp,
            cartesian_speed_mm_s=cart_speed,
        )

        direction_text = "B → A" if reverse else "A → B"
        process_name = "IMPORT" if reverse else "EXPORT"
        if reverse:
            confirm_steps = (
                "1. MoveJoint: vị trí hiện tại → B'\n"
                "2. MoveLinear: B' → B → GẮP → B'\n"
                "3. MoveJoint: B' → A'\n"
                "4. MoveLinear: A' → A → THẢ → A'\n"
                "5. MoveJoint: A' → HOME\n\n"
            )
        else:
            confirm_steps = (
                "1. MoveJoint: vị trí hiện tại → A'\n"
                "2. MoveLinear: A' → A → GẮP → A'\n"
                "3. MoveJoint: A' → B'\n"
                "4. MoveLinear: B' → B → THẢ → B'\n"
                "5. MoveJoint: B' → HOME\n\n"
            )

        mode_text = (
            f"Chế độ MQTT {process_name}: robot sẽ CHỜ tin {self._route_text()} "
            "rồi mới chuyển động.\n\n"
            if mqtt_process
            else "Chế độ CHẠY NGAY: robot chuyển động ngay sau khi xác nhận.\n\n"
        )
        answer = QMessageBox.question(
            self.gui,
            f"{'Kích hoạt ' + process_name if mqtt_process else 'Bắt đầu'} {direction_text}?",
            mode_text
            + f"Chu trình {direction_text}:\n\n"
            + confirm_steps
            + f"Kiểm tra A: {detail_a}\n"
            + f"Kiểm tra B: {detail_b}\n"
            + f"MoveJoint: {speed:.1f} deg/s   ·   MoveLinear: {cart_speed:.1f} mm/s\n\n"
            + "LƯU Ý: MoveJoint không lập kế hoạch tránh va chạm và không đi đường thẳng. "
            + "Hãy kiểm tra quãng A'↔B' ở Master Speed thấp trước khi chạy thật.",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            self.gui.add_log(f"Đã hủy bắt đầu {direction_text}")
            return

        self.gui._completed_text = ""
        self.gui.add_log(
            f"Yêu cầu chu trình {direction_text} "
            f"({'MQTT ' + process_name if mqtt_process else 'chạy ngay'}); "
            f"joint={speed:.1f} deg/s, linear={cart_speed:.1f} mm/s"
        )

        common_kwargs = dict(
            point_a=point_a,
            point_b=point_b,
            speed=speed,
            point_a_tcp=a_tcp,
            point_b_tcp=b_tcp,
            point_a_prime=point_a_prime,
            point_b_prime=point_b_prime,
            point_a_prime_tcp=a_prime_tcp,
            point_b_prime_tcp=b_prime_tcp,
            cartesian_speed_mm_s=cart_speed,
        )
        if mqtt_process:
            started = self.gui.ros.start_mqtt_pick_place_process(
                "import" if reverse else "export",
                **common_kwargs,
            )
            if not started:
                QMessageBox.warning(
                    self.gui,
                    "Chưa kích hoạt được MQTT",
                    "Không thể kích hoạt luồng MQTT. Xem Nhật ký và trạng thái kết nối MQTT.",
                )
        else:
            self.gui.ros.run_phase1_pick_place(
                **common_kwargs,
                direction="B_TO_A" if reverse else "A_TO_B",
            )
