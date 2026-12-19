"""Manual tab: jog, BASE step and "Đi tới" on shared rows (Qt offscreen, recording fake backend)."""

import unittest
from unittest.mock import patch

from PySide6.QtCore import QEvent, QPoint, QPointF, Qt
from PySide6.QtGui import QFocusEvent, QWheelEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QMessageBox

from kr810_gui.ui.manual_panel import ManualPanel, parse_number, xyz_buttons_enabled

JOINTS = [0.123, 25.4, 0.0, 70.2, 0.0, 85.1, -164.38]
POS, ROT = [141.94, -708.12, 390.04], [179.9, 0.1, 90.0]
IDLE = {"app_enabled": True, "motion_busy": False, "command_owner": None, "tcp_pos": POS,
        "go_to": {"seq": 0, "kind": "", "state": "idle", "reason": ""}}


class FakeRos:
    def __init__(self):
        self.calls, self.keepalives, self.stops = [], [], 0
        self.joints, self.pose = list(JOINTS), {"pos": list(POS), "rot": list(ROT)}
        self.answer = (True, "")

    def get_current_joint(self):
        return list(self.joints)

    def get_current_tcp_pose(self):
        return self.pose

    def go_to_joints(self, target, speed, start_joints):
        self.calls.append(("joints", target, speed, start_joints))
        return self.answer

    def go_to_xyz(self, target, speed, start_pos, start_rot):
        self.calls.append(("xyz", target, speed, start_pos, start_rot))
        return self.answer

    def cartesian_step(self, **kw):
        self.calls.append(("step", kw))

    def jog_joint(self, joint, velocity):
        self.calls.append(("jog", joint, velocity))

    def jog_linear(self, axis, velocity):
        self.calls.append(("jog_linear", axis, velocity))

    def jog_keepalive(self, joint):
        self.keepalives.append(("jog", joint))
        return True

    def jog_linear_keepalive(self, axis):
        self.keepalives.append(("jog_linear", axis))
        return True

    def stop_jog(self):
        self.stops += 1

    def gripper_open(self):
        self.calls.append(("open",))

    def gripper_close(self):
        self.calls.append(("close",))


class ParseTests(unittest.TestCase):
    def test_comma_and_dot_are_decimal_separators(self):
        for text, value in (("30,5", 30.5), ("30.5", 30.5), ("-7", -7.0), (" +12 mm", 12.0), ("−5,25°", -5.25)):
            self.assertEqual(parse_number(text, 2), value)

    def test_anything_ambiguous_is_not_a_number(self):
        for text in ("", "-", "abc", "1.234,5", "1,2,3", "1e3", "nan", "inf", "30.456", "1 2"):
            with self.subTest(text=text):
                self.assertIsNone(parse_number(text, 2))
        self.assertIsNone(parse_number("30.25", 1))


class PanelCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.ros = FakeRos()
        self.homes = []
        self.panel = ManualPanel(self.ros, request_home=lambda: self.homes.append(1))
        self.addCleanup(self.panel.deleteLater)
        self.panel.update_joints(JOINTS)
        self.panel.render(IDLE)

    def page(self, key):
        self.panel.page_buttons[key].click()
        return self.panel.pages[key]

    def type(self, page, name, text):
        box = page.boxes[name]
        box.selectAll()
        QTest.keyClicks(box, text)

    def go(self, answer=QMessageBox.Yes):
        with patch("kr810_gui.ui.manual_panel.QMessageBox.question", return_value=answer) as ask:
            self.panel.go_button.click()
        return ask


class InputTests(PanelCase):
    def test_untouched_box_follows_the_robot_and_a_typed_box_never_does(self):
        page = self.page("joint")
        self.type(page, "J7", "-160")
        self.panel.update_joints([9.0] * 7)
        self.assertEqual(page.boxes["J7"].text(), "-160")
        self.assertIn("9.00", page.boxes["J1"].text())
        self.assertEqual(page.edited(), ["J7"])

    def test_box_being_typed_in_is_never_overwritten_by_the_robot(self):
        # ibus-Unikey keeps typed digits as pre-edit text (no textEdited yet); the live joint values of the
        # real robot change many times a second and used to wipe them.
        page = self.page("joint")
        box = page.boxes["J1"]
        with patch.object(box, "hasFocus", return_value=True):
            box.setText("1")                       # what the operator sees half-typed
            for value in (9.0, 9.01, 9.02):
                self.panel.update_joints([value] * 7)
            self.assertEqual(box.text(), "1")
        self.assertIn("9.02", page.boxes["J2"].text())
        QApplication.sendEvent(box, QFocusEvent(QEvent.FocusOut, Qt.OtherFocusReason))
        self.assertIn("9.02", box.text())          # left untyped: shows the robot again

    def test_number_boxes_take_keys_directly_not_through_an_input_method(self):
        for key in ("joint", "xyz"):
            page = self.page(key)
            for box in page.boxes.values():
                self.assertFalse(box.testAttribute(Qt.WA_InputMethodEnabled))
            self.assertFalse(page.speed.lineEdit().testAttribute(Qt.WA_InputMethodEnabled))

    def test_bad_number_locks_the_button_with_the_reason(self):
        page = self.page("joint")
        self.type(page, "J2", "-75")
        self.assertFalse(self.panel.go_button.isEnabled())
        self.assertIn("J2", self.panel.message.text())
        self.type(page, "J2", "abc")
        self.assertFalse(self.panel.go_button.isEnabled())
        self.type(page, "J2", "-70")
        self.assertTrue(self.panel.go_button.isEnabled())
        self.assertIn("1 khớp", self.panel.go_button.text())

    def test_xyz_floor_and_distance_lock_the_button(self):
        page = self.page("xyz")
        for name, text in (("Z", "89"), ("X", "442"), ("Y", "-1008.2")):
            with self.subTest(name=name):
                self.type(page, name, text)
                self.assertFalse(self.panel.go_button.isEnabled())
                self.panel.clear_button.click()
        self.panel.render({**IDLE, "tcp_pos": [POS[0], POS[1], 200.0]})
        self.type(page, "Z", "90")
        self.assertTrue(self.panel.go_button.isEnabled())

    def test_floor_applies_when_z_was_not_typed(self):
        page = self.page("xyz")
        self.panel.render({**IDLE, "tcp_pos": [0.0, -700.0, 80.0]})
        self.type(page, "X", "10")
        self.assertFalse(self.panel.go_button.isEnabled())

    def test_wheel_changes_nothing(self):
        page = self.page("xyz")
        for widget in (*page.boxes.values(), page.speed):
            before = widget.text()
            QApplication.sendEvent(widget, QWheelEvent(QPointF(5, 5), QPointF(5, 5), QPoint(0, 120), QPoint(0, 120),
                                                       Qt.NoButton, Qt.NoModifier, Qt.NoScrollPhase, False))
            self.assertEqual(widget.text(), before)

    def test_clear_and_page_switch_drop_the_numbers(self):
        page = self.page("joint")
        self.type(page, "J1", "5")
        self.panel.clear_button.click()
        self.assertEqual(page.edited(), [])
        self.type(page, "J1", "5")
        self.page("xyz")
        self.page("joint")
        self.assertEqual(page.edited(), [])

    def test_emptied_box_is_untouched_again(self):
        page = self.page("joint")
        self.type(page, "J1", "5")
        page.boxes["J1"].selectAll()
        QTest.keyClick(page.boxes["J1"], Qt.Key_Delete)
        self.assertEqual(page.edited(), [])

    def test_locked_while_anything_owns_the_robot(self):
        self.assertTrue(xyz_buttons_enabled(IDLE))
        self.type(self.page("joint"), "J1", "5")
        for change in ({"app_enabled": False}, {"motion_busy": True}, {"command_owner": "task"}):
            self.panel.render({**IDLE, **change})
            self.assertFalse(self.panel.go_button.isEnabled())
        self.panel.render(IDLE)
        self.assertTrue(self.panel.go_button.isEnabled())


class GoTests(PanelCase):
    def test_joint_target_keeps_the_press_time_angles(self):
        page = self.page("joint")
        self.type(page, "J7", "-160,5")
        ask = self.go()
        self.assertEqual(self.ros.calls, [("joints", JOINTS[:6] + [-160.5], 10.0, JOINTS)])
        self.assertEqual(ask.call_args.args[-1], QMessageBox.No, "the default answer must be No")
        text = ask.call_args.args[2]
        for part in ("J7", "-164.38", "-160.50", "10.0", "không tránh va chạm"):
            self.assertIn(part, text)
        self.assertNotIn("J1", text)

    def test_xyz_target_keeps_the_press_time_pose(self):
        page = self.page("xyz")
        self.type(page, "X", "150")
        self.type(page, "Z", "300")
        text = self.go().call_args.args[2]
        self.assertEqual(self.ros.calls, [("xyz", [150.0, POS[1], 300.0], 20.0, POS, ROT)])
        for part in ("va chạm", "20.0 mm/s"):
            self.assertIn(part, text)
        self.assertLess(text.index("X/Y"), text.index("hạ Z"))

    def test_confirmed_numbers_are_sent_even_if_the_robot_drifts_during_the_dialog(self):
        page = self.page("xyz")
        self.type(page, "X", "150")

        def question(*_):
            self.ros.pose = {"pos": [0.0, 0.0, 500.0], "rot": ROT}
            page.boxes["X"].setText("999")
            return QMessageBox.Yes
        with patch("kr810_gui.ui.manual_panel.QMessageBox.question", side_effect=question):
            self.panel.go_button.click()
        self.assertEqual(self.ros.calls, [("xyz", [150.0, POS[1], POS[2]], 20.0, POS, ROT)])

    def test_no_sends_nothing(self):
        self.type(self.page("joint"), "J1", "5")
        self.go(QMessageBox.No)
        self.assertEqual(self.ros.calls, [])

    def test_missing_pose_sends_nothing(self):
        self.ros.pose = None
        self.type(self.page("xyz"), "X", "150")
        self.assertFalse(self.go().called)
        self.assertEqual(self.ros.calls, [])

    def test_arrival_clears_and_failure_keeps_the_numbers(self):
        page = self.page("joint")
        self.type(page, "J1", "5")
        self.go()
        self.panel.render({**IDLE, "go_to": {"seq": 1, "kind": "joints", "state": "failed", "reason": "KORD"}})
        self.assertEqual(page.edited(), ["J1"])
        self.assertIn("KORD", self.panel.message.text())
        self.go()
        self.panel.render({**IDLE, "go_to": {"seq": 2, "kind": "joints", "state": "done", "reason": ""}})
        self.assertEqual(page.edited(), [])

    def test_a_number_typed_while_moving_is_kept(self):
        page = self.page("joint")
        self.type(page, "J1", "5")
        self.go()
        self.type(page, "J3", "8")
        self.panel.render({**IDLE, "go_to": {"seq": 1, "kind": "joints", "state": "done", "reason": ""}})
        self.assertEqual(page.edited(), ["J3"])

    def test_an_old_outcome_does_not_touch_new_numbers(self):
        done = {**IDLE, "go_to": {"seq": 1, "kind": "joints", "state": "done", "reason": ""}}
        page = self.page("joint")
        self.panel.render(done)
        self.type(page, "J1", "5")
        self.panel.render(done)
        self.assertEqual(page.edited(), ["J1"])

    def test_refusal_is_shown(self):
        self.ros.answer = (False, "đang có tác vụ khác")
        self.type(self.page("joint"), "J1", "5")
        self.go()
        self.assertIn("đang có tác vụ khác", self.panel.message.text())


class JogTests(PanelCase):
    def test_joint_jog_is_press_and_hold(self):
        button = self.page("joint").buttons["J3-"]
        button.pressed.emit()
        self.assertEqual(self.ros.calls, [("jog", 2, -10.0)])
        button.setDown(True)
        self.panel.keepalive_tick()
        self.assertEqual(self.ros.keepalives, [("jog", 2)])
        button.setDown(False)   # release missed by Qt: the keep-alive must stop the jog
        self.panel.keepalive_tick()
        self.assertEqual(self.ros.keepalives, [("jog", 2)])
        self.assertEqual(self.ros.stops, 1)

    def test_cartesian_jog_uses_the_speed_box(self):
        page = self.page("xyz")
        page.speed.setValue(30.0)
        button = page.buttons["Y-"]
        button.pressed.emit()
        self.assertEqual(self.ros.calls, [("jog_linear", 1, -30.0)])
        button.setDown(True)
        self.panel.keepalive_tick()
        self.assertEqual(self.ros.keepalives, [("jog_linear", 1)])
        button.setDown(False)
        button.released.emit()
        self.assertEqual(self.ros.stops, 1)

    def test_a_held_button_is_never_disabled_by_its_own_jog(self):
        button = self.page("xyz").buttons["X+"]
        button.pressed.emit()
        self.panel.render({**IDLE, "motion_busy": True, "command_owner": "jog"})
        self.assertTrue(button.isEnabled())

    def test_release_without_a_jog_sends_no_stop(self):
        page = self.page("xyz")
        self.panel.mode_buttons["step"].click()
        page.buttons["X+"].released.emit()
        self.assertEqual(self.ros.stops, 0)

    def test_focus_loss_and_page_switch_stop_a_held_jog(self):
        self.panel.stop_jog_if_active()
        self.assertEqual(self.ros.stops, 0)
        self.page("joint").buttons["J1+"].pressed.emit()
        self.panel.stop_jog_if_active()
        self.assertEqual(self.ros.stops, 1)
        self.panel.pages["joint"].buttons["J1+"].pressed.emit()
        self.page("xyz")
        self.assertEqual(self.ros.stops, 2)

    def test_step_mode_sends_one_linear_step_and_waits_for_idle(self):
        page = self.page("xyz")
        self.panel.mode_buttons["step"].click()
        self.panel.step_buttons["10"].click()
        page.buttons["Z-"].pressed.emit()
        self.assertEqual(self.ros.calls, [], "step mode must not jog")
        page.buttons["Z-"].click()
        step = ("step", dict(dx_mm=0.0, dy_mm=0.0, dz_mm=-10.0, speed_mm_s=20.0, mode="linear"))
        self.assertEqual(self.ros.calls, [step])
        page.buttons["Z-"].click()
        self.assertEqual(self.ros.calls, [step], "double click sent a second step")
        self.panel.render({**IDLE, "command_owner": "manual"})
        self.assertFalse(page.buttons["X+"].isEnabled())
        self.panel.render(IDLE)
        self.assertTrue(page.buttons["X+"].isEnabled())

    def test_hold_mode_click_never_steps(self):
        page = self.page("xyz")
        page.buttons["X+"].click()
        self.assertEqual([c[0] for c in self.ros.calls], ["jog_linear"])
        self.assertEqual(self.ros.stops, 1)

    def test_stop_button_always_stops(self):
        self.panel.stop_button.click()
        self.assertEqual(self.ros.stops, 1)


if __name__ == "__main__":
    unittest.main()
