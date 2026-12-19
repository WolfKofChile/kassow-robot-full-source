"""Vận hành / Quy trình / Kho panels on the real ProcessControl of the offline backend (no robot, temp files)."""

from types import SimpleNamespace
from unittest.mock import patch
import unittest

from PySide6.QtWidgets import QApplication, QInputDialog, QMessageBox, QWidget

from kr810_gui.processes.model import Process, new_step
from kr810_gui.ui.process_editor import ProcessEditor
from kr810_gui.ui.run_panel import RunPanel
from kr810_gui.ui.warehouse_panel import WarehousePanel
from tests.test_process_offline import WAREHOUSE, ProcessTestCase, slot

ASK = "PySide6.QtWidgets.QMessageBox.question"


class PanelTestCase(ProcessTestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt_app = QApplication.instance() or QApplication([])

    def setUp(self):
        super().setUp()
        self.backend.camera_pick_worker_info = lambda: {"state": "ready", "detail": ""}

    def status(self, **kw):
        return {**self.backend._status_dict(), **kw}


class RunPanelTests(PanelTestCase):
    def setUp(self):
        super().setUp()
        self.dirty = set()
        self.panel = RunPanel(self.backend, is_dirty=lambda name: name in self.dirty)
        self.panel.side_buttons["R"].click()
        self.panel.cell_number.setValue(70)
        self.panel.render(self.status())

    def test_footer_is_pinned_and_defaults_are_slow(self):
        p = self.panel
        self.assertFalse(p.scroll.isAncestorOf(p.start_button))
        self.assertEqual(p.speeds(), {"joint_deg_s": 10.0, "linear_mm_s": 20.0, "descent_mm_s": 10.0})
        self.assertEqual(p.start_button.text(), "XUẤT HÀNG   ô GR70")
        self.assertTrue(p.start_button.isEnabled())
        self.assertIn("K2", p.tray_hint.text())

    def test_confirmation_lists_the_commands_and_defaults_to_no(self):
        with patch(ASK, return_value=QMessageBox.No) as ask, \
                patch.object(self.backend.processes, "start") as start:
            self.panel.start_button.click()
        _parent, title, text, _buttons, default = ask.call_args.args
        self.assertEqual(default, QMessageBox.No)
        self.assertIn("ô GR70", title)
        ends = ("Bắt đầu: app gửi 0720GR700000 (lấy khuôn).",
                "Xong việc: gửi 0000GR700000 (RFID) rồi 07100000GR70 (trả khuôn), rồi CONVON.")
        for part in ("K2", "tự chạy", "Gripper sẽ MỞ", "10°/s") + ends:
            self.assertIn(part, text)
        self.panel.kind_buttons["import"].click()
        with patch(ASK, return_value=QMessageBox.No) as ask:
            self.panel.start(now=False)
        for part in ends:
            self.assertIn(part, ask.call_args.args[2])
        start.assert_not_called()
        self.assertEqual(self.sent("kho/lenh"), [])

    def test_yes_starts_exactly_the_confirmed_plan(self):
        with patch(ASK, return_value=QMessageBox.Yes), \
                patch.object(self.backend.processes, "start", return_value=(True, "")) as start:
            self.panel.start_button.click()
            self.panel.now_button.click()
        first, second = (call.args[0] for call in start.call_args_list)
        self.assertEqual((first.now, first.messages, first.cell), (False, (("0720GR700000", "export"),), ("R", 70)))
        self.assertEqual((second.now, second.messages, second.cell_name), (True, (), ""))

    def test_now_says_nothing_is_sent(self):
        with patch(ASK, return_value=QMessageBox.No) as ask:
            self.panel.now_button.click()
        self.assertIn("Không gửi lệnh kho", ask.call_args.args[2])
        self.assertIn("lệnh kho", self.panel.now_button.toolTip())

    def test_a_refused_gate_never_asks(self):
        self.backend.set_app_enabled(False)
        with patch(ASK) as ask:
            self.panel.start(now=False)
        ask.assert_not_called()
        self.assertIn("ĐIỀU KHIỂN", self.panel.hint.text())

    def test_buttons_are_locked_when_the_run_is_impossible(self):
        p = self.panel
        for change in ({"app_enabled": False}, {"process_state": "QT_3_HOME"}, {"process_state": "ERROR"},
                       {"cell": {"holding": {"by": "x"}, "slots": {}}}, {"command_owner": "manual"}):
            with self.subTest(change):
                p.render(self.status(**change))
                self.assertFalse(p.start_button.isEnabled())
                self.assertFalse(p.now_button.isEnabled())
        self.dirty.add("Xuất hàng")
        p.render(self.status())
        self.assertFalse(p.start_button.isEnabled())
        self.assertIn("chưa lưu", p.hint.text())

    def test_invalid_list_names_the_wrong_step(self):
        self.backend.processes.store.save(Process("Xuất hàng", "export", [new_step("tray_place"), new_step("home")]))
        self.panel._changed()
        self.assertFalse(self.panel.start_button.isEnabled())
        self.assertIn("Bước 3", self.panel.hint.text())

    def test_fault_puts_reset_first_with_instructions(self):
        p = self.panel
        p.render(self.status(process_state="ABORTED"))
        self.assertTrue(p.start_button.isHidden())
        self.assertEqual(p.reset_button.property("variant"), "reset")
        self.assertIn("nâng tay lên", p.hint.text())
        p.render(self.status())
        self.assertFalse(p.start_button.isHidden())

    def test_kinds_have_their_own_lists(self):
        self.backend.processes.save(Process("Thử", "normal", [new_step("home")]))
        p = self.panel
        p.kind_buttons["normal"].click()
        self.assertEqual([p.list_box.itemText(i) for i in range(p.list_box.count())], ["Thử"])
        self.assertTrue(p.cell_number.isHidden())
        self.assertTrue(p.messages_label.isHidden())
        self.assertTrue(p.now_button.isHidden())
        self.assertEqual(p.start_button.text(), "CHẠY  Thử")
        p.select("Nhập hàng")
        self.assertEqual((p.kind(), p.list_box.currentText()), ("import", "Nhập hàng"))

    def test_warehouse_mode_needs_no_cell(self):
        self.backend.processes.save_warehouse({**WAREHOUSE, "mode": "warehouse"})
        self.panel.refresh_lists()
        self.assertTrue(self.panel.cell_number.isHidden())
        self.assertTrue(self.panel.start_button.isEnabled())
        self.assertEqual(self.panel.start_button.text(), "XUẤT HÀNG")
        with patch(ASK, return_value=QMessageBox.No) as ask:
            self.panel.start_button.click()
        self.assertIn("kho MỚI gửi lệnh", ask.call_args.args[2])

    def test_cell_row_shows_only_for_export_import_in_app_mode(self):
        p = self.panel
        for kind in ("export", "import"):
            p.kind_buttons[kind].click()
            self.assertFalse(p.cell_number.isHidden(), kind)
            self.assertFalse(p.station_button.isHidden(), kind)
        p.kind_buttons["normal"].click()
        self.assertTrue(p.cell_number.isHidden())
        self.assertTrue(p.side_buttons["L"].isHidden())

    def test_cell_row_previews_the_exact_messages(self):
        p = self.panel
        p.kind_buttons["import"].click()
        self.assertEqual(p.cell_name.text(), "GR70")
        self.assertEqual(p.messages_label.text(), "Đầu: 0720GR700000 · Xong: 0000GR700000 → 07100000GR70")
        self.assertIn("ô GR70", p.start_button.text())
        p.side_buttons["L"].click()
        p.cell_number.setValue(5)
        self.assertEqual(p.cell_name.text(), "GL05")
        self.assertEqual(p.messages_label.text(), "Đầu: 0720GL050000 · Xong: 0000GL050000 → 07100000GL05")
        self.assertEqual(p.cell_choice(), ("L", 5))
        p.kind_buttons["export"].click()
        self.assertEqual(p.messages_label.text(), "Đầu: 0720GL050000 · Xong: 0000GL050000 → 07100000GL05")

    def test_cell_picker_opens_on_the_last_cell(self):
        self.backend.processes._remember_cell(("L", 5))
        p = RunPanel(self.backend)
        self.assertEqual(p.cell_choice(), ("L", 5))
        self.assertTrue(p.side_buttons["L"].isChecked())

    def test_station_button_opens_the_warehouse_settings(self):
        opened = []
        p = RunPanel(self.backend, open_warehouse=lambda: opened.append(1))
        p.station_button.click()
        self.assertEqual(opened, [1])

    def test_damaged_warehouse_settings_are_shown(self):
        self.backend.processes.warehouse_error = "chữ trạm phải là một chữ cái A–Z"
        self.panel.refresh_lists()
        self.assertIn("chữ trạm", self.panel.messages_label.text())

    def test_slot_click_without_a_choice_changes_nothing(self):
        with patch.object(QMessageBox, "exec", lambda box: 0):
            self.panel.slot_buttons["K1"].click()
        self.assertEqual(self.backend.processes.cell.slots()["K1"], "full")


class EditorTests(PanelTestCase):
    def setUp(self):
        super().setUp()
        self.saved = []
        self.editor = ProcessEditor(self.backend, on_saved=self.saved.append)
        self.editor.open("Xuất hàng")

    def types(self):
        return [s["type"] for s in self.editor.process.steps]

    def test_edit_marks_dirty_and_only_save_writes(self):
        e = self.editor
        self.assertFalse(e.dirty())
        e.add_step("wait")
        self.assertEqual(self.types(), ["camera_pick", "tray_place", "wait", "home"])
        self.assertTrue(e.dirty("Xuất hàng"))
        self.assertEqual(len(self.backend.processes.load("Xuất hàng")[0].steps), 3)
        e.save()
        self.assertFalse(e.dirty())
        self.assertEqual(len(self.backend.processes.load("Xuất hàng")[0].steps), 4)
        self.assertEqual(self.saved, ["Xuất hàng"])

    def test_wrong_order_is_pointed_out(self):
        e = self.editor
        e.move_step(1, 1)
        self.assertEqual(self.types(), ["camera_pick", "home", "tray_place"])
        self.assertFalse(e.issue.isHidden())
        self.assertIn("Về HOME", e.issue.text())

    def test_switching_lists_keeps_unsaved_edits_unless_confirmed(self):
        e = self.editor
        e.delete_step(0)
        with patch(ASK, return_value=QMessageBox.No):
            e.open("Nhập hàng")
        self.assertEqual(e.process.name, "Xuất hàng")
        self.assertEqual(e.box.currentText(), "Xuất hàng")
        with patch(ASK, return_value=QMessageBox.Yes):
            e.open("Nhập hàng")
        self.assertEqual(e.process.name, "Nhập hàng")

    def test_new_list(self):
        with patch.object(QInputDialog, "getText", return_value=("Thử điểm", True)), \
                patch.object(QInputDialog, "getItem", return_value=("Thường", True)):
            self.editor.new()
        self.assertEqual((self.editor.process.name, self.editor.process.kind), ("Thử điểm", "normal"))
        with patch.object(QInputDialog, "getText", return_value=("a/b", True)):
            self.editor.new()
        self.assertIn("không được có", self.editor.message.text())

    def test_points_are_taught_renamed_and_protected(self):
        e = self.editor
        pose = slot(200.0)["grip"]
        with patch.object(self.backend.processes, "capture_pose", return_value=(pose, "")), \
                patch.object(QInputDialog, "getText", return_value=("P1", True)):
            e.save_point()
        with patch.object(QInputDialog, "getItem", return_value=("P1", True)):
            e.add_step("point_joint")
        with patch(ASK, return_value=QMessageBox.Yes):
            e.delete_point("P1")
        self.assertIn("P1", e.process.points)
        with patch.object(QInputDialog, "getText", return_value=("P2", True)):
            e.rename_point("P1")
        self.assertIn("P2", [s.get("point") for s in e.process.steps])
        with patch.object(self.backend.processes, "capture_pose", return_value=(None, "robot chưa đứng yên")), \
                patch.object(QInputDialog, "getText", return_value=("P3", True)):
            e.save_point()
        self.assertNotIn("P3", e.process.points)

    def test_robot_motion_asks_first(self):
        p = self.backend.processes
        for call, target in ((lambda: self.editor.save_slot(), "teach_slot"),
                             (lambda: self.editor.save_slot("K1"), "teach_slot"),
                             (lambda: self.editor.test_slot("K1"), "test_slot"),
                             (lambda: self.editor.test_slot("K1", "take"), "test_slot")):
            with patch(ASK, return_value=QMessageBox.No) as ask, patch.object(p, target) as command:
                call()
                self.assertEqual(ask.call_args.args[-1], QMessageBox.No)
                command.assert_not_called()

    def test_tray_grip_is_taught_after_a_confirmation_with_the_offset(self):
        p = self.backend.processes
        with patch.object(p, "take_offset_preview", return_value=(None, "bấm Đóng gripper trước")), \
                patch(ASK) as ask:
            self.editor.teach_tray_grip("K1")
            ask.assert_not_called()
        self.assertIn("Đóng gripper", self.editor.message.text())
        with patch.object(p, "take_offset_preview", return_value=(-4.5, "")), \
                patch(ASK, return_value=QMessageBox.No) as ask, patch.object(p, "teach_take_offset") as teach:
            self.editor.teach_tray_grip("K1")
            self.assertIn("-4.50 mm", ask.call_args.args[2])
            teach.assert_not_called()
        with patch.object(p, "take_offset_preview", return_value=(-4.5, "")), \
                patch(ASK, return_value=QMessageBox.Yes), \
                patch.object(p, "teach_take_offset", return_value=(True, "")) as teach:
            self.editor.teach_tray_grip("K1")
            teach.assert_called_once_with("K1", expected=-4.5)

    def test_locked_while_a_run_is_active(self):
        self.editor.render(self.status(process_state="MQTT_WAIT_CONVOFF"))
        self.assertFalse(self.editor.body.isEnabled())
        self.assertFalse(self.editor.save_button.isEnabled())
        self.editor.render(self.status())
        self.assertTrue(self.editor.body.isEnabled())

    def test_fits_the_tab_width(self):
        from kr810_gui.ui.theme import STYLE_SHEET
        self.editor.setStyleSheet(STYLE_SHEET)
        self.editor.selected = ("step", 0)
        self.editor.add_box.show()
        self.editor.rebuild()
        self.assertLessEqual(self.editor.minimumSizeHint().width(), 376)
        self.assertLessEqual(RunPanel(self.backend).footer.minimumSizeHint().width(), 392)


class WarehousePanelTests(PanelTestCase):
    def setUp(self):
        super().setUp()
        self.parent_widget = QWidget()      # kept alive: the card is owned by it

    def test_shows_the_saved_settings(self):
        panel = WarehousePanel(self.backend, self.parent_widget)
        self.assertEqual(panel.values(), {"mode": "app", "topic": "kho/lenh", "wait_sec": 180.0,
                                          "station_letter": "G", "station_number": 7})
        self.assertTrue(panel.mode_buttons["app"].isChecked())

    def test_saves_and_uppercases_the_letter(self):
        saved = []
        panel = WarehousePanel(self.backend, self.parent_widget, on_saved=lambda: saved.append(1))
        panel.letter.setText("h")
        panel.station.setValue(3)
        panel.topic.setText("MASTER")
        panel.save()
        w = self.backend.processes.warehouse
        self.assertEqual((w.station_letter, w.station_number, w.topic), ("H", 3, "MASTER"))
        self.assertEqual(panel.letter.text(), "H")
        self.assertIn("Đã lưu", panel.message.text())
        self.assertEqual(saved, [1])

    def test_shows_why_it_did_not_save(self):
        panel = WarehousePanel(self.backend, self.parent_widget)
        panel.letter.setText("1")
        panel.save()
        self.assertIn("Chưa lưu", panel.message.text())
        self.assertIn("chữ trạm", panel.message.text())
        panel.letter.setText("G")
        panel.topic.setText("")
        panel.save()
        self.assertIn("Topic gửi lệnh", panel.message.text())
        self.assertEqual(self.backend.processes.warehouse.topic, "kho/lenh")


class ImportHeightTests(PanelTestCase):
    def test_heights_follow_the_tray_grip(self):
        b = self.backend
        h = b.camera_mold_heights()
        self.assertEqual((h["grip_z"], h["offset"], h["predicted"], h["touch_z"], h["release_z"]),
                         (95.0, 0.0, 95.0, 95.0, 98.0))
        self.assertEqual((h["low"], h["reason"]), (90.0, ""))
        self.assertFalse(b.camera_import_save_touch()[0])   # the robot stands at HOME, far above

    def test_steps_stay_between_predicted_and_approach(self):
        b = self.backend
        b._go_to_path_check = lambda joints, deltas: SimpleNamespace(ok=True, reason="", near_singular=False)
        self.assertFalse(b.camera_mold_step_height(5.0)[0])         # more than one step
        ok, reason = b.camera_mold_step_height(-1.0)                # at HOME, above the allowed range
        self.assertFalse(ok)
        self.assertIn("ngoài khoảng", reason)
        self.assertEqual(self.motions(), 0)

    def test_card_shows_the_heights_and_asks_before_the_trial(self):
        from kr810_gui.ui.import_height_card import ImportHeightCard
        card = ImportHeightCard(self.backend)
        card.render({"tcp_pos": [1.0, 2.0, 101.0]}, True, True)
        self.assertEqual(card.values["predicted"].text(), "95.0 mm")
        self.assertEqual(card.values["offset"].text(), "+0.0 mm")
        self.assertEqual(card.values["current"].text(), "101.0 mm")
        self.assertTrue(card.trial_button.isEnabled())
        with patch(ASK, return_value=QMessageBox.No) as ask, \
                patch.object(self.backend.processes, "import_trial") as trial:
            card.trial()
            self.assertIsNotNone(ask.call_args, card.message.text())
            self.assertIn("vẫn cầm vật", ask.call_args.args[2])
            self.assertIn("Z 105.0", ask.call_args.args[2])
            trial.assert_not_called()
        with patch(ASK, return_value=QMessageBox.No), \
                patch.object(self.backend, "camera_mold_step_height") as step:
            card.step(-1.0)
            step.assert_not_called()


if __name__ == "__main__":
    unittest.main()
