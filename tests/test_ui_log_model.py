import unittest

from kr810_gui.ui.log_model import LogModel, classify


class ClassifyTests(unittest.TestCase):
    def test_levels(self):
        cases = {
            "✓ Đã nạp mô hình KR810 đi kèm": "ok",
            "Phase 1 Forward A -> B aborted during STEP_2_DESCEND_A: task aborted": "warn",
            "ABORT TASK requested: next task steps are blocked.": "warn",
            "Phase 1 rejected: APP is disabled": "error",
            "✗ Tạo bản mô hình thất bại: boom": "error",
            "Không lưu được file điểm dạy: denied": "error",
            "3D: RuntimeError: VTK/OpenGL viewer is not available": "warn",
            "Application motion commands ENABLED": "info",
            "Yêu cầu chu trình A → B (chạy ngay)": "info",
        }
        for text, level in cases.items():
            with self.subTest(text=text):
                self.assertEqual(classify(text), level)


class LogModelTests(unittest.TestCase):
    def test_multiline_entry_keeps_full_text_and_shows_first_line(self):
        model = LogModel()
        entry = model.add("3D: failed\n/path/a: error\n/path/b: error", when=0.0)
        self.assertEqual(entry.first_line, "3D: failed")
        self.assertEqual(entry.extra_lines, 2)
        self.assertIn("/path/b", entry.text)

    def test_issue_filter_keeps_all_entries(self):
        model = LogModel()
        model.add("Application motion commands ENABLED", when=0.0)
        model.add("Phase 1 rejected: APP is disabled", when=1.0)
        model.add("ABORT TASK requested", when=2.0)
        self.assertEqual(len(model.visible("all")), 3)
        self.assertEqual([e.level for e in model.visible("issues")], ["error", "warn"])
        self.assertEqual(model.counts()["error"], 1)

    def test_cap_drops_oldest(self):
        model = LogModel(max_entries=3)
        for index in range(5):
            model.add(f"line {index}", when=float(index))
        self.assertEqual([e.text for e in model.visible("all")], ["line 2", "line 3", "line 4"])

    def test_clear(self):
        model = LogModel()
        model.add("x", when=0.0)
        model.clear()
        self.assertEqual(model.visible("all"), [])


if __name__ == "__main__":
    unittest.main()


class LogPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication
        cls.qt_app = QApplication.instance() or QApplication([])

    def make(self):
        from kr810_gui.ui.log_panel import LogPanel
        panel = LogPanel()
        panel.add("Application motion commands ENABLED", when=0.0)
        panel.add("Phase 1 rejected: APP is disabled", when=1.0)
        panel.add("3D: failed\n/very/long/path: error", when=2.0)
        return panel

    def test_filter_shows_only_issues_and_back(self):
        panel = self.make()
        panel.set_filter("issues")
        text = panel.view.toPlainText()
        self.assertIn("rejected", text)
        self.assertNotIn("ENABLED", text)
        panel.set_filter("all")
        self.assertIn("ENABLED", panel.view.toPlainText())

    def test_multiline_shows_first_line_with_count(self):
        panel = self.make()
        text = panel.view.toPlainText()
        self.assertIn("3D: failed", text)
        self.assertNotIn("/very/long/path", text)
        self.assertIn("+1 dòng", text)

    def test_issue_counter_and_clear(self):
        panel = self.make()
        self.assertIn("2", panel.filter_buttons["issues"].text())
        self.assertIn("&&", panel.filter_buttons["issues"].text())
        panel.clear()
        self.assertEqual(panel.view.toPlainText().strip(), "")

    def test_view_is_capped_like_the_model(self):
        from kr810_gui.ui.log_panel import LogPanel
        panel = LogPanel(max_entries=5)
        for index in range(12):
            panel.add(f"line {index}", when=float(index))
        self.assertLessEqual(panel.view.document().blockCount(), 5)
        self.assertIn("line 11", panel.view.toPlainText())

    def test_collapse_keeps_latest_line_visible(self):
        panel = self.make()
        panel.set_collapsed(True)
        self.assertTrue(panel.view.isHidden())
        self.assertIn("3D: failed", panel.latest.full_text())
        panel.set_collapsed(False)
        self.assertFalse(panel.view.isHidden())


class ExpandableEntryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication
        cls.qt_app = QApplication.instance() or QApplication([])

    def test_entries_get_stable_ids(self):
        model = LogModel(max_entries=2)
        ids = [model.add(f"x{i}", when=0.0).id for i in range(3)]
        self.assertEqual(ids, sorted(set(ids)))

    def test_toggle_shows_and_hides_all_lines(self):
        from PySide6.QtWidgets import QTextBrowser
        from kr810_gui.ui.log_panel import LogPanel
        panel = LogPanel()
        entry = panel.add("3D: failed\n/path/one: err\n/path/two: err", when=0.0)
        self.assertIsInstance(panel.view, QTextBrowser)
        self.assertFalse(panel.view.openLinks())
        self.assertIn(f"entry:{entry.id}", panel.view.toHtml())
        panel.toggle_entry(entry.id)
        self.assertIn("/path/two", panel.view.toPlainText())
        self.assertIn(entry.id, panel.expanded_ids())
        panel.set_filter("issues")
        panel.set_filter("all")
        self.assertIn("/path/two", panel.view.toPlainText())
        panel.toggle_entry(entry.id)
        self.assertNotIn("/path/two", panel.view.toPlainText())

    def test_clicking_the_link_toggles(self):
        from PySide6.QtCore import QUrl
        from kr810_gui.ui.log_panel import LogPanel
        panel = LogPanel()
        entry = panel.add("a\nb", when=0.0)
        panel.view.anchorClicked.emit(QUrl(f"entry:{entry.id}"))
        self.assertIn(entry.id, panel.expanded_ids())

    def test_unknown_or_dropped_ids_are_ignored(self):
        from kr810_gui.ui.log_panel import LogPanel
        panel = LogPanel(max_entries=1)
        first = panel.add("a\nb", when=0.0)
        panel.add("c", when=1.0)
        panel.toggle_entry(first.id)
        panel.toggle_entry(99999)
        self.assertNotIn("a", panel.view.toPlainText().split())
