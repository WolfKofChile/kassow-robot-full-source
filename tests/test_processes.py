"""Pure process-list modules: list safety rules, files, tray choice, cell memory (temp dirs only)."""

import tempfile
import unittest
from pathlib import Path

from kr810_gui.mqtt.flow_config import MqttFlowConfig
from kr810_gui.processes.cell_state import CellState
from kr810_gui.processes.files import DataFileError
from kr810_gui.processes.model import (Process, check_process, default_processes, from_dict, full_steps, new_step,
                                       step_title)
from kr810_gui.processes.store import ProcessStore
from kr810_gui.processes.tray import Tray, choose_slots

ROUTE = MqttFlowConfig("MASTER", "CONVOFF", "MASTER", "CONVON")


def pose(x=0.0, y=0.0, z=100.0, rx=180.0):
    return {"joints": [0.0] * 7, "tcp": {"pos": [x, y, z], "rot": [rx, 0.0, 0.0]}}


def proc(*steps, kind="normal", points=None):
    out = []
    for step in steps:
        name, _, point = step.partition(":")
        out.append(new_step(name, point))
    return Process("t", kind, out, points or {})


def texts(process, slots=2):
    return [str(i) for i in check_process(process, slots)]


class ModelTests(unittest.TestCase):
    P = {"A": pose(z=100.0), "A1": pose(z=200.0), "B": pose(x=300.0, z=100.0)}

    def test_default_lists_are_valid_with_their_fixed_steps(self):
        export, import_ = default_processes()
        self.assertEqual([s["type"] for s in full_steps(export)],
                         ["open_gripper", "send_code", "camera_pick", "tray_place", "home", "run_belt"])
        self.assertEqual([s["type"] for s in full_steps(import_)],
                         ["open_gripper", "send_code", "camera_mold", "tray_take", "mold_drop", "home", "run_belt"])
        self.assertEqual(texts(export), [])
        self.assertEqual(texts(import_), [])
        self.assertEqual([s["type"] for s in full_steps(proc("home"))], ["open_gripper", "home"])

    def test_fixed_steps_say_the_tray_comes_out_and_goes_back(self):
        export, _import = default_processes()
        steps = full_steps(export)
        self.assertEqual(step_title(steps[1]), "Gửi lệnh lấy khuôn, chờ cảm biến")
        self.assertEqual(step_title(steps[-1]), "Trả khuôn, cho băng tải chạy")

    def test_rule1_movejoint_after_a_low_position_needs_a_lift(self):
        for moves in (("point_joint:B",), ("home",), ("camera_pick",), ("tray_take",)):
            with self.subTest(moves=moves):
                bad = texts(proc("point_linear:A", *moves, "home", points=self.P))
                self.assertTrue(any("Nâng lên" in t and t.startswith("Bước 3") for t in bad), bad)
        self.assertEqual(texts(proc("point_linear:A", "lift", "home", points=self.P)), [])
        # straight up to a point right above is as good as a lift; sideways is not
        self.assertEqual(texts(proc("point_linear:A", "close_gripper", "point_linear:A1", "open_gripper", "lift",
                                    "home", points=self.P)), [])
        self.assertTrue(texts(proc("point_linear:A", "point_linear:B", "home", points=self.P)))

    def test_rule1_lone_gripper_step_away_from_home(self):
        self.assertTrue(any("gripper" in t for t in texts(proc("point_joint:A", "close_gripper", "point_joint:B",
                                                               "open_gripper", "home", points=self.P))))
        side = texts(proc("point_joint:A", "close_gripper", "point_linear:B", "open_gripper", "lift", "home",
                          points=self.P))
        self.assertTrue(any(t.startswith("Bước 4") for t in side), side)
        self.assertEqual(texts(proc("home", "close_gripper", "open_gripper", "point_joint:A", "home",
                                    points=self.P)), [])

    def test_rules_2_to_5_holding(self):
        for step in ("camera_pick", "camera_mold", "tray_take"):
            self.assertTrue(any("đang cầm vật" in t for t in texts(proc("camera_pick", step, "tray_place", "home"))))
        for step in ("tray_place", "mold_drop"):
            self.assertTrue(any("chưa cầm vật" in t for t in texts(proc(step, "home"))))
        self.assertTrue(any("Camera tìm khuôn" in t for t in texts(proc("tray_take", "mold_drop", "home"))))
        twice = texts(proc("camera_mold", "tray_take", "mold_drop", "tray_take", "mold_drop", "home"))
        self.assertEqual(len([t for t in twice if "Camera tìm khuôn" in t]), 1)     # the mold is full now
        self.assertTrue(any("vẫn cầm vật" in t for t in texts(proc("camera_pick", "home"))))

    def test_rules_6_and_7(self):
        self.assertTrue(any("HOME" in t for t in texts(proc("point_joint:A", points=self.P))))
        self.assertTrue(texts(proc()))
        self.assertTrue(any("chưa dạy" in t for t in texts(proc("point_joint:Z", "home"))))
        self.assertTrue(any("khay" in t for t in texts(proc("camera_pick", "tray_place", "home"), slots=0)))

    def test_malformed_lists_are_refused_not_repaired(self):
        good = {"kind": "normal", "steps": [{"type": "wait", "seconds": 1.0}], "points": {"A": pose()}}
        self.assertEqual(from_dict("a", good).steps[0]["seconds"], 1.0)
        for bad in ({}, {"kind": "x", "steps": []}, dict(good, steps=[{"type": "run_belt"}]),
                    dict(good, steps=[{"type": "wait", "seconds": float("nan")}]),
                    dict(good, steps=[{"type": "wait", "seconds": True}]),
                    dict(good, steps=[{"type": "lift", "mm": 301.0}]), dict(good, points={"A": {"joints": [0] * 6}})):
            with self.subTest(bad=bad), self.assertRaises(DataFileError):
                from_dict("a", bad)

    def test_titles(self):
        self.assertEqual(step_title({"type": "wait", "seconds": 1.5}), "Chờ 1.5 giây")
        self.assertEqual(step_title(new_step("tray_place"), "K3"), "Đặt vào khay K3")


class FileTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)

    def test_store_round_trip_duplicate_delete(self):
        store = ProcessStore(self.dir / "processes")
        store.ensure_defaults()
        self.assertEqual(store.names(), ["Nhập hàng", "Xuất hàng"])
        p = proc("point_joint:A", "home", points={"A": pose()})
        p.name = "Thử"
        store.save(p)
        self.assertEqual(store.load("Thử"), p)
        copy = store.duplicate(p)
        self.assertEqual(copy.name, "Thử (bản sao)")
        self.assertEqual(store.load(copy.name).points, p.points)
        store.delete("Thử")
        self.assertFalse(store.exists("Thử"))
        self.assertEqual(len(list((self.dir / "processes" / "deleted").iterdir())), 1)
        store.delete("Nhập hàng")
        store.ensure_defaults()
        self.assertFalse(store.exists("Nhập hàng"))     # a deleted ready-made list stays deleted
        for bad in ("", "a/b", "../x", ".x", "x" * 41):
            with self.subTest(bad=bad), self.assertRaises(DataFileError):
                store.load(bad)

    def test_corrupt_list_and_tray_report_a_reason(self):
        store = ProcessStore(self.dir)
        (self.dir / "x.json").write_text("{", encoding="utf-8")
        with self.assertRaises(DataFileError):
            store.load("x")
        (self.dir / "tray.json").write_text('{"slots": {"K1": {}}}', encoding="utf-8")
        tray = Tray(self.dir / "tray.json")
        self.assertIn("K1", tray.error)
        with self.assertRaises(DataFileError):
            tray.set_slot("K2", pose(), pose(z=200.0))
        self.assertIn('"K1"', (self.dir / "tray.json").read_text())     # untouched

    def test_tray_slots(self):
        tray = Tray(self.dir / "tray.json")
        self.assertEqual(tray.next_name(), "K1")
        tray.set_slot("K1", pose(z=100.0), pose(z=200.0))
        tray.set_slot("K2", pose(x=80.0), pose(x=80.0, z=200.0))
        with self.assertRaises(DataFileError):
            tray.set_slot("K3", pose(), pose(x=50.0, z=200.0))      # not straight above
        self.assertEqual(list(Tray(self.dir / "tray.json").slots), ["K1", "K2"])
        tray.delete_slot("K1")
        self.assertEqual(tray.next_name(), "K1")

    def test_cell_state_survives_a_restart(self):
        path = self.dir / "cell_state.json"
        cell = CellState(path)
        self.assertIsNone(cell.holding)
        self.assertEqual(cell.set_holding("Camera gắp vật"), "")
        self.assertEqual(cell.set_slot("K1", "full"), "")
        again = CellState(path)
        self.assertEqual(again.holding["by"], "Camera gắp vật")
        self.assertEqual(again.slots(), {"K1": "full"})
        self.assertEqual(again.clear_holding(), "")
        self.assertIsNone(CellState(path).holding)

    def test_cell_state_unwritable_or_corrupt(self):
        (self.dir / "f").write_text("x")
        cell = CellState(self.dir / "f" / "cell_state.json")    # parent is a file
        self.assertTrue(cell.check_writable() or cell.error)
        path = self.dir / "cell_state.json"
        for bad in ("{", "[]", '{"slots": {}}', '{"slots": {"K1": "x"}, "holding": null}'):
            path.write_text(bad)
            cell = CellState(path)
            self.assertTrue(cell.error, bad)
            self.assertTrue(cell.set_slot("K1", "full"))
            self.assertEqual(path.read_text(), bad)


class SlotChoiceTests(unittest.TestCase):
    def test_first_empty_first_full_and_unknown(self):
        place = [new_step("tray_place")]
        take = [new_step("tray_take")]
        states = {"K1": "unknown", "K2": "full", "K3": "empty"}
        names = ["K1", "K2", "K3", "K4"]
        self.assertEqual(choose_slots(place, names, states), ({1: "K3"}, ""))
        self.assertEqual(choose_slots(take, names, states), ({1: "K2"}, ""))
        chosen, reason = choose_slots(place + place, names, states)
        self.assertIsNone(chosen)
        self.assertIn("ô khay trống", reason)
        self.assertIn("K4", reason)


if __name__ == "__main__":
    unittest.main()
