"""Warehouse settings and the 12-character commands (spec 2026-12-18-warehouse-cell-commands-design.md)."""

import json
import tempfile
import unittest
from pathlib import Path

from kr810_gui.mqtt.flow_config import MqttFlowConfig
from kr810_gui.processes.files import DataFileError
from kr810_gui.processes.warehouse import Warehouse, WarehouseRepository, cell_name, validate_warehouse

ROUTE = MqttFlowConfig("MASTER", "CONVOFF", "MASTER", "CONVON")


class MessageTests(unittest.TestCase):
    def test_fetch_and_return_match_the_warehouse_examples(self):
        w = Warehouse(station_letter="G", station_number=7)
        self.assertEqual(w.fetch_messages("R", 70), (("0720GR700000", "export"),))
        self.assertEqual(w.return_messages("R", 70), (("0000GR700000", "RFID"), ("07100000GR70", "import")))
        self.assertFalse(hasattr(w, "messages"))
        with self.assertRaises(ValueError):
            w.return_messages("R", 0)

    def test_cell_number_is_two_digits_and_checked(self):
        self.assertEqual(cell_name("G", "L", 5), "GL05")
        self.assertEqual(Warehouse(station_letter="A").cell("R", 99), "AR99")
        for side, number in (("R", 0), ("R", 100), ("X", 5), ("R", True), ("r", 5), ("R", 5.5), ("R", "5")):
            with self.subTest(side=side, number=number), self.assertRaises(ValueError):
                cell_name("G", side, number)


class ValidateTests(unittest.TestCase):
    def test_validate_normalizes_the_letter(self):
        w = validate_warehouse({"station_letter": "g", "station_number": 3, "topic": " MASTER "}, ROUTE)
        self.assertEqual((w.station_letter, w.station_number, w.topic), ("G", 3, "MASTER"))
        self.assertEqual(validate_warehouse({}, ROUTE), Warehouse())
        self.assertEqual(Warehouse().to_dict()["station_letter"], "G")

    def test_validate_refuses_bad_settings(self):
        for changes in ({"station_letter": ""}, {"station_letter": "GG"}, {"station_letter": "1"},
                        {"station_letter": "Đ"}, {"station_number": 0}, {"station_number": 10},
                        {"station_number": True}, {"station_number": "7"}, {"topic": "kho/#"},
                        {"wait_sec": 29}, {"wait_sec": 601}, {"wait_sec": float("nan")}, {"mode": "x"}, []):
            with self.subTest(changes=changes), self.assertRaises(DataFileError):
                validate_warehouse(changes, ROUTE)

    def test_refusal_is_in_vietnamese(self):
        with self.assertRaises(DataFileError) as caught:
            validate_warehouse({"topic": "kho/#"}, ROUTE)
        self.assertIn("không được có + hoặc #", str(caught.exception))

    def test_bad_last_cell_falls_back_to_default(self):
        w = validate_warehouse({"last_side": "Q", "last_number": 0}, ROUTE)
        self.assertEqual((w.last_side, w.last_number), ("R", 1))
        w = validate_warehouse({"last_side": "L", "last_number": 5}, ROUTE)
        self.assertEqual((w.last_side, w.last_number), ("L", 5))


class RepositoryTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name) / "warehouse.json"
        self.legacy = Path(self.tmp.name) / "process_codes.json"
        self.repo = WarehouseRepository(self.path, legacy_path=self.legacy)

    def test_missing_files_give_defaults(self):
        self.assertEqual(self.repo.load(ROUTE), Warehouse())

    def test_repository_migrates_only_mode_topic_wait_from_legacy_codes(self):
        self.legacy.write_text(json.dumps({"mode": "app", "topic": "MASTER", "wait_sec": 120, "codes": [
            {"code": "71", "export": "07100000GR70", "import": "0720GR700000"}]}))
        w = self.repo.load(ROUTE)
        self.assertEqual((w.mode, w.topic, w.wait_sec, w.station_letter, w.station_number),
                         ("app", "MASTER", 120.0, "G", 7))
        self.assertTrue(self.legacy.exists())
        self.assertFalse(self.path.exists())

    def test_invalid_legacy_values_are_skipped(self):
        self.legacy.write_text(json.dumps({"mode": "x", "topic": "kho/#", "wait_sec": 5}))
        self.assertEqual(self.repo.load(ROUTE), Warehouse())
        self.legacy.write_text("{not json")
        self.assertEqual(self.repo.load(ROUTE), Warehouse())

    def test_save_refuses_empty_topic_in_app_mode(self):
        with self.assertRaises(DataFileError) as caught:
            self.repo.save({"mode": "app", "topic": ""}, ROUTE)
        self.assertIn("Topic gửi lệnh", str(caught.exception))
        self.assertFalse(self.path.exists())
        self.assertEqual(self.repo.save({"mode": "warehouse", "topic": ""}, ROUTE).mode, "warehouse")

    def test_save_keeps_the_last_cell(self):
        w = self.repo.remember_cell(self.repo.save({"topic": "MASTER"}, ROUTE), "L", 5)
        saved = self.repo.save({"topic": "kho/lenh", "station_number": 8}, ROUTE)
        self.assertEqual((saved.last_side, saved.last_number, w.last_number), ("L", 5, 5))

    def test_remember_cell_persists(self):
        w = self.repo.save({"topic": "MASTER"}, ROUTE)
        self.repo.remember_cell(w, "L", 5)
        loaded = self.repo.load(ROUTE)
        self.assertEqual((loaded.last_side, loaded.last_number, loaded.topic), ("L", 5, "MASTER"))
        with self.assertRaises(ValueError):
            self.repo.remember_cell(w, "R", 0)

    def test_save_overwrites_a_damaged_file(self):
        for damaged in ("{not json", "[]", json.dumps({"station_number": 12}), json.dumps({"wait_sec": "180"})):
            with self.subTest(damaged=damaged):
                self.path.write_text(damaged)
                saved = self.repo.save({"topic": "MASTER", "station_number": 7}, ROUTE)
                self.assertEqual((saved.station_number, saved.last_side, saved.last_number), (7, "R", 1))
                self.assertEqual(self.repo.load(ROUTE), saved)

    def test_damaged_file_raises_data_file_error(self):
        self.path.write_text("{not json")
        with self.assertRaises(DataFileError):
            self.repo.load(ROUTE)
        self.path.write_text(json.dumps({"station_letter": "đ"}))
        with self.assertRaises(DataFileError):
            self.repo.load(ROUTE)


if __name__ == "__main__":
    unittest.main()
