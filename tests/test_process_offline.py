"""EXPORT/IMPORT processes on the production core with the simulated robot, camera and broker (temp files only)."""

import json
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from kr810_gui.application import process_control
from kr810_gui.camera_pick.calibration import load_calibration
from kr810_gui.mqtt.flow_config import MqttFlowConfig
from kr810_gui.offline.backend import OfflineBackend
from kr810_gui.processes.model import Process, new_step
from kr810_gui.runtime.mqtt_flow_config import MqttFlowConfigRepository
from kr810_gui.settings.motion import HOME_JOINTS_DEG
from kr810_gui.settings.process import SPEED_PRESETS
from tests.test_camera_pick_calibration import CAL, write
from tests.test_offline_backend import FakeGui, wait_until

SPEEDS = SPEED_PRESETS[0][1]
IMPORT_GRIP = {"take_offset_mm": 0.0, "taught_slot": "K1", "touch_z_mm": 95.0, "release_z_mm": 98.0,
               "drop_taught_with_offset_mm": 0.0, "mold_grip_z_mm": 95.0}
HOME_TCP = {"pos": [450.0, 0.0, 600.0], "rot": [180.0, 0.0, 0.0]}
RPY = [179.85, 0.02, -106.99]
WAREHOUSE = {"mode": "app", "topic": "kho/lenh", "wait_sec": 180, "station_letter": "G", "station_number": 7}
EXPORT_GR70, RFID_GR70, IMPORT_GR70 = "0720GR700000", "0000GR700000", "07100000GR70"


def slot(x):
    return {"grip": {"joints": [10.0 + x / 100.0] * 7, "tcp": {"pos": [x, -400.0, 150.0], "rot": RPY}},
            "above": {"joints": [20.0 + x / 100.0] * 7, "tcp": {"pos": [x, -400.0, 250.0], "rot": RPY}}}


class Camera:
    """Disc or empty mold at a fixed place under the simulated camera."""

    def __init__(self, backend, cal):
        self.backend, self.cal = backend, cal
        self.offset = np.array([10.0, 5.0])
        self.mode, self.calls = "disc", 0
        self.occupied = False

    def __call__(self, not_before, frames, background=None):
        self.calls += 1
        R = np.asarray(self.backend.robot.snapshot()[1][:2], float)
        p = self.cal.reference_pixel - self.cal.px_per_mm @ (self.offset - (R - self.cal.capture_tcp[:2]))
        disc = {"x": p[0], "y": p[1], "source": "hub", "conf": 0.9, "partial": False, "disc_radius_px": 84.0}
        mold = {"x": p[0], "y": p[1], "source": "cup_circle", "conf": 0.97, "partial": False,
                "occupied": self.occupied, "cup_radius_px": 110.0}
        out = [{"captured_at": max(time.time(), not_before) + 0.001 * i,
                "picks": [dict(disc)] if self.mode == "disc" else [],
                "places": [dict(mold)] if self.mode == "mold" else []} for i in range(frames)]
        if background:
            out[frames // 2]["background"] = {"shift_px": [0.1, 0.0], "match": 0.96}
        return out


class ProcessTestCase(unittest.TestCase):
    MOLD = True

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        path = write(CAL, tmp.name)
        mold = json.loads(path.read_text())
        mold["created"] = "mold"
        (self.dir / "camera_pick_mold.json").write_text(json.dumps(mold))
        # IMPORT grip taught: same height as the export grip, release 3 mm above the touch (mold grip Z 95)
        (self.dir / "process").mkdir(exist_ok=True)
        (self.dir / "process" / "import_grip.json").write_text(json.dumps(IMPORT_GRIP))
        self.backend = self.make_backend()
        b = self.backend
        b.set_app_enabled(True)
        for name, x in (("K1", 200.0), ("K2", 280.0)):
            b.processes.tray.set_slot(name, *(slot(x)[k] for k in ("grip", "above")))
            b.robot.register_pose(slot(x)["above"]["joints"], slot(x)["above"]["tcp"]["pos"], RPY)
            b.robot.register_pose(slot(x)["grip"]["joints"], slot(x)["grip"]["tcp"]["pos"], RPY)
        self.assertEqual(b.processes.cell.set_slot("K1", "full"), "")
        self.assertEqual(b.processes.cell.set_slot("K2", "empty"), "")
        self.assertEqual(b.processes.names(), ["Nhập hàng", "Xuất hàng"])
        ok, reason = b.processes.save_warehouse(WAREHOUSE)
        self.assertTrue(ok, reason)

    def make_backend(self):
        b = OfflineBackend(
            time_scale=50.0, joint_noise_deg=0.0, tcp_noise_mm=0.0,
            mqtt_flow_repository=MqttFlowConfigRepository(self.dir / "mqtt_flow.json"),
            camera_pick_enabled=True, camera_pick_calibration_path=self.dir / "camera_pick.json",
            process_dir=self.dir / "process")
        self.addCleanup(b.shutdown)
        self.gui = FakeGui()
        b.set_gui(self.gui)
        self.assertTrue(wait_until(lambda: b.kord_feedback_live() and b.has_fresh_state(), 5.0))
        b.camera_pick_measure = self.camera = Camera(b, load_calibration(self.dir / "camera_pick.json"))
        # The simulator's registered poses do not obey the arm model; the real line check has its own tests.
        b._camera_pick_line_check = lambda joints, delta: SimpleNamespace(
            ok=True, reason="", worst_condition=10.0, near_singular=False)
        self.gripper = []
        act = b.gripper_controller.pulse

        def pulse(index, action):
            self.gripper.append(action)
            return act(index, action)
        b.gripper_controller.pulse = pulse
        return b

    # ---- helpers
    def plan(self, name="Xuất hàng", **kw):
        kw = {"now": False, "cell": ("R", 70), "speeds": SPEEDS, **kw}
        plan, reason = self.backend.processes.prepare(name, **kw)
        self.assertIsNotNone(plan, reason)
        return plan

    def start(self, name="Xuất hàng", **kw):
        result = self.backend.processes.start(self.plan(name, **kw))
        self.assertEqual(result, (True, ""), self.gui.text())

    def state(self):
        return self.backend._process_snapshot()["process_state"]

    def wait_state(self, *states, timeout=60.0):
        self.assertTrue(wait_until(lambda: self.state() in states, timeout), (self.state(), self.gui.text()[-1500:]))

    def waiting(self):
        self.assertTrue(wait_until(lambda: self.backend.mqtt_workflow.state.value == "WAIT_CONVOFF"
                                   and self.sent("kho/lenh"), 30.0), self.gui.text()[-1500:])

    def idle(self):
        self.assertTrue(wait_until(lambda: not self.backend.processes.busy(), 60.0))

    def sent(self, topic):
        return [m[3].decode() for m in self.backend.broker.messages(topic) if m[1] == "kr810_app"]

    def motions(self):
        return len(self.backend.robot.motion_log)

    def broker_say(self, payload, retain=False):
        self.backend.broker.publish("other", "MASTER", payload, retain=retain)


class ExportTests(ProcessTestCase):
    def test_full_export(self):
        b = self.backend
        order = []
        publish, arm = b._mqtt_publish_topic, b.mqtt_workflow.arm
        b.mqtt_workflow.arm = lambda *a, **k: (order.append("arm"), arm(*a, **k))[1]

        def publishing(topic, payload, retain=False, qos=None):
            if topic in ("kho/lenh", "MASTER"):
                order.append((payload, retain, max(abs(x - y) for x, y in zip(b.get_current_joint(), HOME_JOINTS_DEG))
                              < 0.5))
            return publish(topic, payload, retain, qos)
        b._mqtt_publish_topic = publishing
        self.start()
        self.waiting()
        self.assertEqual(self.gripper, ["OPEN"])
        self.assertEqual(self.motions(), 0)
        self.assertEqual(self.sent("MASTER"), [])
        self.assertEqual(b._status_dict()["process_run"]["steps"][1]["state"], "busy")
        self.broker_say("CONVOFF")
        self.wait_state("DONE")
        self.idle()
        self.assertEqual(order, ["arm", (EXPORT_GR70, False, True), (RFID_GR70, False, True),
                                 (IMPORT_GR70, False, True), ("CONVON", False, True)])
        self.assertEqual(self.gripper, ["OPEN", "CLOSE", "OPEN"])
        self.assertEqual(b.processes.cell.slots(), {"K1": "full", "K2": "full"})
        self.assertIsNone(b.processes.cell.holding)
        self.assertTrue(all(s["state"] == "ok" for s in b._status_dict()["process_run"]["steps"]),
                        b._status_dict()["process_run"])
        # no empty slot left: refused before any code goes out
        plan, reason = b.processes.prepare("Xuất hàng", now=False, cell=("R", 70), speeds=SPEEDS)
        self.assertIsNone(plan)
        self.assertIn("ô khay trống", reason)

    def test_signals_that_must_not_start_the_robot(self):
        self.broker_say("CONVOFF")                  # nothing armed
        time.sleep(0.2)
        self.start()
        self.waiting()
        self.broker_say("CONVON")                   # normal while waiting
        self.backend._mqtt_raw_message("MASTER", b"CONVOFF", retained=True)
        time.sleep(0.3)
        self.assertEqual(self.motions(), 0)
        self.assertEqual(self.backend.mqtt_workflow.state.value, "WAIT_CONVOFF")
        self.backend.reset_task()
        self.assertFalse(self.backend.mqtt_workflow.is_active())
        self.broker_say("CONVOFF")
        time.sleep(0.3)
        self.assertEqual(self.motions(), 0)
        self.assertEqual(self.sent("MASTER"), [])

    def test_timeout_and_cancel_while_waiting(self):
        self.start()
        self.waiting()
        self.backend.mqtt_workflow._deadline = 0.0
        self.wait_state("ERROR")
        self.assertEqual(self.backend._status_dict()["process_run"]["steps"][1]["state"], "bad")
        self.backend.reset_task()
        self.start()
        self.assertTrue(wait_until(lambda: self.backend.mqtt_workflow.is_active(), 20))
        self.backend.request_abort()
        self.wait_state("ABORTED")
        self.assertEqual(self.motions(), 0)
        self.assertEqual(self.sent("MASTER"), [])

    def test_not_at_home_or_disabled_when_the_sensor_fires(self):
        b = self.backend
        self.start()
        self.waiting()
        real = b.processes.home_reason
        b.processes.home_reason = lambda: "robot chưa ở HOME"
        self.broker_say("CONVOFF")
        self.wait_state("ERROR")
        self.assertEqual(self.motions(), 0)
        b.processes.home_reason = real
        b.reset_task()
        self.start()
        self.waiting()
        b.set_app_enabled(False)
        self.broker_say("CONVOFF")
        time.sleep(0.3)
        self.assertEqual(self.motions(), 0)
        self.assertEqual(self.sent("MASTER"), [])

    def test_belt_restarted_by_someone_else_stops_before_the_next_step(self):
        self.start()
        self.waiting()
        self.broker_say("CONVOFF")
        self.assertTrue(wait_until(lambda: "CLOSE" in self.gripper, 60))
        self.broker_say("CONVON")
        self.wait_state("ERROR")
        self.assertIn("băng tải", self.backend._process_snapshot()["process_error"])
        self.assertEqual(self.gripper, ["OPEN", "CLOSE"])
        self.assertEqual(self.sent("MASTER"), [])
        # the item may still be held: nothing runs until the operator says so, even after a restart
        self.idle()
        self.backend.reset_task()
        again = self.make_backend()
        again.set_app_enabled(True)
        self.assertIsNotNone(again.processes.cell.holding)
        self.backend = again
        self.assertEqual(again.processes.cell.set_slot("K2", "empty"), "")
        ok, reason = again.processes.start(self.plan())
        self.assertFalse(ok)
        self.assertIn("đang cầm vật", reason)
        self.assertEqual(self.gripper, [])
        self.assertTrue(again.processes.confirm_gripper_empty()[0])
        self.start()
        self.waiting()

    def test_failure_or_abort_never_restarts_the_belt(self):
        b = self.backend
        for at in range(1, 8):
            for how in ("fail", "abort"):
                with self.subTest(at=at, how=how):
                    count = [0]
                    original = {}
                    commands_before = len(self.sent("kho/lenh"))

                    def hook(name):
                        real = original[name] = getattr(b.motion_controller, name)

                        def move(*a, **k):
                            count[0] += 1
                            if count[0] == at:
                                if how == "fail":
                                    return False, "simulated failure"
                                b.request_abort()
                            return real(*a, **k)
                        setattr(b.motion_controller, name, move)
                    hook("move_joint")
                    hook("move_linear")
                    self.start()
                    self.assertTrue(wait_until(lambda: b.mqtt_workflow.state.value == "WAIT_CONVOFF"
                                               and len(self.sent("kho/lenh")) > commands_before, 20))
                    self.broker_say("CONVOFF")      # the sensor fires only after the tray was asked for
                    self.wait_state("ERROR", "ABORTED")
                    self.idle()
                    for name, real in original.items():
                        setattr(b.motion_controller, name, real)
                    self.assertEqual(self.state(), "ERROR" if how == "fail" else "ABORTED")
                    self.assertEqual(self.sent("MASTER"), [])
                    self.assertEqual(self.sent("kho/lenh")[commands_before:], [EXPORT_GR70])   # tray stays out
                    if b.processes.cell.slots()["K2"] != "empty":
                        self.assertEqual(b.processes.cell.slots()["K2"], "unknown")
                    # tidy up like the operator would
                    b.reset_task()
                    b.processes.cell.set_slot("K2", "empty")
                    b.processes.cell.clear_holding()
                    self.assertTrue(b.home(30.0), self.gui.text()[-400:])
                    self.assertTrue(wait_until(lambda: not b.processes.home_reason() and not b.processes.busy(), 30))

    def test_every_refused_gate_sends_nothing(self):
        b = self.backend
        p = b.processes
        plan = self.plan()

        def patch(obj, name, value):
            old = getattr(obj, name)
            setattr(obj, name, value)
            return lambda: setattr(obj, name, old)

        def unverified():
            path = b.camera_pick_calibration_path
            text = path.read_text()
            path.write_text(json.dumps(dict(json.loads(text), verified=False)))
            return lambda: path.write_text(text)

        def holding():
            p.cell.set_holding("test")
            return p.cell.clear_holding

        def slot_gone():
            p.cell.set_slot("K2", "unknown")
            return lambda: p.cell.set_slot("K2", "empty")

        def invalid():
            p.store.save(Process("Xuất hàng", "export", [new_step("camera_pick"), new_step("home")]))
            return lambda: p.store.save(Process("Xuất hàng", "export", [new_step("camera_pick"),
                                                                        new_step("tray_place"), new_step("home")]))

        def no_camera():
            return patch(b, "camera_pick_worker_info", lambda: {"state": "error", "detail": "no camera"})
        cases = {
            "disabled": lambda: (patch(b, "app_enabled", False)),
            "mqtt": lambda: patch(b, "mqtt_connected", False),
            "home": lambda: patch(b, "get_current_joint", lambda: [9.0] * 7),
            "camera": no_camera, "unverified": unverified, "holding": holding, "slot": slot_gone, "invalid": invalid,
            "owner": lambda: patch(b, "_command_owner", ("manual", "x", object())),
            "cell file": lambda: patch(p.cell, "error", "hỏng"),
            "wizard": lambda: patch(b.camera_mold_wizard, "busy", True),
            "reset": lambda: (b._set_process_state("ERROR", "x", "y"), b.process_state.reset)[1],
        }
        before = len([m for m in b.broker.messages() if not m[2].endswith("/status")])
        for name, setup in cases.items():
            with self.subTest(name):
                undo = setup()
                try:
                    ok, reason = p.start(plan)
                    self.assertFalse(ok, name)
                    self.assertTrue(reason)
                finally:
                    undo()
        time.sleep(0.2)
        self.assertEqual(self.motions(), 0)
        self.assertEqual(self.gripper, [])
        self.assertEqual(len([m for m in b.broker.messages() if not m[2].endswith("/status")]), before)
        self.assertEqual(p.start(plan), (True, ""))     # and with everything fine it does start

    def test_gripper_not_acknowledged_sends_no_code(self):
        self.backend.gripper_controller.pulse = lambda index, action: (False, "no answer")
        self.start()
        self.wait_state("ERROR")
        self.assertEqual(self.sent("kho/lenh"), [])
        self.assertEqual(self.motions(), 0)

    def test_code_that_cannot_be_sent_stops_waiting(self):
        real = self.backend._mqtt_publish_topic
        self.backend._mqtt_publish_topic = lambda topic, *a, **k: False if topic == "kho/lenh" else real(topic, *a, **k)
        self.start()
        self.wait_state("ERROR")
        self.assertFalse(self.backend.mqtt_workflow.is_active())

    def test_export_sends_the_export_command(self):
        self.start("Xuất hàng", cell=("R", 70))
        self.waiting()
        time.sleep(0.2)
        self.assertEqual(self.sent("kho/lenh"), [EXPORT_GR70])
        self.assertIn(f"kho/lenh -> {EXPORT_GR70} (export)", self.gui.text())
        self.assertEqual(self.backend._status_dict()["process_run"]["code"], "GR70")

    def test_import_fetches_the_tray_with_export(self):
        self.camera.mode = "mold"
        self.start("Nhập hàng", cell=("R", 70))
        self.waiting()
        time.sleep(0.8)                                 # longer than the RFID/import gap
        self.assertEqual(self.sent("kho/lenh"), [EXPORT_GR70])
        self.assertIn(f"kho/lenh -> {EXPORT_GR70} (export)", self.gui.text())
        self.assertEqual(self.backend.mqtt_workflow.state.value, "WAIT_CONVOFF")

    def test_abort_between_return_messages(self):
        with patch.object(process_control, "WAREHOUSE_MESSAGE_GAP_SEC", 1.0):
            self.start("Xuất hàng", cell=("R", 70))
            self.waiting()
            self.broker_say("CONVOFF")
            self.assertTrue(wait_until(lambda: self.sent("kho/lenh") == [EXPORT_GR70, RFID_GR70], 60),
                            self.gui.text()[-800:])
            self.backend.request_abort()
            time.sleep(1.4)
        self.wait_state("ABORTED")
        self.idle()
        self.assertEqual(self.sent("kho/lenh"), [EXPORT_GR70, RFID_GR70])
        self.assertEqual(self.sent("MASTER"), [])
        self.assertFalse(self.backend.mqtt_workflow.is_active())
        self.assertIn("Không gửi tiếp lệnh trả khuôn", self.gui.text())

    def test_abort_while_the_import_goes_out_is_not_reported_done(self):
        b, real = self.backend, self.backend._mqtt_publish_topic

        def publishing(topic, payload, *a, **k):
            ok = real(topic, payload, *a, **k)
            if payload == IMPORT_GR70:
                b.request_abort()              # lands after the last check, while the import is on its way
            return ok
        b._mqtt_publish_topic = publishing
        self.start("Xuất hàng", cell=("R", 70))
        self.waiting()
        self.broker_say("CONVOFF")
        self.wait_state("ABORTED", "DONE", "ERROR")
        self.idle()
        self.assertEqual(self.state(), "ABORTED", self.gui.text()[-800:])
        self.assertEqual(self.sent("kho/lenh"), [EXPORT_GR70, RFID_GR70, IMPORT_GR70])
        self.assertEqual(self.sent("MASTER"), [])
        self.assertIn("chưa cho băng tải chạy", b._status_dict()["process_run"]["detail"])

    def test_failed_return_publish_never_restarts_the_belt(self):
        real, calls = self.backend._mqtt_publish_topic, []

        def publishing(topic, payload, *a, **k):
            if topic != "kho/lenh":
                return real(topic, payload, *a, **k)
            calls.append(payload)
            return False if payload == IMPORT_GR70 else real(topic, payload, *a, **k)
        self.backend._mqtt_publish_topic = publishing
        self.start("Xuất hàng", cell=("R", 70))
        self.waiting()
        self.broker_say("CONVOFF")
        self.wait_state("ERROR", "DONE")
        self.idle()
        self.assertEqual(self.state(), "ERROR", self.gui.text()[-800:])
        self.assertEqual(calls, [EXPORT_GR70, RFID_GR70, IMPORT_GR70])
        self.assertEqual(self.sent("MASTER"), [])
        self.assertIn("chưa trả khuôn về kho", self.gui.text())
        self.assertIn("1/2", self.backend._status_dict()["process_run"]["detail"])
        self.assertEqual(self.backend._status_dict()["process_run"]["steps"][-1]["state"], "bad")
        self.assertFalse(self.backend.mqtt_workflow.is_active())

    def test_failed_first_publish_never_claims_a_send(self):
        real = self.backend._mqtt_publish_topic
        self.backend._mqtt_publish_topic = lambda topic, *a, **k: False if topic == "kho/lenh" else real(topic, *a, **k)
        self.start("Xuất hàng", cell=("R", 70))
        self.wait_state("ERROR")
        detail = self.backend._status_dict()["process_run"]["detail"]
        self.assertNotIn("đã gửi lệnh", detail)
        self.assertIn("thất bại", detail)

    def test_successful_send_names_the_cell(self):
        self.start("Xuất hàng", cell=("R", 70))
        self.waiting()
        self.assertTrue(wait_until(
            lambda: self.backend._status_dict()["process_run"]["detail"] == "đã gửi lệnh ô GR70", 5))
        self.broker_say("CONVOFF")
        self.wait_state("DONE")
        self.idle()
        run = self.backend._status_dict()["process_run"]
        self.assertEqual((run["steps"][-1]["state"], run["detail"]), ("ok", "đã trả khuôn ô GR70"))

    def test_abort_before_the_first_message_sends_nothing(self):
        b = self.backend
        monitor = b._start_mqtt_flow_monitor

        def abort_after_arming():          # ABORT lands after arming, before the first publish
            monitor()
            b.request_abort()
        b._start_mqtt_flow_monitor = abort_after_arming
        self.start("Xuất hàng", cell=("R", 70))
        self.assertTrue(wait_until(lambda: not b.mqtt_workflow.is_active(), 5))
        time.sleep(0.3)
        self.assertEqual(self.sent("kho/lenh"), [])
        self.assertIn("Không gửi tiếp lệnh kho", self.gui.text())

    def test_station_change_after_confirm_refuses(self):
        plan = self.plan("Xuất hàng", cell=("R", 70))
        self.assertTrue(self.backend.processes.save_warehouse({**WAREHOUSE, "station_number": 8})[0])
        ok, reason = self.backend.processes.start(plan)
        self.assertFalse(ok)
        self.assertIn("vừa thay đổi", reason)
        time.sleep(0.2)
        self.assertEqual(self.sent("kho/lenh"), [])
        self.assertEqual(self.gripper, [])

    def test_start_remembers_the_cell(self):
        self.start("Xuất hàng", cell=("L", 5))
        self.waiting()
        w = self.backend.processes.warehouse
        self.assertEqual((w.last_side, w.last_number), ("L", 5))
        self.assertEqual(self.sent("kho/lenh"), ["0720GL050000"])

    def test_prepare_refuses_missing_topic_missing_cell_and_signal_clash(self):
        p = self.backend.processes
        self.assertIn("chưa chọn ô kho", p.prepare("Xuất hàng", now=False, cell=None, speeds=SPEEDS)[1])
        self.assertIn("ô kho không hợp lệ", p.prepare("Xuất hàng", now=False, cell=("R", 0), speeds=SPEEDS)[1])
        (self.dir / "process" / "warehouse.json").write_text(json.dumps({**WAREHOUSE, "topic": ""}))
        p.load_warehouse()
        self.assertIn("chưa nhập Topic gửi lệnh", p.prepare("Xuất hàng", now=False, cell=("R", 70), speeds=SPEEDS)[1])
        self.assertIsNotNone(p.prepare("Xuất hàng", now=True, cell=None, speeds=SPEEDS)[0])   # run now needs none
        self.assertTrue(p.save_warehouse({**WAREHOUSE, "topic": "MASTER"})[0])
        for route in (MqttFlowConfig("MASTER", EXPORT_GR70, "MASTER", "CONVON"),
                      MqttFlowConfig("MASTER", "CONVOFF", "MASTER", IMPORT_GR70)):
            self.backend.mqtt_flow_config = route
            plan, reason = p.prepare("Xuất hàng", now=False, cell=("R", 70), speeds=SPEEDS)
            self.assertIsNone(plan)
            self.assertIn("trùng tín hiệu băng tải", reason)

    def test_warehouse_mode_waits_without_sending(self):
        self.assertTrue(self.backend.processes.save_warehouse({**WAREHOUSE, "mode": "warehouse"})[0])
        self.start(cell=None)
        self.assertTrue(wait_until(lambda: self.backend.mqtt_workflow.state.value == "WAIT_CONVOFF", 20))
        time.sleep(0.2)
        self.assertEqual(self.sent("kho/lenh"), [])
        self.broker_say("CONVOFF")
        self.wait_state("DONE")
        self.idle()
        self.assertEqual(self.sent("kho/lenh"), [])
        self.assertEqual(self.sent("MASTER"), ["CONVON"])

    def test_run_now_publishes_nothing(self):
        before = {m[2] for m in self.backend.broker.messages()}
        self.start(now=True, cell=None)
        self.wait_state("DONE")
        self.idle()
        self.assertEqual(self.gripper, ["OPEN", "CLOSE", "OPEN"])
        after = {m[2] for m in self.backend.broker.messages()}
        self.assertEqual({t for t in after - before if not t.endswith("/status")}, set())

    def test_editing_is_locked_while_waiting(self):
        self.start()
        self.waiting()
        p = self.backend.processes
        self.assertFalse(p.save(Process("X", "normal", [new_step("home")]))[0])
        self.assertFalse(p.set_slot_state("K1", "empty")[0])
        self.assertFalse(p.save_warehouse(WAREHOUSE)[0])
        self.assertFalse(p.confirm_gripper_empty()[0])


class ImportTests(ProcessTestCase):
    def test_full_import(self):
        self.camera.mode = "mold"
        self.start("Nhập hàng")
        self.waiting()
        self.assertEqual(self.sent("kho/lenh"), [EXPORT_GR70])          # the warehouse brings an empty tray
        self.broker_say("CONVOFF")
        self.wait_state("DONE", "ERROR")
        self.idle()
        self.assertEqual(self.state(), "DONE", self.gui.text()[-1500:])
        self.assertEqual(self.gripper, ["OPEN", "CLOSE", "OPEN"])
        self.assertEqual(self.backend.processes.cell.slots(), {"K1": "empty", "K2": "empty"})
        self.assertEqual(self.sent("kho/lenh"), [EXPORT_GR70, RFID_GR70, IMPORT_GR70])   # tray back in
        self.assertEqual(self.sent("MASTER"), ["CONVON"])

    def test_mold_with_an_item_is_refused(self):
        self.camera.mode, self.camera.occupied = "mold", True
        self.start("Nhập hàng", now=True)
        self.wait_state("ERROR")
        self.assertIn("not empty", self.backend._process_snapshot()["process_error"])
        self.assertEqual(self.gripper, ["OPEN"])
        self.assertEqual(self.backend.processes.cell.slots()["K1"], "full")

    def test_mold_trial_run(self):
        b = self.backend
        self.camera.mode = "mold"
        b.processes.cell.set_holding("test")
        self.assertFalse(b.camera_pick_to_grip(target="mold"))      # an item in the gripper would hit the mold
        b.processes.cell.clear_holding()
        self.assertTrue(b.camera_pick_to_grip(target="mold"), self.gui.text()[-400:])
        self.assertTrue(wait_until(lambda: b.camera_pick_state["state"] in ("done", "error", "aborted"), 60))
        self.assertEqual((b.camera_pick_state["state"], b.camera_pick_state["target"]), ("done", "mold"),
                         b.camera_pick_state)
        self.assertAlmostEqual(b.get_current_tcp_pose()["pos"][2], 95.0, delta=0.5)
        self.assertEqual(self.gripper, [])

    def test_uncalibrated_mold_is_refused(self):
        (self.dir / "camera_pick_mold.json").unlink()
        plan, reason = self.backend.processes.prepare("Nhập hàng", now=True, speeds=SPEEDS)
        self.assertIsNone(plan)
        self.assertIn("chưa hiệu chuẩn khuôn", reason)
        self.assertIn("Camera gắp → Khuôn", reason)
        self.assertNotIn("Errno", reason)
        (self.dir / "camera_pick_mold.json").write_text("{")
        plan, reason = self.backend.processes.prepare("Nhập hàng", now=True, speeds=SPEEDS)
        self.assertIn("hiệu chuẩn khuôn bị lỗi", reason)


class ImportGripTests(ProcessTestCase):
    def grip(self, **data):
        path = self.dir / "process" / "import_grip.json"
        if data.pop("delete", False):
            path.unlink()
        else:
            path.write_text(json.dumps(data))
        self.backend.processes.import_grip.reload()

    def test_import_is_blocked_until_both_heights_fit_the_grip(self):
        b = self.backend
        plan = self.plan("Nhập hàng", now=True)
        self.assertEqual(b.processes.gate(plan), "")
        self.grip(delete=True)
        self.assertIn("chưa dạy kiểu kẹp khay", b.processes.gate(self.plan("Nhập hàng", now=True)))
        self.grip(take_offset_mm=-4.0)
        self.assertIn("chưa dạy Z thả", b.processes.gate(self.plan("Nhập hàng", now=True)))
        self.grip(**dict(IMPORT_GRIP, take_offset_mm=-4.0))           # offset re-taught after the release Z
        self.assertIn("dạy lại Z thả", b.processes.gate(self.plan("Nhập hàng", now=True)))
        self.grip(**dict(IMPORT_GRIP, mold_grip_z_mm=99.0))           # mold recalibrated with another grip Z
        self.assertIn("hiệu chuẩn khuôn đổi Z kẹp", b.processes.gate(self.plan("Nhập hàng", now=True)))
        self.grip(delete=True)
        self.assertEqual(b.processes.gate(self.plan("Xuất hàng", now=True)), "")   # export does not need it

    def test_teach_the_tray_grip_without_motion(self):
        b = self.backend
        b.robot.register_pose([11.0] * 7, [200.4, -400.3, 145.5], RPY)
        self.assertTrue(b.move_point([11.0] * 7, 30.0, "test pose"))
        self.assertTrue(wait_until(lambda: b._command_owner is None and b.reached([11.0] * 7), 30))
        offset, reason = b.processes.take_offset_preview("K1")
        self.assertIsNone(offset)
        self.assertIn("Đóng gripper", reason)                         # grip the item first
        b.processes.cell.set_holding("test")
        self.assertEqual(b.processes.take_offset_preview("K1"), (-4.5, ""))
        self.assertIsNone(b.processes.take_offset_preview("K2")[0])   # 80 mm from K2
        motions = self.motions()
        self.assertFalse(b.processes.teach_take_offset("K1", expected=-2.0)[0])   # not what was confirmed
        self.assertEqual(b.processes.teach_take_offset("K1", expected=-4.5), (True, ""))
        self.assertEqual(self.motions(), motions)
        data = json.loads((self.dir / "process" / "import_grip.json").read_text())
        self.assertEqual((data["take_offset_mm"], data["taught_slot"]), (-4.5, "K1"))
        self.assertIn("dạy lại Z thả", b.processes.import_grip.drop_reason(95.0))  # release taught with 0.0
        self.assertEqual(self.gripper, [])

    def test_test_take_goes_to_the_take_height(self):
        b = self.backend
        b._go_to_path_check = lambda joints, deltas: SimpleNamespace(ok=True, reason="", near_singular=False)
        self.grip(**dict(IMPORT_GRIP, take_offset_mm=-6.0))
        motions = self.motions()
        self.assertEqual(b.processes.test_slot("K1", "take"), (True, ""))
        self.assertTrue(wait_until(lambda: b._go_to_state["state"] in ("done", "failed"), 60))
        self.assertEqual(b._go_to_state["state"], "done", b._go_to_state)
        zs = [round(float(entry[1][2]), 1) for entry in b.robot.motion_log[motions:] if entry[0] == "move_linear"]
        self.assertEqual(zs, [144.0, 250.0])
        self.assertEqual(self.gripper, [])

    def test_trial_stops_above_the_mold_then_touch_and_release_are_taught(self):
        b = self.backend
        b._go_to_path_check = lambda joints, deltas: SimpleNamespace(ok=True, reason="", near_singular=False)
        self.grip(take_offset_mm=-4.0)
        self.camera.mode = "mold"
        plan, reason = b.processes.import_trial_plan(SPEEDS)
        self.assertIsNotNone(plan, reason)
        self.assertEqual(b.processes.import_trial(plan), (True, ""), self.gui.text()[-800:])
        self.wait_state("DONE", "ERROR")
        self.idle()
        self.assertEqual(self.state(), "DONE", self.gui.text()[-1500:])
        self.assertAlmostEqual(b.get_current_tcp_pose()["pos"][2], 95.0 - 4.0 + 10.0, delta=0.3)
        self.assertEqual(self.gripper, ["OPEN", "CLOSE"])               # still holding the item
        self.assertIsNotNone(b.processes.cell.holding)
        self.assertEqual(b.processes.cell.slots()["K1"], "empty")
        self.assertEqual(self.sent("kho/lenh") + self.sent("MASTER"), [])
        h = b.camera_mold_heights()
        self.assertEqual((h["predicted"], h["low"]), (91.0, 90.0))
        self.assertFalse(b.camera_import_save_touch()[0])               # 10 mm above the prediction
        self.assertFalse(b.camera_mold_step_height(-2.0)[0])            # more than one step
        for _ in range(6):
            self.assertEqual(b.camera_mold_step_height(-1.0), (True, ""))
            self.assertTrue(wait_until(lambda: b._go_to_state["state"] in ("done", "failed"), 30))
        self.assertAlmostEqual(b.get_current_tcp_pose()["pos"][2], 95.0, delta=0.3)
        self.assertFalse(b.camera_import_save_release()[0])             # touch first
        self.assertEqual(b.camera_import_save_touch(), (True, ""))
        self.assertIn("lệch dự đoán", b.camera_mold_heights()["warn"])  # 4 mm from the prediction
        self.assertEqual(b.camera_import_save_release(), (True, ""))
        b.processes.cell.clear_holding()
        self.assertEqual(b.processes.import_grip.drop_reason(95.0), "")

    def test_trial_needs_the_tray_grip(self):
        self.grip(delete=True)
        plan, reason = self.backend.processes.import_trial_plan(SPEEDS)
        self.assertIsNone(plan)
        self.assertIn("kiểu kẹp khay", reason)


class TeachTests(ProcessTestCase):
    def test_teach_and_test_a_slot(self):
        b = self.backend
        b._go_to_path_check = lambda joints, deltas: SimpleNamespace(ok=True, reason="", near_singular=False)
        start = b.get_current_tcp_pose()["pos"]
        self.assertEqual(b.processes.teach_slot(), (True, ""))
        self.assertTrue(wait_until(lambda: b._go_to_state["state"] in ("done", "failed"), 60))
        self.assertEqual(b._go_to_state["state"], "done", b._go_to_state)
        new = b.processes.tray.slots["K3"]
        self.assertAlmostEqual(new["above"]["tcp"]["pos"][2] - start[2], 100.0, delta=0.5)
        self.assertEqual(b._status_dict()["cell"]["slots"]["K3"], "unknown")
        self.assertEqual(b.processes.test_slot("K3"), (True, ""))
        self.assertTrue(wait_until(lambda: b._go_to_state["state"] in ("done", "failed"), 60))
        self.assertEqual(b._go_to_state["state"], "done", b._go_to_state)
        self.assertEqual(self.gripper, [])
        self.assertEqual(b.processes.delete_slot("K3")[0], True)

    def test_failed_lift_saves_nothing(self):
        b = self.backend
        b._go_to_path_check = lambda joints, deltas: SimpleNamespace(ok=False, reason="no", near_singular=False)
        self.assertEqual(b.processes.teach_slot(), (True, ""))
        self.assertTrue(wait_until(lambda: b._go_to_state["state"] in ("done", "failed"), 60))
        self.assertNotIn("K3", b.processes.tray.slots)

    def test_manual_gripper_keeps_the_holding_note(self):
        b = self.backend
        self.assertTrue(b.gripper_close())
        self.assertTrue(wait_until(lambda: b.processes.cell.holding is not None and not b.processes.busy(), 20))
        self.assertTrue(b.gripper_open())
        self.assertTrue(wait_until(lambda: b.processes.cell.holding is None, 20))


if __name__ == "__main__":
    unittest.main()
