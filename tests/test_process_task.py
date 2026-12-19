"""ProcessTask: order of commands, gripper/tray memory and stops, with fake robot and camera."""

import tempfile
import unittest
from types import SimpleNamespace

import numpy as np

from kr810_gui.camera_pick.calibration import load_calibration
from kr810_gui.camera_pick.measurement import summarize, summarize_mold
from kr810_gui.processes.model import default_processes, full_steps, new_step
from kr810_gui.tasks.camera_pick import CameraPickTask
from kr810_gui.tasks.process import ProcessTask, clear_z
from tests.test_camera_pick_calibration import CAL, write
from tests.test_camera_pick_task import FakeMotion, World, ok_line

HOME = [0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
SPEEDS = {"joint_deg_s": 10.0, "linear_mm_s": 20.0, "descent_mm_s": 10.0}
ABOVE = {"joints": [5.0] * 7, "tcp": {"pos": [300.0, -300.0, 250.0], "rot": [179.85, 0.02, -106.99]}}
GRIP = {"joints": [6.0] * 7, "tcp": {"pos": [300.0, -300.0, 150.0], "rot": [179.85, 0.02, -106.99]}}


class Motion(FakeMotion):
    """FakeMotion whose MoveJoint lands on the taught pose; one log for motion and gripper."""

    def __init__(self, cal, fail_on=None):
        super().__init__(cal, fail_on)
        self.poses = {tuple(ABOVE["joints"]): ABOVE["tcp"]["pos"], tuple(HOME): [0.0, -500.0, 600.0]}

    def move_joint(self, target, speed, name="Move"):
        result = super().move_joint(target, speed, name)
        if result[0] and tuple(target) in self.poses:
            self.pos = np.array(self.poses[tuple(target)], float)
        return result


class MoldWorld(World):
    def measure(self, not_before, frames, background=False):
        out = super().measure(not_before, frames, background)
        for frame in out:
            p = frame.pop("picks")[0]
            frame.update(picks=[], places=[{"x": p["x"], "y": p["y"], "source": "cup_circle", "conf": 0.97,
                                            "partial": False, "occupied": False, "cup_radius_px": 110.0}])
        return out


class ProcessTaskTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cal = load_calibration(write(CAL, tmp.name))

    def make(self, steps, *, fail_on=None, abort_at=None, stop_at=None, slots=None, hold_error="", mold=(8.0, -4.0),
             take_offset=0.0, release=None, trial=False, points=None):
        self.motion = Motion(self.cal, fail_on)
        log = self.motion.calls
        self.state, self.slot_log, self.events = {"holding": False}, [], []
        world = World(self.cal, self.motion, (10.0, 5.0))
        mold_world = MoldWorld(self.cal, self.motion, mold)
        clock = [100.0]

        def gripper(kind):
            def act():
                log.append((kind, self.motion.pos.copy()))
                return (False, "no answer") if fail_on == kind else (True, "ok")
            return act

        def set_holding(by):
            log.append(("hold",))
            self.state["holding"] = True
            return hold_error

        def clear_holding():
            self.state["holding"] = False
            return ""

        def camera_task(target):
            source = mold_world if target == "mold" else world
            return CameraPickTask(self.motion, self.cal, measure=source.measure, get_tcp_pose=self.motion.tcp,
                                  get_joints=lambda: self.motion.joints, wait_settled=lambda: True,
                                  kord_live=lambda: True, line_check=ok_line, aborted=aborted,
                                  on_event=lambda e: None, clock=lambda: 5000.0, speeds=SPEEDS,
                                  summarizer=summarize_mold if target == "mold" else summarize)

        def aborted():
            return abort_at is not None and len(log) >= abort_at

        return ProcessTask(
            steps, motion=self.motion, gripper=SimpleNamespace(grip=gripper("grip"), release=gripper("release")),
            home_joints=HOME, speeds=SPEEDS, points=points or {}, slots=slots or {},
            tray={"K1": {"grip": GRIP, "above": ABOVE}}, camera_task=camera_task,
            take_offset_mm=take_offset, drop_trial=trial,
            release_z_mm=self.cal.pick_tcp[2] + 3.0 + (take_offset or 0.0) if release is None else release,
            get_tcp_pose=self.motion.tcp, get_joints=lambda: self.motion.joints, wait_settled=lambda: True,
            line_check=ok_line, aborted=aborted,
            stop_reason=lambda: "băng tải chạy lại" if stop_at is not None and len(log) >= stop_at else "",
            on_event=self.events.append, set_holding=set_holding, clear_holding=clear_holding,
            set_slot=lambda name, s: self.slot_log.append((name, s)) or "", sleep=lambda s: clock.__setitem__(0, clock[0] + s),
            monotonic=lambda: clock[0])

    def kinds(self):
        return [c[0] for c in self.motion.calls]

    def linear(self, name):
        return next(c for c in self.motion.calls if c[0] == "linear" and name in c[-1])

    def test_export(self):
        steps = full_steps(default_processes()[0])
        task = self.make(steps, slots={4: "K1"})
        result = task.run(first=3)
        self.assertEqual(result.status, "completed", result)
        self.assertEqual([k for k in self.kinds() if k in ("joint", "hold", "grip", "release")],
                         ["joint", "hold", "grip", "joint", "release", "joint"])
        self.assertEqual(self.motion.calls[-1][1], tuple(HOME))
        self.assertEqual(self.slot_log, [("K1", "unknown"), ("K1", "full")])
        self.assertFalse(self.state["holding"])
        # straight up at the grip XY until the item is out of the mold, then to the capture pose
        calls = self.motion.calls
        grip = self.kinds().index("grip")
        lift, capture = calls[grip + 1], calls[grip + 2]
        np.testing.assert_allclose(lift[1][:2], calls[grip][1][:2], atol=1e-3)
        self.assertAlmostEqual(lift[1][2], clear_z(self.cal))
        np.testing.assert_allclose(capture[1], self.cal.capture_tcp, atol=1e-3)
        # into the tray: straight down, release at the taught height, straight up
        release = self.kinds().index("release")
        np.testing.assert_allclose(calls[release][1], GRIP["tcp"]["pos"])
        np.testing.assert_allclose(calls[release + 1][1], ABOVE["tcp"]["pos"])

    def test_import(self):
        steps = full_steps(default_processes()[1])
        task = self.make(steps, slots={4: "K1"})
        result = task.run(first=3)
        self.assertEqual(result.status, "completed", result)
        self.assertEqual([k for k in self.kinds() if k in ("joint", "grip", "release")],
                         ["joint", "joint", "grip", "joint", "release", "joint"])
        self.assertEqual(self.slot_log, [("K1", "unknown"), ("K1", "empty")])
        z = self.cal.pick_tcp[2] + 3.0
        slow = self.linear("MOLD SLOW")
        np.testing.assert_allclose(slow[1], [*(self.cal.pick_tcp[:2] + [8.0, -4.0]), z], atol=0.01)
        self.assertEqual(slow[3], 5.0)
        self.assertAlmostEqual(self.linear("MOLD DOWN")[1][2], z + 20.0, places=2)
        release = self.kinds().index("release")
        np.testing.assert_allclose(self.motion.calls[release][1], slow[1], atol=0.01)
        self.assertAlmostEqual(self.motion.calls[release + 1][1][2], clear_z(self.cal), places=2)
        self.assertAlmostEqual(task.facts["drop_z_mm"], z, places=2)

    def test_release_height_limits(self):
        steps = full_steps(default_processes()[1])
        touch = self.cal.pick_tcp[2] + 2.0
        for dz, ok in ((-5.0, True), (15.0, True), (-5.1, False), (15.1, False)):
            with self.subTest(dz=dz):
                result = self.make(steps, slots={4: "K1"}, take_offset=2.0, release=touch + dz).run(first=3)
                self.assertEqual(result.status == "completed", ok, result)
                self.assertEqual("release" in self.kinds(), ok)
        result = self.make(steps, slots={4: "K1"}, take_offset=None).run(first=3)
        self.assertIn("kiểu kẹp khay", result.reason)
        self.assertNotIn("grip", self.kinds())                 # never grips at a height it does not know

    def test_tray_grip_offset_raises_every_height_while_holding(self):
        steps = full_steps(default_processes()[1])
        for offset in (4.0, -3.0):
            with self.subTest(offset=offset):
                task = self.make(steps, slots={4: "K1"}, take_offset=offset)
                result = task.run(first=3)
                self.assertEqual(result.status, "completed", result)
                extra = max(0.0, offset)
                self.assertAlmostEqual(self.linear("K1 DOWN")[1][2], GRIP["tcp"]["pos"][2] + offset, places=3)
                self.assertAlmostEqual(self.linear("K1 UP")[1][2], ABOVE["tcp"]["pos"][2] + extra, places=3)
                self.assertAlmostEqual(self.linear("MOLD APPROACH")[1][2], clear_z(self.cal) + extra, places=3)
                self.assertAlmostEqual(self.linear("MOLD SLOW")[1][2], self.cal.pick_tcp[2] + 3.0 + offset, places=3)

    def test_export_ignores_the_tray_grip(self):
        steps = full_steps(default_processes()[0])
        self.make(steps, slots={4: "K1"}).run(first=3)
        plain = repr(self.motion.calls)
        self.make(steps, slots={4: "K1"}, take_offset=7.0, release=1.0).run(first=3)
        self.assertEqual(repr(self.motion.calls), plain)

    def test_import_trial_stops_above_the_predicted_touch_still_holding(self):
        steps = full_steps(default_processes()[1])
        steps = [step for step in steps if step["type"] != "home"]
        task = self.make(steps, slots={4: "K1"}, take_offset=-4.0, release=None, trial=True)
        result = task.run(first=3)
        self.assertEqual(result.status, "completed", result)
        self.assertNotIn("release", self.kinds())
        self.assertTrue(self.state["holding"])
        stop = self.linear("MOLD TRIAL DOWN")
        self.assertAlmostEqual(stop[1][2], self.cal.pick_tcp[2] - 4.0 + 10.0, places=3)
        self.assertEqual(self.motion.calls[-1], stop)            # nothing after the stop

    def test_abort_after_any_command_stops_there(self):
        for number, slots in ((0, {4: "K1"}), (1, {4: "K1"})):
            steps = full_steps(default_processes()[number])
            self.make(steps, slots=slots).run(first=3)
            total = len(self.motion.calls)
            task = self.make(steps, slots=slots)
            task.run(first=3)
            for at in range(total):
                with self.subTest(list=number, at=at):
                    result = self.make(steps, slots=slots, abort_at=at).run(first=3)
                    self.assertEqual(result.status, "aborted")
                    self.assertLessEqual(len(self.motion.calls), at + 1)

    def test_stop_reason_is_checked_before_each_step(self):
        steps = full_steps(default_processes()[0])
        result = self.make(steps, slots={4: "K1"}, stop_at=3).run(first=3)
        self.assertEqual((result.status, result.reason), ("failed", "băng tải chạy lại"))
        self.assertEqual(result.step, "QT_4_TRAY_PLACE")     # the camera step finished (item lifted) first
        self.assertNotIn("release", self.kinds())

    def test_gripper_failure_keeps_the_holding_note(self):
        steps = full_steps(default_processes()[0])
        result = self.make(steps, slots={4: "K1"}, fail_on="grip").run(first=3)
        self.assertEqual(result.status, "failed")
        self.assertTrue(self.state["holding"])
        self.assertEqual(self.kinds()[-1], "grip")           # nothing after the failed close
        result = self.make(steps, slots={4: "K1"}, fail_on="release").run(first=3)
        self.assertEqual(result.status, "failed")
        self.assertTrue(self.state["holding"])
        self.assertEqual(self.slot_log, [("K1", "unknown")])

    def test_holding_note_that_cannot_be_saved_stops_before_gripping(self):
        result = self.make(full_steps(default_processes()[0]), slots={4: "K1"}, hold_error="disk full").run(first=3)
        self.assertIn("disk full", result.reason)
        self.assertNotIn("grip", self.kinds())

    def test_tcp_changed_since_teaching_stops_above_the_slot(self):
        task = self.make(full_steps(default_processes()[0]), slots={4: "K1"})
        self.motion.poses[tuple(ABOVE["joints"])] = [300.0, -300.0, 260.0]
        result = task.run(first=3)
        self.assertEqual(result.step, "QT_4_TRAY_PLACE")
        self.assertIn("dạy lại ô", result.reason)
        self.assertNotIn("release", self.kinds())

    def test_points_wait_lift(self):
        points = {"P": {"joints": [5.0] * 7, "tcp": ABOVE["tcp"]},
                  "T": {"joints": [5.0] * 7, "tcp": {"pos": [300.0, -300.0, 200.0], "rot": [90.0, 0.0, 0.0]}},
                  "L": {"joints": [6.0] * 7, "tcp": GRIP["tcp"]}}
        steps = [new_step("point_joint", "P"), new_step("point_linear", "L"), new_step("close_gripper"),
                 new_step("lift"), new_step("wait"), new_step("home")]
        self.assertEqual(self.make(steps, points=points).run().status, "completed")
        np.testing.assert_allclose(self.linear("LIFT")[1], [300.0, -300.0, 250.0])
        result = self.make([new_step("point_joint", "P"), new_step("point_linear", "T")], points=points).run()
        self.assertIn("hướng tool", result.reason)


if __name__ == "__main__":
    unittest.main()
