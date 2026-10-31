import inspect
import unittest

from kr810_gui.tasks.pick_place import PickPlaceTask


HOME = [0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0]


def taught_points():
    return {
        "A": {"joints": [1] * 7, "tcp": {"pos": [100, 100, 10], "rot": [0, 0, 0]}},
        "A'": {"joints": [2] * 7, "tcp": {"pos": [100, 100, 30], "rot": [0, 0, 0]}},
        "B": {"joints": [3] * 7, "tcp": {"pos": [200, 200, 10], "rot": [0, 0, 0]}},
        "B'": {"joints": [4] * 7, "tcp": {"pos": [200, 200, 30], "rot": [0, 0, 0]}},
    }


class ActionRecorder:
    def __init__(self, fail_at=None):
        self.actions = []
        self.fail_at = fail_at

    def perform(self, action):
        self.actions.append(action)
        if len(self.actions) == self.fail_at:
            return False, "injected failure"
        return True, "ok"


class Motion:
    def __init__(self, recorder):
        self.recorder = recorder

    def move_joint(self, target, speed, name):
        return self.recorder.perform(("joint", tuple(target), speed, name))

    def move_linear(self, position, orientation, speed, name, watchdog):
        return self.recorder.perform(
            ("linear", tuple(position), tuple(orientation), speed, name, watchdog)
        )


class Gripper:
    def __init__(self, recorder):
        self.recorder = recorder

    def grip(self):
        return self.recorder.perform(("grip",))

    def release(self):
        return self.recorder.perform(("release",))


def run_task(direction, fail_at=None, aborted=lambda: False):
    recorder = ActionRecorder(fail_at)
    events = []
    task = PickPlaceTask(
        Motion(recorder),
        Gripper(recorder),
        HOME,
        aborted=aborted,
        on_event=events.append,
    )
    result = task.run(taught_points(), direction, 10.0, 20.0)
    return result, recorder.actions, events


class PickPlaceTaskTests(unittest.TestCase):
    def test_forward_exact_order_and_home_final(self):
        result, actions, events = run_task("A_TO_B")
        self.assertTrue(result.succeeded)
        self.assertEqual(
            [(action[0], action[1] if len(action) > 1 else None) for action in actions],
            [
                ("joint", (2.0,) * 7),
                ("linear", (100.0, 100.0, 10.0)),
                ("grip", None),
                ("linear", (100.0, 100.0, 30.0)),
                ("joint", (4.0,) * 7),
                ("linear", (200.0, 200.0, 10.0)),
                ("release", None),
                ("linear", (200.0, 200.0, 30.0)),
                ("joint", tuple(HOME)),
            ],
        )
        self.assertEqual(events[0].kind, "started")
        self.assertEqual(events[-1].kind, "completed")

    def test_reverse_exact_order_and_home_final(self):
        result, actions, _events = run_task("B_TO_A")
        self.assertTrue(result.succeeded)
        self.assertEqual(
            [(action[0], action[1] if len(action) > 1 else None) for action in actions],
            [
                ("joint", (4.0,) * 7),
                ("linear", (200.0, 200.0, 10.0)),
                ("grip", None),
                ("linear", (200.0, 200.0, 30.0)),
                ("joint", (2.0,) * 7),
                ("linear", (100.0, 100.0, 10.0)),
                ("release", None),
                ("linear", (100.0, 100.0, 30.0)),
                ("joint", tuple(HOME)),
            ],
        )

    def test_both_directions_use_one_sequence_engine(self):
        source = inspect.getsource(PickPlaceTask)
        self.assertEqual(source.count("def run_prepared"), 1)
        forward = PickPlaceTask(Motion(ActionRecorder()), Gripper(ActionRecorder()), HOME)
        route_ab = forward.prepare(taught_points(), "A_TO_B", 10, 20)
        route_ba = forward.prepare(taught_points(), "B_TO_A", 10, 20)
        self.assertEqual((route_ab.source.name, route_ab.destination.name), ("A", "B"))
        self.assertEqual((route_ba.source.name, route_ba.destination.name), ("B", "A"))

    def test_failure_at_every_action_stops_all_later_steps_and_names_step(self):
        expected_steps = [
            "STEP_1_MOVEJOINT_A_PRIME",
            "STEP_2_DESCEND_A",
            "STEP_2_GRIP_A",
            "STEP_2_RETRACT_A_PRIME",
            "STEP_3_MOVEJOINT_B_PRIME",
            "STEP_4_DESCEND_B",
            "STEP_4_RELEASE_B",
            "STEP_4_RETRACT_B_PRIME",
            "STEP_5_HOME",
        ]
        for index, expected_step in enumerate(expected_steps, start=1):
            with self.subTest(action=index):
                result, actions, events = run_task("A_TO_B", fail_at=index)
                self.assertEqual(result.status, "failed")
                self.assertEqual(result.step, expected_step)
                self.assertEqual(result.reason, "injected failure")
                self.assertEqual(len(actions), index)
                self.assertEqual(events[-1].kind, "failed")

    def test_abort_classification_does_not_continue(self):
        result, actions, _events = run_task("A_TO_B", fail_at=2, aborted=lambda: True)
        self.assertEqual((result.status, result.step), ("aborted", "STEP_2_DESCEND_A"))
        self.assertEqual(len(actions), 2)

    def test_missing_any_required_point_prevents_start(self):
        for missing in ("A", "A'", "B", "B'"):
            with self.subTest(missing=missing):
                points = taught_points()
                del points[missing]
                recorder = ActionRecorder()
                task = PickPlaceTask(Motion(recorder), Gripper(recorder), HOME)
                result = task.run(points, "A_TO_B", 10, 20)
                self.assertEqual((result.status, result.step), ("failed", "VALIDATION"))
                self.assertEqual(recorder.actions, [])

    def test_task_has_no_transport_gui_or_filesystem_dependencies(self):
        source = inspect.getsource(inspect.getmodule(PickPlaceTask))
        for forbidden in (
            "mqtt",
            "PyQt",
            "QtWidgets",
            "phase1_points",
            "json.load",
            "json.dump",
            "Path(",
            "open(",
        ):
            with self.subTest(forbidden=forbidden):
                self.assertNotIn(forbidden, source)


if __name__ == "__main__":
    unittest.main()
