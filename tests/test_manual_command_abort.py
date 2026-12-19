"""Manual commands must never clear an ABORT requested for a running task.

Pure test: RobotApplication methods are extracted from source with ``ast`` so no ROS,
KORD, broker, robot motion, or gripper call is involved.
"""

import ast
import threading
import unittest
from pathlib import Path

ROS_NODE_PATH = Path(__file__).resolve().parents[1] / "kr810_gui" / "application" / "core.py"
MANUAL_COMMANDS = ("move_point", "cartesian_step", "move_linear_pose", "_start_gripper")


def _ros_node_class():
    tree = ast.parse(ROS_NODE_PATH.read_text(encoding="utf-8"))
    return next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "RobotApplication"
    )


def _method(name):
    return next(
        node for node in _ros_node_class().body
        if isinstance(node, ast.FunctionDef) and node.name == name
    )


class _FakeNode:
    pass


def _bind_gate():
    namespace = {}
    module = ast.Module(
        body=[_method("_task_thread_active"), _method("_begin_manual_command")],
        type_ignores=[],
    )
    exec(compile(module, str(ROS_NODE_PATH), "exec"), namespace)
    node = _FakeNode()
    node.logs = []
    node._gui_log = node.logs.append
    node._task_abort = threading.Event()
    node._task_thread = None
    node._task_thread_active = namespace["_task_thread_active"].__get__(node)
    node._begin_manual_command = namespace["_begin_manual_command"].__get__(node)
    return node


class ManualCommandAbortTests(unittest.TestCase):
    def test_manual_commands_do_not_clear_abort_directly(self):
        for name in MANUAL_COMMANDS:
            source = ast.unparse(_method(name))
            with self.subTest(command=name):
                self.assertNotIn("_task_abort.clear", source)
                self.assertIn("_begin_manual_command", source)

    def test_abort_is_preserved_while_task_thread_is_alive(self):
        node = _bind_gate()
        release = threading.Event()
        node._task_thread = threading.Thread(target=release.wait, daemon=True)
        node._task_thread.start()
        try:
            node._task_abort.set()
            self.assertFalse(node._begin_manual_command("HOME"))
            self.assertTrue(node._task_abort.is_set())
            self.assertIn("rejected", node.logs[-1])
        finally:
            release.set()
            node._task_thread.join(timeout=1.0)

    def test_stale_abort_is_cleared_when_no_task_is_running(self):
        node = _bind_gate()
        node._task_abort.set()
        self.assertTrue(node._begin_manual_command("HOME"))
        self.assertFalse(node._task_abort.is_set())


if __name__ == "__main__":
    unittest.main()
