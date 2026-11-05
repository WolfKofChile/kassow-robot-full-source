"""Vision is an observer: import boundaries in both directions (AST scan)."""

import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "kr810_gui"
FORBIDDEN_IN_VISION = (
    "PySide6", "rclpy", "paho", "ultralytics", "torch", "onnxruntime",
    "kr810_gui.application", "kr810_gui.tasks", "kr810_gui.robot", "kr810_gui.kord",
    "kr810_gui.mqtt", "kr810_gui.ros", "kr810_gui.ros_node",
)
RELATIVE_FORBIDDEN = ("application", "tasks", "robot", "kord", "mqtt", "ros", "ros_node", "ui")
CONTROL_PACKAGES = ("application", "tasks", "robot", "kord", "mqtt", "ros", "telemetry")


def imports(path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield 0, alias.name
        elif isinstance(node, ast.ImportFrom):
            yield node.level, node.module or ""


class VisionArchitectureTests(unittest.TestCase):
    def test_vision_imports_no_qt_ros_mqtt_control_or_yolo(self):
        for path in sorted((ROOT / "vision").glob("*.py")):
            for level, module in imports(path):
                with self.subTest(file=path.name, module=module):
                    if level == 0:
                        self.assertFalse(any(module == f or module.startswith(f + ".") for f in FORBIDDEN_IN_VISION))
                    elif level >= 2:  # from ..x import
                        self.assertNotIn(module.split(".")[0], RELATIVE_FORBIDDEN)

    def test_control_packages_never_import_vision(self):
        files = [ROOT / "ros_node.py"]
        for package in CONTROL_PACKAGES:
            files += sorted((ROOT / package).rglob("*.py"))
        for path in files:
            for level, module in imports(path):
                with self.subTest(file=str(path.relative_to(ROOT)), module=module):
                    self.assertNotIn("vision", module.split("."))

    def test_settings_vision_has_no_runtime_imports(self):
        for level, module in imports(ROOT / "settings" / "vision.py"):
            self.assertNotIn(module.split(".")[0], ("cv2", "numpy", "PySide6", "ultralytics", "torch"))


if __name__ == "__main__":
    unittest.main()
