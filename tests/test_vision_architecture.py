"""Vision is an observer: import boundaries in both directions (AST scan).

Every import is resolved to absolute module names, including the imported
names of ``from X import Y`` (``X.Y``) and relative forms such as
``from .. import robot``, so aliasing cannot hide a forbidden dependency.
"""

import ast
import unittest
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[1] / "kr810_gui"
FORBIDDEN_IN_VISION = (
    "PySide6", "rclpy", "paho", "ultralytics", "torch", "onnxruntime",
    "kr810_gui.application", "kr810_gui.tasks", "kr810_gui.robot", "kr810_gui.kord",
    "kr810_gui.mqtt", "kr810_gui.ros", "kr810_gui.ros_node", "kr810_gui.ui",
    "kr810_gui.runtime", "kr810_gui.simulation", "kr810_gui.offline", "kr810_gui.telemetry",
)
CONTROL_PACKAGES = ("application", "tasks", "robot", "kord", "mqtt", "ros", "telemetry", "runtime", "simulation")


def package_of(path):
    """Dotted package for a file under kr810_gui (``kr810_gui.vision`` for vision/x.py)."""
    relative = path.resolve().relative_to(PACKAGE_ROOT.parent).with_suffix("")
    parts = list(relative.parts)
    return ".".join(parts[:-1]) if parts[-1] != "__init__" else ".".join(parts[:-1])


def absolute_imports(source, package):
    """All absolute module names a source imports (``from X import Y`` yields X and X.Y)."""
    names = []
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Import):
            names.extend(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                base = package.split(".")
                base = base[: len(base) - (node.level - 1)]
                module = ".".join(base + ([node.module] if node.module else []))
            else:
                module = node.module or ""
            names.append(module)
            names.extend(f"{module}.{alias.name}" for alias in node.names if alias.name != "*")
    return names


def matches(name, prefixes):
    return any(name == prefix or name.startswith(prefix + ".") for prefix in prefixes)


def vision_files():
    return sorted((PACKAGE_ROOT / "vision").rglob("*.py"))


def control_files():
    files = [PACKAGE_ROOT / "ros_node.py"]
    for package in CONTROL_PACKAGES:
        files += sorted((PACKAGE_ROOT / package).rglob("*.py"))
    return files


class ResolverSelfTests(unittest.TestCase):
    """The scanner itself must catch the aliasing forms a reviewer could miss."""

    def test_relative_and_aliased_forms_are_resolved(self):
        cases = {
            ("from .. import robot", "kr810_gui.vision"): "kr810_gui.robot",
            ("from ..robot import motion", "kr810_gui.vision"): "kr810_gui.robot.motion",
            ("from kr810_gui import robot", "kr810_gui.vision"): "kr810_gui.robot",
            ("import kr810_gui.mqtt.transport as t", "kr810_gui.vision"): "kr810_gui.mqtt.transport",
            ("from .. import vision", "kr810_gui.robot"): "kr810_gui.vision",
            ("from ...vision.types import Frame", "kr810_gui.vision.sub"): "kr810_gui.vision.types",
        }
        for (source, package), expected in cases.items():
            with self.subTest(source=source):
                self.assertIn(expected, absolute_imports(source, package))

    def test_package_of(self):
        self.assertEqual(package_of(PACKAGE_ROOT / "vision" / "pipeline.py"), "kr810_gui.vision")
        self.assertEqual(package_of(PACKAGE_ROOT / "vision" / "__init__.py"), "kr810_gui.vision")


class VisionArchitectureTests(unittest.TestCase):
    def test_vision_imports_no_qt_ros_mqtt_control_or_yolo(self):
        files = vision_files()
        self.assertGreaterEqual(len(files), 6)
        for path in files:
            for name in absolute_imports(path.read_text(encoding="utf-8"), package_of(path)):
                with self.subTest(file=path.name, module=name):
                    self.assertFalse(matches(name, FORBIDDEN_IN_VISION))

    def test_control_packages_never_import_vision(self):
        for path in control_files():
            for name in absolute_imports(path.read_text(encoding="utf-8"), package_of(path)):
                with self.subTest(file=str(path.relative_to(PACKAGE_ROOT)), module=name):
                    self.assertFalse(matches(name, ("kr810_gui.vision", "kr810_gui.settings.vision")))

    def test_settings_vision_has_no_runtime_imports(self):
        path = PACKAGE_ROOT / "settings" / "vision.py"
        for name in absolute_imports(path.read_text(encoding="utf-8"), package_of(path)):
            self.assertFalse(matches(name, ("cv2", "numpy", "PySide6", "ultralytics", "torch", "onnxruntime")))


if __name__ == "__main__":
    unittest.main()
