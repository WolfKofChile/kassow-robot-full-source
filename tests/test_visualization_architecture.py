import inspect
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from kr810_gui.model_viewer import RobotModelWidget as CompatibleRobotModelWidget
from kr810_gui.settings.ui import MODEL_RENDER_EPSILON_DEG, MODEL_RENDER_HZ
from kr810_gui.visualization import RobotModelWidget, VisualizationAssets
from kr810_gui.visualization.model import RobotDescriptionLoader


PROJECT_ROOT = Path(__file__).resolve().parents[1]


class VisualizationArchitectureTests(unittest.TestCase):
    def test_compatibility_import_and_modules_are_hardware_independent(self):
        self.assertIs(CompatibleRobotModelWidget, RobotModelWidget)
        source = "\n".join(
            (PROJECT_ROOT / "kr810_gui" / "visualization" / name).read_text(encoding="utf-8")
            for name in ("assets.py", "model.py", "viewer.py")
        )
        for forbidden in (
            "paho", "mqtt", "PickPlaceTask", "MotionController",
            "GripperController", "phase1_points", "TaughtPointRepository",
            "export_start", "import_start", "APP ENABLE",
        ):
            self.assertNotIn(forbidden, source)

    def test_asset_resolution_finds_checked_in_robot_and_tool(self):
        assets = VisualizationAssets(project_root=PROJECT_ROOT)
        model = assets.validate_bundle()
        self.assertEqual(model, (PROJECT_ROOT / "models/kr810/kr810_portable.urdf").resolve())
        tool = model.parent / VisualizationAssets.ONROBOT_MESH
        self.assertTrue(tool.is_file())

    def test_missing_required_assets_fail_clearly(self):
        with tempfile.TemporaryDirectory() as directory:
            assets = VisualizationAssets(project_root=directory, cache_root=Path(directory) / "cache")
            with self.assertRaisesRegex(FileNotFoundError, "visualization description is missing"):
                assets.validate_bundle()

    def test_description_preserves_joint_mapping_and_onrobot_transform(self):
        model = PROJECT_ROOT / "models/kr810/kr810_portable.urdf"
        robot = RobotDescriptionLoader.parse(model)
        actuated = [
            joint.attrib["name"] for joint in robot.findall("joint")
            if joint.attrib.get("type") in ("revolute", "continuous", "prismatic")
        ]
        self.assertEqual(actuated, [f"kassow_joint_{index}" for index in range(1, 3)] +
                         [f"kassow_joint_{index}" for index in range(3, 8)])
        visual = robot.find("./link[@name='onrobot_assembly_link']/visual")
        self.assertEqual(visual.find("origin").attrib,
                         {"rpy": "-1.57079632679 0 0", "xyz": "0 0 -0.0001"})
        self.assertEqual(visual.find("geometry/mesh").attrib["scale"], "0.001 0.001 0.001")
        fixed = robot.find("./joint[@name='kassow_to_onrobot_assembly_joint']")
        self.assertEqual(fixed.attrib["type"], "fixed")
        self.assertEqual(fixed.find("parent").attrib["link"], "kassow_end_effector")

    def test_viewer_accepts_seven_joints_without_rendering_in_signal_slot(self):
        viewer = RobotModelWidget.__new__(RobotModelWidget)
        viewer._pending_joint_positions = [0.0] * 7
        viewer.set_joint_positions([1, 2, 3, 4, 5, 6, 7])
        self.assertEqual(viewer._pending_joint_positions, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])

    def test_render_throttle_and_vtk_cylinder_correction_are_preserved(self):
        source = inspect.getsource(RobotModelWidget)
        self.assertEqual(MODEL_RENDER_HZ, 10.0)
        self.assertEqual(MODEL_RENDER_EPSILON_DEG, 0.03)
        self.assertIn("max(50, int(1000.0 / max(1.0, MODEL_RENDER_HZ)))", source)
        self.assertIn("MODEL_RENDER_EPSILON_DEG", source)
        self.assertIn("tfm.RotateX(90.0)", source)

    def test_ui_forwards_joint_updates_and_keeps_worker_signal_boundary(self):
        source = (PROJECT_ROOT / "kr810_gui/ui/main_window.py").read_text(encoding="utf-8")
        self.assertIn("self.model_viewer.set_joint_positions(pos)", source)
        self.assertIn("model_bundle_signal = Signal(object)", source)
        self.assertIn('name="model-bundle-worker"', source)

    def test_generated_bundle_target_is_cache_not_source_or_ros_install(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            assets = VisualizationAssets(
                project_root=root / "project", cache_root=root / "cache", home=root / "home"
            )
            self.assertTrue(str(assets.cache_bundle_path).startswith(str(root / "cache")))
            self.assertNotIn("/install/", str(assets.cache_bundle_path))
            self.assertNotEqual(assets.cache_bundle_path.parent, assets.source_bundle_dir)


class ViewerPresentationTests(unittest.TestCase):
    def test_background_separates_the_dark_robot_links(self):
        from kr810_gui.visualization import viewer
        r, g, b = viewer.VIEW_BACKGROUND_RGB
        luminance = 0.2126 * r + 0.7152 * g + 0.0722 * b
        self.assertGreater(luminance, 0.10)
        self.assertLess(luminance, 0.20)  # still a dark console surface

    def test_camera_presets_frame_the_robot_closely(self):
        from kr810_gui.visualization import viewer
        self.assertLessEqual(viewer.VIEW_DISTANCE_FACTOR, 1.3)
        source = (PROJECT_ROOT / "kr810_gui" / "visualization" / "viewer.py").read_text(encoding="utf-8")
        self.assertIn("span * VIEW_DISTANCE_FACTOR", source)


if __name__ == "__main__":
    unittest.main()
