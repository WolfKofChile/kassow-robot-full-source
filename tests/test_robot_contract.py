import ast
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = ROOT / "kr810_gui" / "settings" / "motion.py"
ROS_NODE_PATH = ROOT / "kr810_gui" / "ros_node.py"
APP_CORE_PATH = ROOT / "kr810_gui" / "application" / "core.py"
ROS_SERVICES_PATH = ROOT / "kr810_gui" / "ros" / "services.py"
MOTION_CONTROLLER_PATH = ROOT / "kr810_gui" / "robot" / "motion.py"
PICK_PLACE_TASK_PATH = ROOT / "kr810_gui" / "tasks" / "pick_place.py"


def parsed(path):
    return ast.parse(path.read_text(encoding="utf-8"), filename=str(path))


def assignment_value(tree, name):
    for node in tree.body:
        if isinstance(node, ast.Assign):
            if any(isinstance(target, ast.Name) and target.id == name for target in node.targets):
                return ast.literal_eval(node.value)
    raise AssertionError(f"assignment {name!r} not found")


def class_method(tree, class_name, method_name):
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name == class_name:
            for child in node.body:
                if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)) and child.name == method_name:
                    return child
    raise AssertionError(f"{class_name}.{method_name} not found")


class RobotMotionContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config_tree = parsed(CONFIG_PATH)
        cls.ros_tree = parsed(ROS_NODE_PATH)
        cls.app_tree = parsed(APP_CORE_PATH)
        cls.ros_services_tree = parsed(ROS_SERVICES_PATH)
        cls.motion_tree = parsed(MOTION_CONTROLLER_PATH)
        cls.pick_place_tree = parsed(PICK_PLACE_TASK_PATH)

    def test_home_joint_pose_is_exact(self):
        self.assertEqual(
            assignment_value(self.config_tree, "HOME_JOINTS_DEG"),
            [0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0],
        )

    def test_bidirectional_task_uses_preserved_hybrid_sequence(self):
        method = class_method(self.app_tree, "RobotApplication", "run_phase1_pick_place")
        source = ast.unparse(method)
        self.assertIn("task = PickPlaceTask", source)
        self.assertIn("task.prepare(points, direction, joint_speed, linear_speed)", source)
        self.assertIn("result = task.run_prepared(route)", source)

        sequence = class_method(
            self.pick_place_tree, "PickPlaceTask", "run_prepared"
        )
        operations = []
        for node in ast.walk(sequence):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                if node.func.attr in {"move_joint", "move_linear", "grip", "release"}:
                    operations.append((node.lineno, node.func.attr))
        operations = [operation for _line, operation in sorted(operations)]
        self.assertEqual(
            operations,
            [
                "move_joint",
                "move_linear",
                "grip",
                "move_linear",
                "move_joint",
                "move_linear",
                "release",
                "move_linear",
                "move_joint",
            ],
        )

    def test_move_joint_uses_velocity_and_direct_kord_arrival_gating(self):
        wrapper = class_method(self.app_tree, "RobotApplication", "_execute_move")
        self.assertIn("self.motion_controller.move_joint", ast.unparse(wrapper))
        method = class_method(self.motion_tree, "MotionController", "move_joint")
        source = ast.unparse(method)

        self.assertIn("self.kord.wait_for_feedback(timeout_sec=5.0)", source)
        self.assertIn("self.kord.live()", source)
        self.assertIn("self.ros_motion.move_joint_request", source)
        self.assertIn("self.joint_state_fresh()", source)
        self.assertIn("self.reached(request.jsconf)", source)
        self.assertIn("if service_done and target_arrived", source)
        self.assertNotIn("requested_duration", source)

    def test_move_linear_uses_velocity_and_physical_pose_arrival(self):
        wrapper = class_method(self.app_tree, "RobotApplication", "_execute_linear_target")
        self.assertIn("self.motion_controller.move_linear", ast.unparse(wrapper))
        method = class_method(self.motion_tree, "MotionController", "move_linear")
        source = ast.unparse(method)

        self.assertIn("self.ros_motion.move_linear_request", source)
        self.assertIn("pose = self.get_tcp_pose()", source)
        self.assertIn("pos_error <= CARTESIAN_POSITION_TOLERANCE_MM", source)
        self.assertIn("rot_error <= CARTESIAN_ORIENTATION_TOLERANCE_DEG", source)
        self.assertIn("if service_done and target_arrived", source)
        self.assertNotIn("requested_duration", source)

    def test_ros_node_is_a_thin_binding_of_the_application_core(self):
        node = next(
            n for n in self.ros_tree.body if isinstance(n, ast.ClassDef) and n.name == "RosNode"
        )
        bases = {ast.unparse(base) for base in node.bases}
        self.assertEqual(bases, {"Node", "RobotApplication"})
        source = ast.unparse(node)
        self.assertIn("self._init_application(", source)
        for forbidden in ("run_phase1_pick_place", "PickPlaceTask", "MqttWorkflow"):
            self.assertNotIn(forbidden, source)

    def test_ros_adapter_preserves_velocity_request_contract(self):
        joint = ast.unparse(
            class_method_from_module(
                self.ros_services_tree, "build_move_joint_request"
            )
        )
        linear = ast.unparse(
            class_method_from_module(
                self.ros_services_tree, "build_move_linear_request"
            )
        )
        self.assertIn("request.ttype = 0", joint)
        self.assertIn("request.tvalue = float(speed_deg_s)", joint)
        self.assertIn("request.ttype = 0", linear)
        self.assertIn("request.tvalue = float(speed_mm_s)", linear)


def class_method_from_module(tree, function_name):
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == function_name:
            return node
    raise AssertionError(f"function {function_name!r} not found")


if __name__ == "__main__":
    unittest.main()
