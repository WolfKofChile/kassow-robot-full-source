import math
import unittest

from kr810_gui.ros.services import (
    RosMotionServiceAdapter,
    build_move_joint_request,
    build_move_linear_request,
)
from kr810_gui.ros.state import (
    RosStateSubscriptionAdapter,
    normalize_joint_positions,
    normalize_system_state,
    ordered_joint_positions,
)


class Request:
    pass


class ServiceType:
    Request = Request


class FakeNode:
    def __init__(self):
        self.clients = []
        self.subscriptions = []

    def create_client(self, service_type, name, **kwargs):
        client = (service_type, name, kwargs)
        self.clients.append(client)
        return client

    def create_subscription(self, message_type, topic, callback, qos, **kwargs):
        subscription = (message_type, topic, callback, qos, kwargs)
        self.subscriptions.append(subscription)
        return subscription


class RosAdapterTests(unittest.TestCase):
    def test_system_state_data_normalization_preserves_values_and_units(self):
        class Label:
            def __init__(self, value):
                self.str = value

        class Message:
            sensed_pos = [1, 2, 3, 4, 5, 6, 7]
            pos = [100, 200, 300]
            rot = [180, 0, 90]
            robot_state = Label("Running")
            robot_mode = Label("Auto")

        normalized = normalize_system_state(Message())
        self.assertEqual(normalized.sensed_joints_deg, (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0))
        self.assertEqual(normalized.tcp_position, (100.0, 200.0, 300.0))
        self.assertEqual(normalized.tcp_orientation, (180.0, 0.0, 90.0))
        self.assertEqual((normalized.robot_state, normalized.robot_mode), ("Running", "Auto"))

    def test_move_joint_request_preserves_units_and_tt_vel(self):
        values = [-6, -14, 4, 108, 0, 77, -1.5]
        request = build_move_joint_request(Request, values, 12.5)
        self.assertEqual(request.jsconf, [-6.0, -14.0, 4.0, 108.0, 0.0, 77.0, -1.5])
        self.assertEqual(request.ttype, 0)
        self.assertEqual(request.tvalue, 12.5)
        self.assertEqual(
            (request.bpoint, request.btype, request.bvalue, request.sync, request.chaining),
            (0, 1, 2.0, 0.0, 0),
        )

    def test_move_joint_requires_seven_values(self):
        with self.assertRaisesRegex(ValueError, "seven"):
            build_move_joint_request(Request, [0.0] * 6, 10.0)

    def test_move_linear_request_preserves_units_frame_and_tt_vel(self):
        request = build_move_linear_request(
            Request, [100, 200.5, -30], [180, 0, 90], 75
        )
        self.assertEqual(request.pos, [100.0, 200.5, -30.0])
        self.assertEqual(request.rot, [180.0, 0.0, 90.0])
        self.assertEqual(request.ref, 1)
        self.assertEqual(request.ttype, 0)
        self.assertEqual(request.tvalue, 75.0)
        self.assertEqual(
            (request.bpoint, request.btype, request.bvalue, request.sync, request.chaining),
            (0, 1, 2.0, 0.0, 1),
        )

    def test_move_linear_requires_xyz_and_rpy(self):
        with self.assertRaisesRegex(ValueError, "XYZ and RPY"):
            build_move_linear_request(Request, [1, 2], [3, 4, 5], 10)

    def test_motion_adapter_owns_clients_and_builders(self):
        node = FakeNode()
        adapter = RosMotionServiceAdapter(
            node,
            move_joint_type=ServiceType,
            move_linear_type=ServiceType,
            move_joint_service="/joint",
            move_linear_service="/linear",
            callback_group="motion-group",
        )
        self.assertEqual(len(node.clients), 2)
        self.assertIs(adapter.move_joint_client, node.clients[0])
        self.assertIs(adapter.move_linear_client, node.clients[1])
        self.assertEqual(adapter.move_joint_request([0] * 7, 9).tvalue, 9.0)

    def test_state_adapter_registers_both_subscriptions(self):
        node = FakeNode()
        callback = lambda message: message
        adapter = RosStateSubscriptionAdapter(
            node,
            system_state_type=object,
            joint_state_type=list,
            system_state_topic="/state",
            joint_state_topic="/joints",
            system_state_callback=callback,
            joint_state_callback=callback,
            callback_group="state-group",
        )
        self.assertEqual(len(node.subscriptions), 2)
        self.assertIs(adapter.system_state_subscription, node.subscriptions[0])
        self.assertIs(adapter.joint_state_subscription, node.subscriptions[1])

    def test_joint_order_and_unit_normalization_are_preserved(self):
        positions = [0.7, 0.1, 0.4, 0.2, 0.6, 0.3, 0.5]
        names = ["joint_7", "joint_1", "joint_4", "joint_2", "joint_6", "joint_3", "joint_5"]
        ordered = ordered_joint_positions(positions, names)
        self.assertEqual(ordered, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])
        degrees = normalize_joint_positions(ordered)
        self.assertAlmostEqual(degrees[0], math.degrees(0.1))
        self.assertEqual(normalize_joint_positions([10] * 7), [10.0] * 7)


if __name__ == "__main__":
    unittest.main()
