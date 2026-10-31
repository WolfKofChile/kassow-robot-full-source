"""ROS state subscription registration and pure joint normalization."""

import math
import re
from dataclasses import dataclass


@dataclass(frozen=True)
class NormalizedSystemState:
    sensed_joints_deg: tuple
    tcp_position: tuple
    tcp_orientation: tuple
    robot_state: str
    robot_mode: str


def normalize_system_state(message):
    sensed = tuple(float(value) for value in list(message.sensed_pos))
    tcp_position = tuple(float(value) for value in list(getattr(message, "pos", []))[:3])
    tcp_orientation = tuple(float(value) for value in list(getattr(message, "rot", []))[:3])
    robot_state = getattr(message, "robot_state", None)
    robot_mode = getattr(message, "robot_mode", None)
    return NormalizedSystemState(
        sensed_joints_deg=sensed,
        tcp_position=tcp_position,
        tcp_orientation=tcp_orientation,
        robot_state=str(getattr(robot_state, "str", robot_state or "Unknown")),
        robot_mode=str(getattr(robot_mode, "str", robot_mode or "Unknown")),
    )


def ordered_joint_positions(positions, names):
    values = [float(value) for value in list(positions)]
    joint_names = [str(value) for value in list(names)]
    if len(values) < 7:
        return None
    if len(joint_names) == len(values):
        slots = {}
        for name, value in zip(joint_names, values):
            matches = re.findall(r"(\d+)", name)
            if not matches:
                continue
            index = int(matches[-1])
            if 1 <= index <= 7 and index not in slots:
                slots[index] = value
        if len(slots) == 7:
            return [slots[index] for index in range(1, 8)]
    return values[:7]


def normalize_joint_positions(ordered, reference_deg=None):
    values = [float(value) for value in ordered]
    if len(values) < 7:
        return None
    if reference_deg is not None:
        reference = [float(value) for value in reference_deg]
        if len(reference) >= 7:
            raw_error = max(abs(values[index] - reference[index]) for index in range(7))
            degrees = [math.degrees(value) for value in values]
            degree_error = max(
                abs(degrees[index] - reference[index]) for index in range(7)
            )
            return degrees if degree_error < raw_error else values[:7]
    return (
        [math.degrees(value) for value in values[:7]]
        if max(abs(value) for value in values[:7]) <= (2.0 * math.pi + 0.5)
        else values[:7]
    )


class RosStateSubscriptionAdapter:
    """Own registration of robot-state subscriptions, not application state."""

    def __init__(
        self,
        node,
        *,
        system_state_type,
        joint_state_type,
        system_state_topic,
        joint_state_topic,
        system_state_callback,
        joint_state_callback,
        callback_group,
        qos=20,
    ):
        self.system_state_subscription = node.create_subscription(
            system_state_type,
            system_state_topic,
            system_state_callback,
            qos,
            callback_group=callback_group,
        )
        self.joint_state_subscription = node.create_subscription(
            joint_state_type,
            joint_state_topic,
            joint_state_callback,
            qos,
            callback_group=callback_group,
        )
