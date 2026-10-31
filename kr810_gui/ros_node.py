#!/usr/bin/env python3
"""ROS 2 binding of the KR810 application to the real robot.

All application decisions live in :class:`kr810_gui.application.core.RobotApplication`.
This module only creates the ROS interfaces (state subscriptions, jog
publisher, MoveJoint/MoveLinear/digital-output clients, timers), the direct
KORD realtime adapter and the Paho MQTT transport, and hands them to the
shared application core.

Important semantics (enforced in the core and the robot controllers):

- A successful MoveJoint service response means the command was accepted.
  Completion is reported only after sensed joint positions reach target.
- ABORT TASK is a software sequence abort. It stops jog publication and
  prevents subsequent task steps, but it is NOT a safety-rated robot stop
  and does not claim to cancel an already accepted MoveJoint.
- Gripper completion is physical-feedback aware when a checker is supplied;
  otherwise it waits for the digital-output pulse plus a fallback settle
  time and labels that state accordingly.
"""

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from sensor_msgs.msg import JointState
from kr_msgs.msg import JogJoint, SystemState
from kr_msgs.srv import MoveJoint, MoveLinear, SetDiscreteOutput

from .application.core import RobotApplication
from .kord.realtime import KordRealtimeAdapter
from .mqtt.transport import MqttTransport
from .ros.services import RosMotionServiceAdapter
from .ros.state import RosStateSubscriptionAdapter
from .settings.kord import KORD_ROBOT_IP, KORD_ROBOT_PORT, KORD_SESSION_ID
from .settings.mqtt import MQTT_HOST, MQTT_PASSWORD, MQTT_PORT, MQTT_QOS, MQTT_USERNAME
from .settings.ros import (
    DIGITAL_OUTPUT_SERVICE,
    JOG_TOPIC,
    JOINT_STATE_TOPIC,
    MOVE_JOINT_SERVICE,
    MOVE_LINEAR_SERVICE,
    SYSTEM_STATE_TOPIC,
)


class RosNode(Node, RobotApplication):
    """ROS/MQTT backend for the KR810 GUI (real robot)."""

    backend_name = "ROS 2"

    def __init__(self):
        Node.__init__(self, "kassow_gui")

        # Keep realtime state/joint callbacks independent from long-running
        # motion service traffic so UI/model updates never freeze while a
        # MoveJoint service request is active.
        self._state_group = ReentrantCallbackGroup()
        self._motion_group = ReentrantCallbackGroup()
        self._io_group = ReentrantCallbackGroup()

        kord = KordRealtimeAdapter(
            robot_ip=KORD_ROBOT_IP,
            robot_port=KORD_ROBOT_PORT,
            session_id=KORD_SESSION_ID,
            on_sample=self._on_kord_sample,
            on_log=self._gui_log,
        )
        ros_motion = RosMotionServiceAdapter(
            self,
            move_joint_type=MoveJoint,
            move_linear_type=MoveLinear,
            move_joint_service=MOVE_JOINT_SERVICE,
            move_linear_service=MOVE_LINEAR_SERVICE,
            callback_group=self._motion_group,
        )
        gripper_client = self.create_client(
            SetDiscreteOutput, DIGITAL_OUTPUT_SERVICE, callback_group=self._io_group
        )
        self.jog_pub = self.create_publisher(JogJoint, JOG_TOPIC, 10)

        self._init_application(
            kord=kord,
            ros_motion=ros_motion,
            gripper_client=gripper_client,
            gripper_request_factory=SetDiscreteOutput.Request,
            mqtt_transport=MqttTransport(
                host=MQTT_HOST,
                port=MQTT_PORT,
                username=MQTT_USERNAME,
                password=MQTT_PASSWORD,
                qos=MQTT_QOS,
            ),
        )

        # Subscriptions are created after the core exists because their
        # callbacks update core state.
        self.ros_state = RosStateSubscriptionAdapter(
            self,
            system_state_type=SystemState,
            joint_state_type=JointState,
            system_state_topic=SYSTEM_STATE_TOPIC,
            joint_state_topic=JOINT_STATE_TOPIC,
            system_state_callback=self.state_callback,
            joint_state_callback=self.joint_state_callback,
            callback_group=self._state_group,
            qos=20,
        )
        self.create_timer(0.01, self.publish_jog, callback_group=self._state_group)
        self.create_timer(1.0, self._ensure_realtime_joint_bridge, callback_group=self._state_group)

    # ------------------------------------------------------------------
    # Hardware binding
    # ------------------------------------------------------------------
    def _publish_jog_velocities(self, jsvel):
        msg = JogJoint()
        msg.jsvel = [float(value) for value in jsvel]
        self.jog_pub.publish(msg)

    def _log_warning(self, text):
        self.get_logger().warning(str(text))
        self._gui_log(text)

    # ------------------------------------------------------------------
    # KORD helper compatibility wrappers
    # ------------------------------------------------------------------
    def _native_kord_paths(self):
        return self.kord.native_paths()

    def _build_direct_kord_reader(self):
        return self.kord.build_reader()

    def _start_direct_kord_reader(self):
        return self.kord.start_reader()

    def _verify_direct_kord_reader(self, proc):
        return self.kord.verify_reader(proc)

    def _read_kord_joint_stdout(self, proc):
        return self.kord.read_stdout(proc)

    def _read_kord_joint_stderr(self, proc):
        return self.kord.read_stderr(proc)

    def _start_ros_joint_bridge_fallback(self):
        return self.kord.start_ros_fallback()
