"""ROS motion clients and request construction without task sequencing."""


def build_move_joint_request(request_factory, target_joints_deg, speed_deg_s):
    joints = [float(value) for value in target_joints_deg]
    if len(joints) != 7:
        raise ValueError("MoveJoint target must contain seven joint values")
    request = request_factory()
    request.jsconf = joints
    request.ttype = 0  # TT_VEL, deg/s
    request.tvalue = float(speed_deg_s)
    request.bpoint = 0
    request.btype = 1
    request.bvalue = 2.0
    request.sync = 0.0
    request.chaining = 0
    return request


def build_move_linear_request(request_factory, position_mm, orientation_deg, speed_mm_s):
    position = [float(value) for value in position_mm]
    orientation = [float(value) for value in orientation_deg]
    if len(position) != 3 or len(orientation) != 3:
        raise ValueError("MoveLinear target must contain XYZ and RPY")
    request = request_factory()
    request.pos = position
    request.rot = orientation
    request.ref = 1  # BASE frame
    request.ttype = 0  # TT_VEL, mm/s
    request.tvalue = float(speed_mm_s)
    request.bpoint = 0
    request.btype = 1
    request.bvalue = 2.0
    request.sync = 0.0
    request.chaining = 1
    return request


class RosMotionServiceAdapter:
    """Own only MoveJoint/MoveLinear clients and their request types."""

    def __init__(
        self,
        node,
        *,
        move_joint_type,
        move_linear_type,
        move_joint_service,
        move_linear_service,
        callback_group,
    ):
        self._move_joint_request = move_joint_type.Request
        self._move_linear_request = move_linear_type.Request
        self.move_joint_client = node.create_client(
            move_joint_type, move_joint_service, callback_group=callback_group
        )
        self.move_linear_client = node.create_client(
            move_linear_type, move_linear_service, callback_group=callback_group
        )

    def move_joint_request(self, target_joints_deg, speed_deg_s):
        return build_move_joint_request(
            self._move_joint_request, target_joints_deg, speed_deg_s
        )

    def move_linear_request(self, position_mm, orientation_deg, speed_mm_s):
        return build_move_linear_request(
            self._move_linear_request, position_mm, orientation_deg, speed_mm_s
        )
