"""Direction-independent bidirectional pick/place sequencing."""

from dataclasses import dataclass

from ..runtime.validation import validate_vertical_pair
from ..settings.motion import PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC


@dataclass(frozen=True)
class TaughtPoint:
    name: str
    joints_deg: tuple
    position_mm: tuple
    orientation_deg: tuple


@dataclass(frozen=True)
class PickPlaceRoute:
    source: TaughtPoint
    source_approach: TaughtPoint
    destination: TaughtPoint
    destination_approach: TaughtPoint
    joint_speed_deg_s: float
    linear_speed_mm_s: float
    direction_text: str
    task_name: str


@dataclass(frozen=True)
class TaskEvent:
    kind: str
    step: str = ""
    message: str = ""
    error: str = ""


@dataclass(frozen=True)
class TaskResult:
    status: str
    step: str = ""
    reason: str = ""

    @property
    def succeeded(self):
        return self.status == "completed"


class PickPlaceTask:
    """Run one route using only application-facing motion and gripper APIs."""

    _FORWARD = {"A_TO_B", "A2B", "FORWARD", "AB"}
    _REVERSE = {"B_TO_A", "B2A", "REVERSE", "BA"}

    def __init__(self, motion, gripper, home_joints, *, aborted=None, on_event=None):
        self.motion = motion
        self.gripper = gripper
        self.home_joints = tuple(float(value) for value in home_joints)
        if len(self.home_joints) != 7:
            raise ValueError("HOME must contain seven joints")
        self.aborted = aborted or (lambda: False)
        self.on_event = on_event

    def _emit(self, kind, step="", message="", error=""):
        event = TaskEvent(kind, step, message, error)
        if callable(self.on_event):
            self.on_event(event)
        return event

    @staticmethod
    def _point(name, raw):
        if not isinstance(raw, dict):
            raise ValueError(f"{name} taught point is missing")
        joints = tuple(float(value) for value in raw.get("joints", ()))
        tcp = raw.get("tcp")
        if len(joints) != 7:
            raise ValueError(f"{name} must contain 7 joints")
        if not isinstance(tcp, dict):
            raise ValueError(f"{name} TCP pose is missing; re-capture {name}")
        try:
            position = tuple(float(value) for value in tcp["pos"])
            orientation = tuple(float(value) for value in tcp["rot"])
        except Exception as exc:
            raise ValueError(f"invalid {name} TCP pose") from exc
        if len(position) != 3 or len(orientation) != 3:
            raise ValueError(f"{name} TCP pose must contain XYZ and RPY")
        return TaughtPoint(name, joints, position, orientation)

    def prepare(self, points, direction, joint_speed, linear_speed):
        key = str(direction).strip().upper().replace("-", "_").replace(" ", "_")
        if key in self._FORWARD:
            source_name, destination_name = "A", "B"
            direction_text = "A -> B"
            task_name = "Phase 1 Forward A -> B"
        elif key in self._REVERSE:
            source_name, destination_name = "B", "A"
            direction_text = "B -> A"
            task_name = "Phase 1 Reverse B -> A"
        else:
            raise ValueError(f"unsupported direction {direction!r}")

        parsed = {
            name: self._point(name, points.get(name) if isinstance(points, dict) else None)
            for name in ("A", "A'", "B", "B'")
        }
        for station in ("A", "B"):
            point = parsed[station]
            approach = parsed[f"{station}'"]
            ok, reason = validate_vertical_pair(
                station,
                {"pos": list(point.position_mm), "rot": list(point.orientation_deg)},
                f"{station}'",
                {
                    "pos": list(approach.position_mm),
                    "rot": list(approach.orientation_deg),
                },
            )
            if not ok:
                raise ValueError(reason)

        return PickPlaceRoute(
            source=parsed[source_name],
            source_approach=parsed[f"{source_name}'"],
            destination=parsed[destination_name],
            destination_approach=parsed[f"{destination_name}'"],
            joint_speed_deg_s=float(joint_speed),
            linear_speed_mm_s=float(linear_speed),
            direction_text=direction_text,
            task_name=task_name,
        )

    def run(self, points, direction, joint_speed, linear_speed):
        try:
            route = self.prepare(points, direction, joint_speed, linear_speed)
        except (TypeError, ValueError) as exc:
            self._emit("failed", "VALIDATION", error=str(exc))
            return TaskResult("failed", "VALIDATION", str(exc))
        return self.run_prepared(route)

    def _failure(self, step, reason):
        status = "aborted" if self.aborted() else "failed"
        self._emit(status, step, error=str(reason))
        return TaskResult(status, step, str(reason))

    def run_prepared(self, route):
        source = route.source
        source_approach = route.source_approach
        destination = route.destination
        destination_approach = route.destination_approach
        prefix = f"Phase 1 {route.direction_text}"

        self._emit("started", message=f"{route.direction_text} hybrid task started")

        step = f"STEP_1_MOVEJOINT_{source.name}_PRIME"
        self._emit("step_changed", step, f"1/5  MoveJoint -> {source_approach.name} PICK approach")
        ok, reason = self.motion.move_joint(
            source_approach.joints_deg,
            route.joint_speed_deg_s,
            f"{prefix} - MOVEJOINT TO {source_approach.name}",
        )
        if not ok:
            return self._failure(step, reason)

        self._emit(
            "step_changed",
            f"STEP_2_PICK_{source.name}_LINEAR",
            f"2/5  MoveLinear {source_approach.name} -> {source.name} -> GRIP -> {source_approach.name}",
        )
        step = f"STEP_2_DESCEND_{source.name}"
        ok, reason = self.motion.move_linear(
            source.position_mm,
            source.orientation_deg,
            route.linear_speed_mm_s,
            f"{prefix} - MOVELINEAR DESCEND {source.name}",
            PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC,
        )
        if not ok:
            return self._failure(step, reason)
        step = f"STEP_2_GRIP_{source.name}"
        ok, reason = self.gripper.grip()
        if not ok:
            return self._failure(step, reason)
        self._emit("action_completed", step, f"{prefix} - GRIP at {source.name} complete: {reason}")
        step = f"STEP_2_RETRACT_{source.name}_PRIME"
        ok, reason = self.motion.move_linear(
            source_approach.position_mm,
            source_approach.orientation_deg,
            route.linear_speed_mm_s,
            f"{prefix} - MOVELINEAR RETRACT {source_approach.name}",
            PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC,
        )
        if not ok:
            return self._failure(step, reason)

        step = f"STEP_3_MOVEJOINT_{destination.name}_PRIME"
        self._emit(
            "step_changed",
            step,
            f"3/5  MoveJoint {source_approach.name} -> {destination_approach.name} carrying transfer",
        )
        ok, reason = self.motion.move_joint(
            destination_approach.joints_deg,
            route.joint_speed_deg_s,
            f"{prefix} - MOVEJOINT {source_approach.name} TO {destination_approach.name}",
        )
        if not ok:
            return self._failure(step, reason)

        self._emit(
            "step_changed",
            f"STEP_4_PLACE_{destination.name}_LINEAR",
            f"4/5  MoveLinear {destination_approach.name} -> {destination.name} -> RELEASE -> {destination_approach.name}",
        )
        step = f"STEP_4_DESCEND_{destination.name}"
        ok, reason = self.motion.move_linear(
            destination.position_mm,
            destination.orientation_deg,
            route.linear_speed_mm_s,
            f"{prefix} - MOVELINEAR DESCEND {destination.name}",
            PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC,
        )
        if not ok:
            return self._failure(step, reason)
        step = f"STEP_4_RELEASE_{destination.name}"
        ok, reason = self.gripper.release()
        if not ok:
            return self._failure(step, reason)
        self._emit("action_completed", step, f"{prefix} - RELEASE at {destination.name} complete: {reason}")
        step = f"STEP_4_RETRACT_{destination.name}_PRIME"
        ok, reason = self.motion.move_linear(
            destination_approach.position_mm,
            destination_approach.orientation_deg,
            route.linear_speed_mm_s,
            f"{prefix} - MOVELINEAR RETRACT {destination_approach.name}",
            PHASE1_LINEAR_NO_PROGRESS_TIMEOUT_SEC,
        )
        if not ok:
            return self._failure(step, reason)

        step = "STEP_5_HOME"
        self._emit("step_changed", step, f"5/5  MoveJoint {destination_approach.name} -> HOME")
        ok, reason = self.motion.move_joint(
            self.home_joints,
            route.joint_speed_deg_s,
            f"{prefix} - MOVEJOINT FINAL HOME",
        )
        if not ok:
            return self._failure(step, reason)
        if self.aborted():
            return self._failure("AFTER_HOME", "task aborted")

        message = (
            f"{route.direction_text} hybrid cycle complete: "
            "local vertical MoveLinear + long MoveJoint transfer"
        )
        self._emit("completed", message=message)
        return TaskResult("completed")


def check_start_pose(current_joints, candidates, tolerance_deg):
    """Return ``(ok, nearest_name, max_error_deg)`` for the cycle start gate.

    Without motion planning, the first MoveJoint (current -> source approach)
    is only predictable from a known pose. ``candidates`` maps a pose name to
    seven joint values (HOME and the source approach). ``ok`` is True when the
    largest joint difference to any candidate is within ``tolerance_deg``.
    """
    current = [float(value) for value in current_joints]
    if len(current) < 7:
        return False, "", float("inf")
    best_name, best_error = "", float("inf")
    for name, joints in candidates.items():
        values = [float(value) for value in joints]
        if len(values) != 7:
            continue
        error = max(abs(current[i] - values[i]) for i in range(7))
        if error < best_error:
            best_name, best_error = name, error
    return best_error <= float(tolerance_deg), best_name, best_error
