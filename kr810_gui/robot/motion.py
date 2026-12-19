"""Motion execution requiring both ROS handling and physical feedback."""

import math
import time

from ..settings.motion import (
    CARTESIAN_ARRIVAL_MARGIN_SEC,
    CARTESIAN_ORIENTATION_TOLERANCE_DEG,
    CARTESIAN_POSITION_TOLERANCE_MM,
    CARTESIAN_STABLE_SAMPLES,
    KORD_ARRIVAL_MAX_AGE_SEC,
    KORD_LOSS_TIMEOUT_SEC,
    MAX_CARTESIAN_STEP_MM,
    MAX_PHASE1_CARTESIAN_SPEED_MM_S,
    MOTION_ARRIVAL_TIMEOUT_SEC,
    MOTION_RESPONSE_MARGIN_SEC,
    MOTION_RESPONSE_TIMEOUT_SEC,
    MOTION_STABLE_SAMPLES,
    MOTION_TOLERANCE_DEG,
    MOVE_POST_ARRIVAL_RESPONSE_GRACE_SEC,
    MOVE_SERVICE_HARD_TIMEOUT_SEC,
    PHASE1_LINEAR_PROGRESS_POS_EPS_MM,
    PHASE1_LINEAR_PROGRESS_ROT_EPS_DEG,
)


class MotionController:
    """Execute ROS motion while independently requiring realtime arrival."""

    def __init__(
        self,
        *,
        ros_motion,
        kord,
        enabled,
        aborted,
        state_fresh,
        joint_state_fresh,
        get_joints,
        get_tcp_pose,
        motion_lock,
        set_busy=None,
        log=None,
        master_speed=None,
        monotonic=time.monotonic,
        sleep=time.sleep,
    ):
        self.ros_motion = ros_motion
        self.kord = kord
        self.enabled = enabled
        self.aborted = aborted
        self.state_fresh = state_fresh
        self.joint_state_fresh = joint_state_fresh
        self.get_joints = get_joints
        self.get_tcp_pose = get_tcp_pose
        self.motion_lock = motion_lock
        self.set_busy = set_busy
        self.log = log
        self.master_speed = master_speed
        self.monotonic = monotonic
        self.sleep = sleep

    def _log(self, message):
        if callable(self.log):
            self.log(message)

    def _busy(self, value):
        if callable(self.set_busy):
            self.set_busy(bool(value))

    @staticmethod
    def joint_speed_deg_s(value, default=10.0):
        try:
            speed = float(value)
        except Exception:
            speed = float(default)
        return max(1.0, min(30.0, speed))

    @staticmethod
    def wrapped_angle_error_deg(current, target):
        return abs((float(current) - float(target) + 180.0) % 360.0 - 180.0)

    def _kord_live_for_arrival(self):
        """Direct KORD is live *now* (strict age), as required for arrival."""
        try:
            return bool(self.kord.live(max_age_sec=KORD_ARRIVAL_MAX_AGE_SEC))
        except TypeError:  # adapters/fakes without the max_age_sec parameter
            return bool(self.kord.live())

    def reached(self, target, tolerance=MOTION_TOLERANCE_DEG):
        current = self.get_joints()
        if len(current) < 7 or len(target) < 7:
            return False
        return max(abs(current[i] - float(target[i])) for i in range(7)) <= tolerance

    def wait_until_settled(self, timeout_sec=15.0):
        deadline = self.monotonic() + timeout_sec
        previous = None
        stable = 0
        while self.monotonic() < deadline:
            if not self.joint_state_fresh():
                stable = 0
                self.sleep(0.05)
                continue
            current = self.get_joints()
            if previous is not None:
                delta = max(abs(current[i] - previous[i]) for i in range(7))
                if delta <= 0.03:
                    stable += 1
                    if stable >= 10:
                        return True
                else:
                    stable = 0
            previous = current
            self.sleep(0.05)
        return False

    def wait_for_arrival(self, target, timeout_sec=MOTION_ARRIVAL_TIMEOUT_SEC):
        deadline = self.monotonic() + timeout_sec
        stable = 0
        while self.monotonic() < deadline:
            if self.aborted():
                settled = self.wait_until_settled()
                if settled:
                    return False, "task aborted; robot motion settled"
                return False, "task aborted; could not confirm robot motion settled"
            if not self.joint_state_fresh():
                stable = 0
                self.sleep(0.05)
                continue
            if self.reached(target):
                stable += 1
                if stable >= MOTION_STABLE_SAMPLES:
                    return True, "arrived"
            else:
                stable = 0
            self.sleep(0.05)
        return False, "arrival timeout"

    def wait_for_linear_arrival(self, target_pos, timeout_sec):
        deadline = self.monotonic() + timeout_sec
        stable = 0
        while self.monotonic() < deadline:
            if self.aborted():
                settled = self.wait_until_settled()
                if settled:
                    return False, "task aborted; robot motion settled"
                return False, "task aborted; could not confirm robot motion settled"
            pose = self.get_tcp_pose()
            if pose is None:
                stable = 0
                self.sleep(0.05)
                continue
            error = max(abs(float(pose["pos"][i]) - float(target_pos[i])) for i in range(3))
            if error <= CARTESIAN_POSITION_TOLERANCE_MM:
                stable += 1
                if stable >= CARTESIAN_STABLE_SAMPLES:
                    return True, "arrived"
            else:
                stable = 0
            self.sleep(0.05)
        return False, "Cartesian arrival timeout"

    @staticmethod
    def wait_future(future, timeout_sec, monotonic=time.monotonic, sleep=time.sleep):
        deadline = monotonic() + timeout_sec
        while not future.done():
            if monotonic() >= deadline:
                return False, None, "service response timeout"
            sleep(0.02)
        try:
            return True, future.result(), ""
        except Exception as exc:
            return False, None, f"{type(exc).__name__}: {exc}"

    def move_linear_delta(self, dx_mm, dy_mm, dz_mm, speed_mm_s, plan=None):
        """One MoveLinear BASE step from the current controller TCP.

        ``plan(current_pos, current_rot, target_pos)`` (optional, supplied by
        the application) runs under the motion lock right before the request
        is built and returns ``(ok, reason, target_rot, speed_limit)``: it can
        refuse the step, choose the commanded orientation and cap the speed.
        """
        if not self.enabled():
            return False, "APP is disabled"
        if self.aborted():
            return False, "task aborted"
        if not self.state_fresh():
            return False, "robot state is unavailable/stale"
        delta = [float(dx_mm), float(dy_mm), float(dz_mm)]
        if max(abs(value) for value in delta) > MAX_CARTESIAN_STEP_MM + 1e-9:
            return False, f"Cartesian step exceeds {MAX_CARTESIAN_STEP_MM:.0f} mm limit"
        distance = math.sqrt(sum(value * value for value in delta))
        if distance <= 1e-9:
            return False, "Cartesian step is zero"
        speed = max(1.0, min(100.0, float(speed_mm_s)))
        if not self.motion_lock.acquire(blocking=False):
            return False, "another motion is active"
        self._busy(True)
        try:
            pose = self.get_tcp_pose()
            if pose is None:
                return False, "current TCP pose is unavailable"
            current_pos = pose["pos"]
            current_rot = pose["rot"]
            target_pos = [current_pos[i] + delta[i] for i in range(3)]
            target_rot = list(current_rot)
            if plan is not None:
                ok, reason, planned_rot, speed_limit = plan(list(current_pos), list(current_rot), list(target_pos))
                if not ok:
                    return False, reason
                if planned_rot is not None:
                    target_rot = list(planned_rot)
                if speed_limit is not None:
                    speed = max(1.0, min(speed, float(speed_limit)))
            client = self.ros_motion.move_linear_client
            if not client.wait_for_service(timeout_sec=1.0):
                return False, "MoveLinear service unavailable"
            request = self.ros_motion.move_linear_request(target_pos, target_rot, speed)
            expected_time = distance / max(speed, 1.0)
            response_timeout = max(MOTION_RESPONSE_TIMEOUT_SEC, expected_time + MOTION_RESPONSE_MARGIN_SEC)
            self._log(
                "Cartesian BASE step: "
                f"current=({current_pos[0]:.1f}, {current_pos[1]:.1f}, {current_pos[2]:.1f}) mm -> "
                f"target=({target_pos[0]:.1f}, {target_pos[1]:.1f}, {target_pos[2]:.1f}) mm, "
                f"delta=({delta[0]:+.1f}, {delta[1]:+.1f}, {delta[2]:+.1f}) mm, speed={speed:.1f} mm/s"
            )
            sent_at = self.monotonic()
            future = client.call_async(request)
            ok, result, _reason = self.wait_future(future, response_timeout, self.monotonic, self.sleep)
            response_elapsed = self.monotonic() - sent_at
            if not ok:
                self._log(
                    f"Cartesian BASE: no service response after {response_elapsed:.2f}s; "
                    "command state is UNKNOWN. Waiting for robot motion to settle..."
                )
                settled = self.wait_until_settled(timeout_sec=max(10.0, expected_time + MOTION_RESPONSE_MARGIN_SEC))
                if settled:
                    return False, "MoveLinear response timeout; robot motion later settled"
                return False, "MoveLinear response timeout; could not confirm robot settled"
            if hasattr(result, "success") and not bool(result.success):
                return False, "controller rejected MoveLinear"
            self._log(
                f"Cartesian BASE: service response after {response_elapsed:.2f}s; waiting for physical XYZ arrival..."
            )
            return self.wait_for_linear_arrival(
                target_pos, timeout_sec=max(5.0, expected_time + CARTESIAN_ARRIVAL_MARGIN_SEC)
            )
        finally:
            self.motion_lock.release()
            self._busy(False)

    def move_linear(self, target_pos, target_rot, speed_mm_s, name="MoveLinear", no_progress_timeout_sec=None):
        if not self.enabled():
            return False, "APP is disabled"
        if self.aborted():
            return False, "task aborted"
        if len(target_pos) != 3 or len(target_rot) != 3:
            return False, "Cartesian target must contain XYZ + RPY"
        if not self.state_fresh():
            return False, "robot TCP state is unavailable/stale"
        speed = max(1.0, min(float(MAX_PHASE1_CARTESIAN_SPEED_MM_S), float(speed_mm_s)))
        target_pos = [float(value) for value in target_pos]
        target_rot = [float(value) for value in target_rot]
        progress_watchdog = None if no_progress_timeout_sec is None else max(1.0, float(no_progress_timeout_sec))
        if not self.motion_lock.acquire(blocking=False):
            return False, "another motion is active"
        self._busy(True)
        try:
            client = self.ros_motion.move_linear_client
            if not client.wait_for_service(timeout_sec=1.0):
                return False, "MoveLinear service unavailable"
            request = self.ros_motion.move_linear_request(target_pos, target_rot, speed)
            watchdog_text = f", no-progress watchdog={progress_watchdog:.0f}s" if progress_watchdog is not None else ""
            self._log(
                f"{name}: target BASE XYZ=({target_pos[0]:.1f}, {target_pos[1]:.1f}, {target_pos[2]:.1f}) mm, "
                f"RPY=({target_rot[0]:.1f}, {target_rot[1]:.1f}, {target_rot[2]:.1f}) deg, "
                f"TT_VEL={speed:.1f} mm/s{watchdog_text}"
            )
            future = client.call_async(request)
            started = self.monotonic()
            service_done = target_arrived = service_wait_notice = False
            stable = 0
            best_pos_error = best_rot_error = float("inf")
            last_progress = started
            while True:
                now = self.monotonic()
                elapsed = now - started
                if future.done() and not service_done:
                    try:
                        result = future.result()
                    except Exception as exc:
                        return False, f"MoveLinear service error: {type(exc).__name__}: {exc}"
                    if hasattr(result, "success") and not bool(result.success):
                        return False, "controller rejected MoveLinear"
                    service_done = True
                    self._log(f"{name}: service response after {elapsed:.2f}s")
                pose = self.get_tcp_pose()
                if pose is not None and self.state_fresh():
                    pos_error = max(abs(float(pose["pos"][i]) - target_pos[i]) for i in range(3))
                    rot_error = max(self.wrapped_angle_error_deg(pose["rot"][i], target_rot[i]) for i in range(3))
                    progressed = (
                        pos_error < best_pos_error - PHASE1_LINEAR_PROGRESS_POS_EPS_MM
                        or rot_error < best_rot_error - PHASE1_LINEAR_PROGRESS_ROT_EPS_DEG
                    )
                    best_pos_error = min(best_pos_error, pos_error)
                    best_rot_error = min(best_rot_error, rot_error)
                    if progressed:
                        last_progress = now
                    if pos_error <= CARTESIAN_POSITION_TOLERANCE_MM and rot_error <= CARTESIAN_ORIENTATION_TOLERANCE_DEG:
                        stable += 1
                        if stable >= CARTESIAN_STABLE_SAMPLES and not target_arrived:
                            target_arrived = True
                            self._log(
                                f"{name}: physical pose reached after {elapsed:.2f}s "
                                f"(XYZ err={pos_error:.2f} mm, RPY err={rot_error:.2f} deg)"
                            )
                    else:
                        stable = 0
                if service_done and target_arrived:
                    return True, "arrived"
                if target_arrived and not service_done and not service_wait_notice:
                    service_wait_notice = True
                    self._log(f"{name}: physical pose reached; MoveLinear service still pending, waiting")
                if self.aborted() and service_done:
                    return False, "task aborted"
                if progress_watchdog is not None and not target_arrived and now - last_progress >= progress_watchdog:
                    return False, (
                        f"no Cartesian pose progress for {progress_watchdog:.0f}s; possible unreachable pose, "
                        "joint limit, or singularity. Check the Teach Pendant fault/status before RESET TASK."
                    )
                if elapsed >= MOVE_SERVICE_HARD_TIMEOUT_SEC:
                    return False, f"MoveLinear hard watchdog after {elapsed:.1f}s"
                self.sleep(0.05)
        finally:
            self.motion_lock.release()
            self._busy(False)

    def move_joint(self, target, speed, name="Move"):
        if not self.enabled():
            return False, "APP is disabled"
        if self.aborted():
            return False, "task aborted"
        if len(target) != 7:
            return False, "target must contain 7 joints"
        if not self.kord.wait_for_feedback(timeout_sec=5.0):
            detail = self.kord.last_error or "no direct KORD heartbeat"
            return False, f"direct KORD feedback unavailable: {detail}"
        if not self.motion_lock.acquire(blocking=False):
            return False, "another motion is active"
        self._busy(True)
        try:
            if not self.kord.live():
                return False, (
                    "direct KORD joint feedback is not LIVE. Automated MoveJoint is blocked so "
                    "joint state/model cannot silently freeze during motion."
                )
            client = self.ros_motion.move_joint_client
            if not client.wait_for_service(timeout_sec=1.0):
                return False, "MoveJoint service unavailable"
            request = self.ros_motion.move_joint_request(target, self.joint_speed_deg_s(speed))
            master = self.master_speed() if callable(self.master_speed) else None
            master_note = f", TP Master Speed={master:.0f}%" if master is not None else ""
            self._log(
                f"{name}: command sent, TT_VEL={request.tvalue:.1f} deg/s{master_note}. "
                "No synthetic duration is used; completion is based on live joint feedback plus the MoveJoint response."
            )
            future = client.call_async(request)
            started = self.monotonic()
            service_done = target_arrived = service_wait_notice = abort_notice = False
            target_arrived_at = None
            kord_lost_since = None
            kord_loss_notice = False
            stable = 0
            while True:
                now = self.monotonic()
                elapsed = now - started
                if future.done() and not service_done:
                    try:
                        result = future.result()
                    except Exception as exc:
                        return False, f"MoveJoint service error: {type(exc).__name__}: {exc}"
                    if hasattr(result, "success") and not bool(result.success):
                        return False, "controller rejected MoveJoint"
                    service_done = True
                    self._log(f"{name}: service response after {elapsed:.2f}s; waiting for physical arrival...")
                # Arrival may only be confirmed while direct KORD is live, so
                # the ROS /joint_states fallback can never satisfy the gate.
                kord_live = self._kord_live_for_arrival()
                if kord_live:
                    kord_lost_since = None
                elif kord_lost_since is None:
                    kord_lost_since = now
                    if not kord_loss_notice:
                        kord_loss_notice = True
                        self._log(
                            f"{name}: direct KORD feedback lost during MoveJoint; "
                            "arrival confirmation suspended until KORD is live again"
                        )
                if self.joint_state_fresh() and kord_live:
                    if self.reached(request.jsconf):
                        stable += 1
                        if stable >= MOTION_STABLE_SAMPLES and not target_arrived:
                            target_arrived = True
                            target_arrived_at = now
                            self._log(f"{name}: physical target reached after {elapsed:.2f}s")
                    else:
                        stable = 0
                else:
                    stable = 0
                if service_done and target_arrived:
                    return True, "arrived"
                if (
                    service_done
                    and not target_arrived
                    and kord_lost_since is not None
                    and now - kord_lost_since >= KORD_LOSS_TIMEOUT_SEC
                ):
                    return False, (
                        "direct KORD feedback lost during MoveJoint; physical arrival could not be "
                        "confirmed. Check the robot on the Teach Pendant before RESET TASK."
                    )
                if (
                    target_arrived and not service_done and target_arrived_at is not None
                    and now - target_arrived_at >= MOVE_POST_ARRIVAL_RESPONSE_GRACE_SEC
                    and not service_wait_notice
                ):
                    service_wait_notice = True
                    self._log(
                        f"{name}: target is reached but MoveJoint service is still pending; "
                        "keeping ownership and waiting instead of timing out early"
                    )
                if self.aborted():
                    if not abort_notice:
                        abort_notice = True
                        self._log(
                            f"{name}: ABORT TASK requested. No next task step will be sent; "
                            "waiting for the already accepted controller motion/service to finish."
                        )
                    if service_done and self.wait_until_settled(timeout_sec=30.0):
                        return False, "task aborted; robot motion settled"
                if elapsed >= MOVE_SERVICE_HARD_TIMEOUT_SEC:
                    settled = self.wait_until_settled(timeout_sec=30.0)
                    if settled:
                        return False, f"MoveJoint hard watchdog after {elapsed:.1f}s; robot later settled"
                    return False, f"MoveJoint hard watchdog after {elapsed:.1f}s; could not confirm robot settled"
                self.sleep(0.05)
        finally:
            self.motion_lock.release()
            self._busy(False)
