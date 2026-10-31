"""Digital-output gripper actuation without workflow knowledge."""

import time

from ..settings.gripper import (
    GRIP_OUTPUT_INDEX,
    GRIPPER_FALLBACK_SETTLE_SEC,
    GRIPPER_PULSE_SEC,
    RELEASE_OUTPUT_INDEX,
)
from ..settings.motion import MOTION_RESPONSE_TIMEOUT_SEC


class GripperController:
    def __init__(
        self,
        *,
        client,
        request_factory,
        enabled,
        aborted,
        gripper_lock,
        feedback_checker=None,
        feedback_available=None,
        set_busy=None,
        monotonic=time.monotonic,
        sleep=time.sleep,
    ):
        self.client = client
        self.request_factory = request_factory
        self.enabled = enabled
        self.aborted = aborted
        self.gripper_lock = gripper_lock
        self.feedback_checker = feedback_checker
        self.feedback_available = feedback_available
        self.set_busy = set_busy
        self.monotonic = monotonic
        self.sleep = sleep

    def _busy(self, value):
        if callable(self.set_busy):
            self.set_busy(bool(value))

    def set_output(self, index, value):
        if not self.client.wait_for_service(timeout_sec=1.0):
            return False, "gripper service unavailable"
        request = self.request_factory()
        request.index = int(index)
        request.value = int(value)
        future = self.client.call_async(request)
        deadline = self.monotonic() + MOTION_RESPONSE_TIMEOUT_SEC
        while not future.done():
            if self.monotonic() >= deadline:
                return False, "service response timeout"
            self.sleep(0.02)
        try:
            result = future.result()
        except Exception as exc:
            return False, f"{type(exc).__name__}: {exc}"
        if hasattr(result, "success") and not bool(result.success):
            return False, "digital output request rejected"
        return True, "ok"

    def wait_for_physical(self, action):
        available = (
            self.feedback_available()
            if callable(self.feedback_available)
            else callable(self.feedback_checker)
        )
        if available:
            deadline = self.monotonic() + 10.0
            while self.monotonic() < deadline:
                if self.aborted():
                    return False, "task aborted"
                try:
                    if self.feedback_checker(action):
                        return True, "physical feedback complete"
                except Exception as exc:
                    return False, f"gripper feedback error: {exc}"
                self.sleep(0.05)
            return False, "gripper feedback timeout"
        deadline = self.monotonic() + GRIPPER_FALLBACK_SETTLE_SEC
        while self.monotonic() < deadline:
            if self.aborted():
                return False, "task aborted"
            self.sleep(0.05)
        return True, "command pulse complete; physical feedback not configured"

    def pulse(self, index, action):
        if not self.enabled():
            return False, "APP is disabled"
        if not self.gripper_lock.acquire(blocking=False):
            return False, "gripper is busy"
        self._busy(True)
        output_on = False
        try:
            ok, reason = self.set_output(index, 1)
            if not ok:
                return False, reason
            output_on = True
            self.sleep(GRIPPER_PULSE_SEC)
            ok, reason = self.set_output(index, 0)
            output_on = False
            if not ok:
                return False, reason
            return self.wait_for_physical(action)
        finally:
            if output_on:
                try:
                    self.set_output(index, 0)
                except Exception:
                    pass
            self.gripper_lock.release()
            self._busy(False)

    def grip(self):
        return self.pulse(GRIP_OUTPUT_INDEX, "CLOSE")

    def release(self):
        return self.pulse(RELEASE_OUTPUT_INDEX, "OPEN")
