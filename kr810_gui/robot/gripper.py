"""Digital-output gripper actuation without workflow knowledge.

Every digital-output (DO) request ends in exactly one outcome:

* ``NOT_SENT``     - service unavailable; nothing was submitted;
* ``ACKNOWLEDGED`` - the service answered success;
* ``REJECTED``     - the service answered failure;
* ``NO_RESPONSE``  - submitted, no answer within the response timeout;
* ``ERROR``        - submission or response raised.

An acknowledgement is the controller's service answer only. It never proves
the electrical output level, and never that the gripper physically grasped or
released anything. After ``NO_RESPONSE``/``ERROR`` the request may still have
been applied; removing the pending future locally does not retract it.

``pulse`` therefore follows a submitted DO=1 with bounded, best-effort DO=0
attempts (never re-sending DO=1) and reports the output state as UNKNOWN,
possibly ON, when no DO=0 was acknowledged.
"""

import time

from ..settings.gripper import (
    GRIP_OUTPUT_INDEX,
    GRIPPER_FALLBACK_SETTLE_SEC,
    GRIPPER_OFF_MAX_ATTEMPTS,
    GRIPPER_PULSE_SEC,
    RELEASE_OUTPUT_INDEX,
)
from ..settings.motion import MOTION_RESPONSE_TIMEOUT_SEC

NOT_SENT = "not sent"
ACKNOWLEDGED = "acknowledged"
REJECTED = "rejected"
NO_RESPONSE = "no response"
ERROR = "error"

# Bounded wait for the DO service before each submission.
SERVICE_WAIT_SEC = 1.0
# Response polling period while a DO request is pending.
RESPONSE_POLL_SEC = 0.02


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
        self.off_max_attempts = max(1, int(GRIPPER_OFF_MAX_ATTEMPTS))

    def _busy(self, value):
        if callable(self.set_busy):
            self.set_busy(bool(value))

    def _request(self, index, value):
        """Submit one DO request; return ``(outcome, detail)``.

        Bounded: SERVICE_WAIT_SEC for the service, then at most
        MOTION_RESPONSE_TIMEOUT_SEC for the response.
        """
        if not self.client.wait_for_service(timeout_sec=SERVICE_WAIT_SEC):
            return NOT_SENT, "gripper service unavailable"
        request = self.request_factory()
        request.index = int(index)
        request.value = int(value)
        try:
            future = self.client.call_async(request)
        except Exception as exc:
            return ERROR, f"request submission failed: {type(exc).__name__}: {exc}"
        deadline = self.monotonic() + MOTION_RESPONSE_TIMEOUT_SEC
        while not future.done():
            if self.monotonic() >= deadline:
                self._forget(future)
                return NO_RESPONSE, "service response timeout"
            self.sleep(RESPONSE_POLL_SEC)
        try:
            result = future.result()
        except Exception as exc:
            return ERROR, f"{type(exc).__name__}: {exc}"
        if hasattr(result, "success") and not bool(result.success):
            return REJECTED, "digital output request rejected"
        return ACKNOWLEDGED, "ok"

    def _forget(self, future):
        """Stop tracking a timed-out future so a late response is ignored.

        Local bookkeeping only: the request was already submitted and the
        controller may still apply it.
        """
        remove = getattr(self.client, "remove_pending_request", None)
        if callable(remove):
            try:
                remove(future)
            except Exception:
                pass

    def set_output(self, index, value):
        outcome, detail = self._request(index, value)
        if outcome == ACKNOWLEDGED:
            return True, "ok"
        return False, detail

    def _reset_output(self, index, attempts):
        """Best-effort DO=0, bounded by ``attempts``; never checks abort.

        Returns ``(acknowledged, attempts_used, last_detail)``.
        """
        detail = ""
        for attempt in range(1, int(attempts) + 1):
            outcome, detail = self._request(index, 0)
            if outcome == ACKNOWLEDGED:
                return True, attempt, detail
        return False, int(attempts), detail

    def _off_summary(self, acknowledged, used, detail):
        if acknowledged:
            return (
                f"DO OFF acknowledged on attempt {used}/{self.off_max_attempts} "
                "(commanded only, not physically confirmed)"
            )
        return (
            f"DO OFF not acknowledged after {used} attempt(s) (last: {detail}); "
            "output state UNKNOWN, possibly ON"
        )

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
        try:
            return self._pulse_locked(index, action)
        finally:
            self.gripper_lock.release()
            self._busy(False)

    def _pulse_locked(self, index, action):
        on, on_detail = self._request(index, 1)
        if on == NOT_SENT:
            return False, on_detail  # nothing submitted, nothing to reset

        if on == ACKNOWLEDGED:
            try:
                self.sleep(GRIPPER_PULSE_SEC)
            except BaseException:
                self._reset_output(index, self.off_max_attempts)  # never leave DO=1 behind
                raise
            off_ok, used, off_detail = self._reset_output(index, self.off_max_attempts)
            prefix = "task aborted; " if self.aborted() else ""
            if off_ok and used == 1:
                if prefix:
                    return False, prefix + self._off_summary(off_ok, used, off_detail)
                return self.wait_for_physical(action)
            note = (
                f"; pulse exceeded configured {GRIPPER_PULSE_SEC:.1f} s" if off_ok else ""
            )
            return False, (
                f"{prefix}DO ON acknowledged; "
                f"{self._off_summary(off_ok, used, off_detail)}{note}"
            )

        # DO=1 rejected (one DO=0 attempt) or unconfirmed (may have been
        # applied: full bounded recovery). DO=1 is never re-sent.
        attempts = 1 if on == REJECTED else self.off_max_attempts
        off_ok, used, off_detail = self._reset_output(index, attempts)
        prefix = "task aborted; " if self.aborted() else ""
        cause = "" if on == REJECTED else " (may have been applied)"
        return False, (
            f"{prefix}DO ON {on}: {on_detail}{cause}; "
            f"{self._off_summary(off_ok, used, off_detail)}"
        )

    def grip(self):
        return self.pulse(GRIP_OUTPUT_INDEX, "CLOSE")

    def release(self):
        return self.pulse(RELEASE_OUTPUT_INDEX, "OPEN")
