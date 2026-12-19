"""P1 regression tests: gripper digital-output pulse (audit finding J1).

``GripperController.pulse`` submits DO=1, waits GRIPPER_PULSE_SEC, submits
DO=0. Three things are kept apart:

* **submitted** - the request was handed to the service client
  (``RecordingClient.commands()``); the controller may have applied it even
  when no response ever arrives;
* **acknowledged** - the service answered ``success=True``; the controller's
  answer only, never proof of an electrical output level or of the gripper's
  physical state;
* **output state unknown** - DO=1 may be in effect and no DO=0 was
  acknowledged afterwards.

Contract (J1):

1. A submitted DO=1 that gets no response or an error (timeout, exception)
   may have been applied: the pulse fails, reports the output state as
   unknown, and makes best-effort DO=0 attempts.
2. After an acknowledged DO=1, a DO=0 that is not acknowledged (timeout,
   error, service unavailable) makes the pulse fail and report the output
   state as unknown.
3. An explicitly rejected DO=1 is a failure followed by exactly one DO=0
   attempt (decided for Phase 1).
4. Recovery is bounded (at most MAX_OFF_ATTEMPTS DO=0 attempts, each with a
   bounded service wait and response timeout), stops at the first DO=0
   acknowledgement and never re-sends DO=1. A DO=1 that was never submitted
   (service unavailable) gets no DO=0 attempt. Removing a pending future on
   the client never counts as a DO=0 attempt.
5. Success requires DO=1 acknowledged, the configured pulse, and DO=0
   acknowledged on its first attempt. A DO=0 acknowledged only on a retry is
   a failure (the pulse exceeded its configured width), but the output is
   then reported as commanded OFF, not unknown.
6. Without a feedback checker an acknowledged DO=0 completes as "commanded",
   labelled "physical feedback not configured" - never as a confirmed
   physical OFF.
7. An abort during the pulse never skips the DO=0 cleanup; the result keeps
   the abort reason and still reports an unknown output when no DO=0 was
   acknowledged.

"Reports the output state as unknown" is checked through the contract term
``unknown`` in the result text (``reports_unknown_output``); no other wording
is asserted.

All tests drive ``GripperController`` directly on a ``ControlledClock``: a
timeout is a future that never completes while simulated time passes the 5 s
response limit. Tests named ``..._REPRODUCES_J1`` are expected to fail until
J1 is fixed.
"""

import threading
import unittest

from kr810_gui.robot.gripper import GripperController
from kr810_gui.settings.gripper import GRIP_OUTPUT_INDEX, GRIPPER_PULSE_SEC
from kr810_gui.settings.motion import MOTION_RESPONSE_TIMEOUT_SEC
from tests.p1_fakes import (
    ControlledClock,
    RecordingClient,
    SimpleRequest,
    completed_future,
    failed_future,
    never_completing_future,
)

MAX_OFF_ATTEMPTS = 3
MAX_DO_REQUESTS_PER_PULSE = 1 + MAX_OFF_ATTEMPTS
MAX_SERVICE_CHECKS_PER_PULSE = 1 + MAX_OFF_ATTEMPTS
ON = (GRIP_OUTPUT_INDEX, 1)
OFF = (GRIP_OUTPUT_INDEX, 0)


def reports_unknown_output(reason):
    """Contract term for J1: an unconfirmed output is reported as unknown."""
    return "unknown" in str(reason).lower()


def unanswered(count=20):
    return [never_completing_future() for _ in range(count)]


class GripperPulseTestCase(unittest.TestCase):
    def pulse(self, futures, *, availability=True, aborted=None):
        self.clock = ControlledClock()
        self.client = RecordingClient(futures, availability=availability, clock=self.clock)
        self.lock = threading.Lock()
        self.busy = []
        client = self.client
        gripper = GripperController(
            client=client,
            request_factory=SimpleRequest,
            enabled=lambda: True,
            aborted=(lambda: aborted(client)) if aborted else (lambda: False),
            gripper_lock=self.lock,
            feedback_checker=None,
            feedback_available=lambda: False,
            set_busy=self.busy.append,
            monotonic=self.clock.monotonic,
            sleep=self.clock.sleep,
        )
        ok, reason = gripper.pulse(GRIP_OUTPUT_INDEX, "CLOSE")
        # Harness sanity on every pulse: guards did not trip, resources freed.
        self.assertFalse(self.client.limit_exceeded, "runaway guard: unbounded service calls")
        self.assertFalse(self.clock.limit_exceeded, "runaway guard: unbounded simulated waiting")
        self.assertTrue(self.lock.acquire(blocking=False), "gripper lock was not released")
        self.lock.release()
        self.assertEqual(self.busy[-1:], [False], "gripper busy flag was not cleared")
        return ok, reason

    def assert_on_never_resent(self):
        commands = self.client.commands()
        self.assertLessEqual(commands.count(ON), 1, f"DO=1 re-sent during recovery: {commands}")
        if ON in commands:
            self.assertEqual(commands[0], ON, f"DO=1 was not the first command: {commands}")

    def assert_off_attempted_after_on(self):
        commands = self.client.commands()
        self.assertEqual(commands[:1], [ON])
        self.assertIn(OFF, commands[1:], f"no DO=0 attempt after DO=1; submitted: {commands}")

    def assert_reports_unknown(self, ok, reason):
        self.assertFalse(ok)
        self.assertTrue(reports_unknown_output(reason), f"output state not reported unknown: {reason!r}")

    def assert_bounded(self):
        commands = self.client.commands()
        self.assertLessEqual(len(commands), MAX_DO_REQUESTS_PER_PULSE, f"too many requests: {commands}")
        self.assertLessEqual(commands.count(OFF), MAX_OFF_ATTEMPTS, f"too many DO=0 attempts: {commands}")
        self.assertLessEqual(self.client.service_checks, MAX_SERVICE_CHECKS_PER_PULSE)
        bound = MAX_DO_REQUESTS_PER_PULSE * (MOTION_RESPONSE_TIMEOUT_SEC + 1.0) + GRIPPER_PULSE_SEC + 2.0
        self.assertLessEqual(self.clock.elapsed(), bound, "simulated duration is not bounded")
        self.assert_on_never_resent()


class A_BothAcknowledged(GripperPulseTestCase):
    def test_A1_succeeds_with_exact_command_sequence_and_no_physical_claim(self):
        ok, reason = self.pulse([completed_future(), completed_future()])
        self.assertTrue(ok)
        self.assertEqual(self.client.commands(), [ON, OFF])
        self.assertFalse(reports_unknown_output(reason))
        self.assertIn("not configured", reason)  # contract 6

    def test_A2_off_is_submitted_one_pulse_width_after_on(self):
        self.pulse([completed_future(), completed_future()])
        on_at, off_at = self.client.call_times
        self.assertGreaterEqual(off_at - on_at, GRIPPER_PULSE_SEC)
        self.assertLess(off_at - on_at, GRIPPER_PULSE_SEC + 0.1)


class B_OnNotAcknowledged(GripperPulseTestCase):
    def test_B1_on_timeout_is_a_failure(self):
        ok, _ = self.pulse([never_completing_future()])
        self.assertFalse(ok)
        self.assertGreaterEqual(self.clock.elapsed(), MOTION_RESPONSE_TIMEOUT_SEC)

    def test_B2_on_timeout_submits_best_effort_off_REPRODUCES_J1(self):
        self.pulse(unanswered())
        self.assert_off_attempted_after_on()

    def test_B3_on_timeout_reports_unknown_output_state_REPRODUCES_J1(self):
        self.assert_reports_unknown(*self.pulse(unanswered()))

    def test_B4_on_exception_is_a_failure_and_submits_off_REPRODUCES_J1(self):
        ok, _ = self.pulse([failed_future()])
        self.assertFalse(ok)
        self.assert_off_attempted_after_on()

    def test_B5_on_explicitly_rejected_is_a_bounded_failure(self):
        ok, _ = self.pulse([completed_future(success=False)] + [completed_future() for _ in range(5)])
        self.assertFalse(ok)
        self.assert_bounded()

    def test_B6_on_explicitly_rejected_gets_exactly_one_off_attempt(self):
        self.pulse([completed_future(success=False)] + unanswered())
        self.assertEqual(self.client.commands(), [ON, OFF])

    def test_B7_off_acknowledged_after_unconfirmed_on_is_failure_but_not_unknown(self):
        ok, reason = self.pulse([never_completing_future(), completed_future()])
        self.assertFalse(ok)
        self.assertEqual(self.client.commands(), [ON, OFF])
        self.assertFalse(reports_unknown_output(reason), f"acknowledged DO=0 reported unknown: {reason!r}")


class C_OffNotAcknowledged(GripperPulseTestCase):
    def test_C1_off_timeout_is_a_failure(self):
        ok, _ = self.pulse([completed_future()] + unanswered())
        self.assertFalse(ok)

    def test_C2_off_timeout_reports_unknown_output_state_REPRODUCES_J1(self):
        self.assert_reports_unknown(*self.pulse([completed_future()] + unanswered()))

    def test_C3_off_service_unavailable_after_acknowledged_on_is_a_failure(self):
        ok, _ = self.pulse([completed_future()], availability=[True, False])
        self.assertFalse(ok)
        self.assertEqual(self.client.commands()[:1], [ON])

    def test_C4_off_service_unavailable_after_acknowledged_on_reports_unknown_REPRODUCES_J1(self):
        self.assert_reports_unknown(*self.pulse([completed_future()], availability=[True, False]))

    def test_C5_off_retry_stops_at_first_acknowledgement(self):
        ok, reason = self.pulse([completed_future(), never_completing_future(), completed_future()] + unanswered())
        self.assertEqual(self.client.commands(), [ON, OFF, OFF])
        self.assertFalse(ok, "DO=0 acknowledged only on a retry must not be reported as success")
        self.assertFalse(reports_unknown_output(reason))

    def test_C6_off_recovers_after_service_becomes_available_again(self):
        ok, reason = self.pulse([completed_future()], availability=[True, False, True])
        self.assertEqual(self.client.commands(), [ON, OFF])
        self.assertFalse(ok)
        self.assertFalse(reports_unknown_output(reason))


class D_RecoveryIsBounded(GripperPulseTestCase):
    def test_D1_every_request_unanswered(self):
        self.pulse(unanswered())
        self.assert_bounded()

    def test_D2_off_retry_limit_on_repeated_off_timeouts(self):
        self.pulse([completed_future()] + unanswered())
        self.assert_bounded()

    def test_D3_service_unavailable_from_the_start_submits_nothing(self):
        ok, _ = self.pulse([], availability=False)
        self.assertFalse(ok)
        self.assertEqual(self.client.commands(), [])
        self.assertEqual(self.client.service_checks, 1, "no DO=0 attempt when DO=1 was never submitted")
        self.assert_bounded()

    def test_D4_off_service_unavailable_checks_are_bounded(self):
        self.pulse([completed_future()], availability=[True, False])
        self.assert_bounded()

    def test_D5_removing_pending_futures_never_replaces_an_off_attempt(self):
        handed_out = unanswered()
        self.pulse(list(handed_out))
        self.assert_off_attempted_after_on()
        for future in self.client.removed:
            self.assertTrue(any(future is f for f in handed_out), "removed a future that was never handed out")
            self.assertFalse(future.done(), "removal must not be treated as a response")

    def test_D6_off_attempt_limit_setting_is_fixed_at_three(self):
        from kr810_gui.settings import gripper as gripper_settings

        self.assertEqual(getattr(gripper_settings, "GRIPPER_OFF_MAX_ATTEMPTS", None), MAX_OFF_ATTEMPTS)


class E_AbortDuringPulse(GripperPulseTestCase):
    def test_E1_abort_after_on_still_submits_off_and_is_not_success(self):
        """ABORT is a software sequence abort; it must not skip the DO reset."""
        ok, reason = self.pulse(
            [completed_future(), completed_future()],
            aborted=lambda client: client.count() >= 1,  # abort raised during the pulse
        )
        self.assertFalse(ok)
        self.assertEqual(self.client.commands(), [ON, OFF])
        self.assertIn("abort", reason.lower(), "the abort reason was lost")
        self.assertFalse(reports_unknown_output(reason))

    def test_E2_abort_with_unacknowledged_off_keeps_reason_and_reports_unknown(self):
        ok, reason = self.pulse(
            [completed_future()] + unanswered(),
            aborted=lambda client: client.count() >= 1,
        )
        self.assertFalse(ok)
        self.assertIn("abort", reason.lower(), "the abort reason was lost")
        self.assertTrue(reports_unknown_output(reason), f"output state not reported unknown: {reason!r}")
        self.assert_bounded()


if __name__ == "__main__":
    unittest.main()
