# Proposal: structured result for the start-pose check

**Status:** proposed — needs owner approval before any change to `kr810_gui/application/`.
**Date:** 2026-11-05 · **Scope:** backend API shape only; the gate's decision is unchanged.

## Problem

`RobotApplication.check_start_pose(direction, source_approach)` returns
`(ok, message)`. The GUI needs to know *why* a check failed:

| Case | Correct operator advice |
|---|---|
| Joint feedback not fresh | "Thiếu phản hồi khớp" — do **not** move the robot; restore feedback |
| Robot away from HOME / source approach | "Đưa robot về HOME" |

The message is English free text. Matching it in the GUI is brittle.

**Current UI-only mitigation (implemented, no backend change):** the
run-conditions panel reads `status["joint_feedback_age"]`. This is the same
quantity `_joint_state_is_fresh()` uses (`now - _last_state_monotonic`), and
the panel compares it with `STATE_STALE_SEC`. The panel no longer reads the
message text. The remaining gap is a brief race at the 5 s boundary between
the status emit and the check. In that window, the row shows "Chưa đạt" with
the backend message in the tooltip.

## Proposed change (not implemented)

Add one new method and keep the existing contract:

```python
class StartPoseReason(str, Enum):
    OK = "OK"
    NO_FRESH_FEEDBACK = "NO_FRESH_FEEDBACK"
    NOT_AT_START_POSE = "NOT_AT_START_POSE"

@dataclass(frozen=True)
class StartPoseCheck:
    ok: bool
    reason: StartPoseReason
    nearest: str | None        # "HOME", "A'" or "B'"
    error_deg: float | None    # max joint error to `nearest`
    limit_deg: float           # START_POSE_TOLERANCE_DEG
    message: str               # today's English message, unchanged

def check_start_pose_result(self, direction="A_TO_B", source_approach=None) -> StartPoseCheck: ...

def check_start_pose(self, direction="A_TO_B", source_approach=None):
    result = self.check_start_pose_result(direction, source_approach)
    return result.ok, result.message      # identical to today
```

### Safety invariants (must hold)

- `run_phase1_pick_place` and `start_mqtt_pick_place_process` keep calling
  `check_start_pose` and keep rejecting on `ok is False`. The pass/fail
  decision, tolerance (3.0°) and candidates (HOME + source approach) do not
  change.
- `check_start_pose_result` is read-only: no locks held beyond the existing
  joint copy, no side effects.
- The GUI uses `reason` for wording only. It never enables or disables Start
  from it.

### Tests to add before the change

- `tests/test_safety_gates.py`: for stale feedback, away-from-pose and at-pose
  inputs, `check_start_pose()` returns the same `(ok, message)` as today, and
  `check_start_pose_result().reason` is `NO_FRESH_FEEDBACK` /
  `NOT_AT_START_POSE` / `OK`.
- `tests/test_offline_backend.py`: an offline cycle started away from HOME is
  still rejected.

### GUI follow-up after approval

`ProcessControls._start_pose` prefers `check_start_pose_result` when present,
and `readiness._start_pose` maps the `reason` to its row. The age-based rule
stays as the fallback for older backends.
