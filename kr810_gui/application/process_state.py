"""Explicit process state model for one KR810 pick/place cycle.

The application exposes fine-grained *state strings* (``IDLE``, ``STARTING``,
``STEP_2_DESCEND_A`` ...) for display and status compatibility. Each string
belongs to exactly one :class:`ProcessPhase`. Transitions are validated at the
phase level against :data:`PHASE_TRANSITIONS`, so the cycle behaves as a
finite-state machine that can be tested exhaustively and drawn as a diagram.

Phase diagram::

    IDLE ──► WAITING_TRIGGER ──► PREFLIGHT ──► RUNNING ──► DONE
      │            │                 │            │
      └────────────┴◄─► PREFLIGHT    ├────────────┴──► ABORT_REQUESTED ──► ABORTED
                   │                 │                       │
                   └──► ERROR ◄──────┴───────────────────────┘
    DONE / ERROR / ABORTED ──► IDLE (RESET)        DONE ──► new cycle

Pure module: no ROS, Qt, MQTT, threads or filesystem.
"""

import threading
import time
from dataclasses import dataclass
from enum import Enum


class ProcessPhase(str, Enum):
    IDLE = "IDLE"
    WAITING_TRIGGER = "WAITING_TRIGGER"
    PREFLIGHT = "PREFLIGHT"
    RUNNING = "RUNNING"
    ABORT_REQUESTED = "ABORT_REQUESTED"
    DONE = "DONE"
    ERROR = "ERROR"
    ABORTED = "ABORTED"


# Named state strings used by the application and UI. Any other upper-case
# string (``STEP_*`` emitted by PickPlaceTask, legacy names) is a RUNNING step.
STATE_PHASE = {
    "IDLE": ProcessPhase.IDLE,
    "MQTT_WAIT_CONVOFF": ProcessPhase.WAITING_TRIGGER,
    "MQTT_ROBOT_TASK": ProcessPhase.PREFLIGHT,
    "STARTING": ProcessPhase.PREFLIGHT,
    "ABORT_REQUESTED": ProcessPhase.ABORT_REQUESTED,
    "DONE": ProcessPhase.DONE,
    "ERROR": ProcessPhase.ERROR,
    "ABORTED": ProcessPhase.ABORTED,
}

P = ProcessPhase
PHASE_TRANSITIONS = {
    P.IDLE: {P.IDLE, P.WAITING_TRIGGER, P.PREFLIGHT, P.ERROR},
    P.WAITING_TRIGGER: {P.WAITING_TRIGGER, P.PREFLIGHT, P.ERROR, P.ABORTED, P.IDLE},
    # -> WAITING_TRIGGER: a process opens the gripper (PREFLIGHT), then waits for the sensor.
    P.PREFLIGHT: {P.PREFLIGHT, P.WAITING_TRIGGER, P.RUNNING, P.ABORT_REQUESTED, P.ERROR, P.ABORTED},
    P.RUNNING: {P.RUNNING, P.ABORT_REQUESTED, P.DONE, P.ERROR, P.ABORTED},
    # An abort is sticky: a step event emitted after the request must not
    # make the display look like the cycle is running normally again.
    P.ABORT_REQUESTED: {P.ABORT_REQUESTED, P.ABORTED, P.ERROR, P.DONE},
    # DONE -> ERROR covers "robot completed but completion publish failed".
    P.DONE: {P.DONE, P.IDLE, P.WAITING_TRIGGER, P.PREFLIGHT, P.ERROR},
    P.ERROR: {P.ERROR, P.IDLE},
    P.ABORTED: {P.ABORTED, P.IDLE},
}
del P

ACTIVE_PHASES = frozenset(
    {ProcessPhase.PREFLIGHT, ProcessPhase.RUNNING, ProcessPhase.ABORT_REQUESTED}
)
TERMINAL_PHASES = frozenset(
    {ProcessPhase.DONE, ProcessPhase.ERROR, ProcessPhase.ABORTED}
)
# A new cycle may not start until the operator acknowledges these with RESET.
START_BLOCKING_PHASES = frozenset(
    {ProcessPhase.ERROR, ProcessPhase.ABORTED, ProcessPhase.ABORT_REQUESTED}
)


def normalize_state(state):
    return str(state).strip().upper() or "IDLE"


def phase_of(state):
    key = normalize_state(state)
    return STATE_PHASE.get(key, ProcessPhase.RUNNING)


def transition_allowed(current_state, new_state):
    return phase_of(new_state) in PHASE_TRANSITIONS[phase_of(current_state)]


def start_blocked(state):
    return phase_of(state) in START_BLOCKING_PHASES


@dataclass(frozen=True)
class TransitionResult:
    applied: bool
    changed: bool
    reason: str = ""


class ProcessStateTracker:
    """Thread-safe holder of the current process state and cycle timing.

    ``set`` validates the phase transition. A rejected transition leaves the
    state untouched and returns ``applied=False`` with a reason; callers log
    it. Rejections never move the robot and never unblock a start gate.
    """

    def __init__(self, monotonic=time.monotonic):
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._state = "IDLE"
        self._step = "Ready"
        self._error = ""
        self._started = 0.0
        self._finished = 0.0

    def set(self, state, step="", error=""):
        state = normalize_state(state)
        step = str(step)
        error = str(error)
        with self._lock:
            current_phase = phase_of(self._state)
            new_phase = phase_of(state)
            if new_phase not in PHASE_TRANSITIONS[current_phase]:
                return TransitionResult(
                    False,
                    False,
                    f"process transition {self._state} -> {state} rejected "
                    f"({current_phase.value} -> {new_phase.value})",
                )
            changed = (state, step, error) != (self._state, self._step, self._error)
            now = self._monotonic()
            if new_phase is ProcessPhase.IDLE:
                self._started = 0.0
                self._finished = 0.0
            elif new_phase in ACTIVE_PHASES and current_phase not in ACTIVE_PHASES:
                # A new cycle (from IDLE, DONE or WAITING_TRIGGER) starts its clock.
                self._started = now
                self._finished = 0.0
            elif new_phase in TERMINAL_PHASES and current_phase not in TERMINAL_PHASES:
                if self._started > 0.0:
                    self._finished = now
            elif new_phase is ProcessPhase.WAITING_TRIGGER and current_phase is not new_phase:
                self._started = 0.0
                self._finished = 0.0
            self._state, self._step, self._error = state, step, error
            return TransitionResult(True, changed)

    def reset(self, step="Ready"):
        """Operator acknowledgement (RESET): back to IDLE from any phase.

        Bypasses the transition table on purpose: it is only called by the
        application when no task thread, motion or gripper action is active,
        so a cycle that ended abnormally can never leave the cell stuck.
        """
        with self._lock:
            changed = (self._state, self._step, self._error) != ("IDLE", str(step), "")
            self._state, self._step, self._error = "IDLE", str(step), ""
            self._started = 0.0
            self._finished = 0.0
            return TransitionResult(True, changed)

    @property
    def state(self):
        with self._lock:
            return self._state

    @property
    def phase(self):
        return phase_of(self.state)

    def snapshot(self):
        with self._lock:
            if self._started <= 0.0:
                elapsed = 0.0
            else:
                end = self._finished if self._finished > 0.0 else self._monotonic()
                elapsed = max(0.0, end - self._started)
            return {
                "process_state": self._state,
                "process_step": self._step,
                "process_error": self._error,
                "process_phase": phase_of(self._state).value,
                "process_elapsed_sec": elapsed,
            }
