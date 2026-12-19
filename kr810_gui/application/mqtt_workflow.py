"""Explicit state machine for the lab MQTT trigger/completion workflow.

Lab-standard flow (route is operator-selectable, see ``mqtt/flow_config.py``)::

    IDLE ──arm──► WAIT_CONVOFF ──fresh non-retained trigger──► ROBOT_TASK
                     │  timeout / fail / cancel                  │
                     ▼                                           ├─ task failed ─────► ERROR
                  ERROR / ABORTED                                ├─ cancel ──────────► ABORTED
                                                                 └─ task completed ─► publish done
                                                                        ├─ published ─► DONE
                                                                        └─ failed ────► ERROR

The class decides *what* should happen and returns decisions; the caller
performs side effects (start the robot task, publish the completion). It
never touches the network, the robot or the GUI. All methods are thread-safe.

State string values are kept identical to the previous dict-based workflow
(``WAIT_CONVOFF``, ``ROBOT_TASK`` ...) because they appear in the status
dictionary consumed by the GUI and MQTT status topic.
"""

import threading
import time
from dataclasses import dataclass, field
from enum import Enum


class FlowState(str, Enum):
    IDLE = "IDLE"
    WAIT_TRIGGER = "WAIT_CONVOFF"
    ROBOT_TASK = "ROBOT_TASK"
    DONE = "DONE"
    ERROR = "ERROR"
    ABORTED = "ABORTED"


F = FlowState
FLOW_TRANSITIONS = {
    F.IDLE: {F.WAIT_TRIGGER},
    F.WAIT_TRIGGER: {F.ROBOT_TASK, F.ERROR, F.ABORTED},
    F.ROBOT_TASK: {F.DONE, F.ERROR, F.ABORTED},
    F.DONE: {F.WAIT_TRIGGER},
    F.ERROR: {F.WAIT_TRIGGER},
    F.ABORTED: {F.WAIT_TRIGGER},
}
del F

ACTIVE_FLOW_STATES = frozenset({FlowState.WAIT_TRIGGER, FlowState.ROBOT_TASK})
PROCESSES = {"export": ("EXP", "A_TO_B", "Phase 1 Forward A -> B"),
             "import": ("IMP", "B_TO_A", "Phase 1 Reverse B -> A")}


def task_name_for_process(process):
    return PROCESSES[str(process).strip().lower()][2]


def direction_for_process(process):
    return PROCESSES[str(process).strip().lower()][1]


@dataclass(frozen=True)
class TriggerDecision:
    action: str  # "start" | "ignore" | "reject"
    reason: str = ""
    process: str = ""
    job_id: str = ""
    route: object = None
    robot_kwargs: dict = field(default_factory=dict)

    @property
    def start(self):
        return self.action == "start"


@dataclass(frozen=True)
class FinishDecision:
    action: str  # "none" | "failed" | "publish_done"
    process: str = ""
    job_id: str = ""
    route: object = None
    reason: str = ""


class MqttWorkflow:
    def __init__(self, monotonic=time.monotonic, wall_time=time.time):
        self._monotonic = monotonic
        self._wall_time = wall_time
        self._lock = threading.Lock()
        self._state = FlowState.IDLE
        self._active = False
        self._process = ""
        self._job_id = ""
        self._route = None
        self._task_name = ""
        self._deadline = None
        self._last_event = ""
        self._robot_kwargs = {}
        self._timestamps = {}

    # ------------------------------------------------------------------
    def _transition(self, new_state):
        if new_state not in FLOW_TRANSITIONS[self._state]:
            raise RuntimeError(
                f"MQTT workflow transition {self._state.value} -> {new_state.value} is not allowed"
            )
        self._state = new_state
        self._active = new_state in ACTIVE_FLOW_STATES
        if not self._active:
            self._deadline = None

    def _stamp(self, name):
        self._timestamps[name] = self._wall_time()

    # ------------------------------------------------------------------
    def is_active(self):
        with self._lock:
            return self._active

    @property
    def state(self):
        with self._lock:
            return self._state

    def active_route(self):
        with self._lock:
            return self._route if self._active else None

    def snapshot(self):
        with self._lock:
            return {
                "mqtt_flow_active": self._active,
                "mqtt_flow_process": self._process,
                "mqtt_flow_state": self._state.value,
                "mqtt_flow_job_id": self._job_id,
                "mqtt_flow_last_event": self._last_event,
            }

    def timestamps(self):
        """Wall-clock times (s) of workflow events of the current/last job."""
        with self._lock:
            return dict(self._timestamps)

    # ------------------------------------------------------------------
    def arm(self, process, route, robot_kwargs, timeout_sec, task_name=None):
        """Arm EXPORT/IMPORT. Returns ``(ok, reason_or_job_id)``.

        ``task_name``: the robot task that completes this job (an operator-built process);
        None = the legacy A/B route of that process.
        """
        key = str(process).strip().lower()
        if key not in PROCESSES:
            return False, f"unsupported process {process!r}"
        prefix, direction, legacy_task = PROCESSES[key]
        with self._lock:
            if self._active:
                return False, f"{self._process} job {self._job_id} is already active"
            self._transition(FlowState.WAIT_TRIGGER)
            self._process = key
            self._job_id = f"{prefix}_{time.strftime('%Y%m%d_%H%M%S', time.localtime(self._wall_time()))}"
            self._route = route
            self._task_name = legacy_task if task_name is None else str(task_name)
            self._deadline = self._monotonic() + float(timeout_sec)
            self._last_event = ""
            kwargs = dict(robot_kwargs)
            if task_name is None:
                kwargs["direction"] = direction
            self._robot_kwargs = kwargs
            self._timestamps = {}
            self._stamp("armed")
            return True, self._job_id

    def on_trigger(self, raw_payload, retained, fallback_route):
        """Classify a message received on the trigger topic."""
        with self._lock:
            route = self._route if self._active and self._route is not None else fallback_route
            if route is None or not route.trigger_matches(raw_payload):
                return TriggerDecision("ignore", "not the trigger payload")
            if retained:
                return TriggerDecision(
                    "reject",
                    f"{route.trigger_topic}={route.trigger_payload} rejected: retained message",
                    route=route,
                )
            if not self._active:
                return TriggerDecision(
                    "ignore", f"{route.trigger_payload} ignored: no EXPORT/IMPORT is armed",
                    route=route,
                )
            if self._state is not FlowState.WAIT_TRIGGER:
                return TriggerDecision(
                    "ignore", f"{route.trigger_payload} ignored: state={self._state.value}",
                    route=route,
                )
            self._transition(FlowState.ROBOT_TASK)
            # The trigger wait is over; the robot task has its own watchdogs.
            self._deadline = None
            self._last_event = route.trigger_payload
            self._stamp("trigger_received")
            return TriggerDecision(
                "start",
                process=self._process,
                job_id=self._job_id,
                route=route,
                robot_kwargs=dict(self._robot_kwargs),
            )

    def on_task_finished(self, task_name, success, reason=""):
        with self._lock:
            if not self._active or self._state is not FlowState.ROBOT_TASK:
                return FinishDecision("none")
            if str(task_name) != self._task_name:
                return FinishDecision("none")
            self._stamp("task_finished")
            if not success:
                self._transition(FlowState.ERROR)
                self._last_event = str(reason)
                return FinishDecision(
                    "failed", self._process, self._job_id, self._route, str(reason)
                )
            return FinishDecision("publish_done", self._process, self._job_id, self._route)

    def on_done_published(self, ok):
        with self._lock:
            if self._state is not FlowState.ROBOT_TASK:
                return False
            if ok:
                self._transition(FlowState.DONE)
                self._last_event = self._route.done_payload if self._route else ""
                self._stamp("done_published")
            else:
                self._transition(FlowState.ERROR)
                self._last_event = "CONVON_PUBLISH_FAILED"
            return True

    def fail(self, reason):
        """Fail the active job. Returns the process name, or '' if inactive."""
        with self._lock:
            if not self._active:
                return ""
            self._transition(FlowState.ERROR)
            self._last_event = str(reason)
            return self._process

    def cancel(self, reason):
        """Abort the active job. Returns ``(process, previous_state)`` or None."""
        with self._lock:
            if not self._active:
                return None
            previous = self._state
            self._transition(FlowState.ABORTED)
            self._last_event = str(reason)
            return self._process, previous

    def expired(self):
        """Return a timeout description if the active wait passed its deadline."""
        with self._lock:
            if not self._active or self._deadline is None:
                return ""
            if self._monotonic() <= self._deadline:
                return ""
            if self._state is FlowState.WAIT_TRIGGER and self._route is not None:
                return f"timeout waiting for {self._route.trigger_topic}={self._route.trigger_payload}"
            return f"timeout waiting in {self._state.value}"
