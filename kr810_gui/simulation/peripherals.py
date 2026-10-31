"""Pure state machine for the KR810 peripheral simulator.

This module never opens a network connection and never commands the robot.  It
turns process events and a real ESP32 detection into proposed MQTT
publications.  It can also translate a successfully completed robot process
into a plain-text conveyor-resume command.  The CLI decides whether proposals
are only logged or are actually published.
"""

from dataclasses import dataclass
import json
import math
import re
import time


JOB_ID_PATTERN = re.compile(r"^(EXP|IMP)_\d{8}_\d{6}$")
PROCESS_MESSAGE_MAX_AGE_SEC = 30.0
PROCESS_MESSAGE_FUTURE_TOLERANCE_SEC = 5.0


@dataclass(frozen=True)
class PublishAction:
    topic: str
    payload: object
    reason: str


class PeripheralSimulationCore:
    """Bridge a real raw sensor and a simulated conveyor into KR810 interlocks.

    Safety properties:
    - a process must have been started by the KR810 application;
    - a retained sensor message never creates an item interlock;
    - state-transition mode requires OFF before a fresh ON;
    - detect-only mode accepts only the configured fresh payload;
    - each ready/item/conveyor event is emitted at most once per job;
    - conveyor resume is proposed only after item and conveyor-stop interlocks
      were emitted and the application reports successful robot completion;
    - the simulator never creates a process start or robot command.
    """

    def __init__(
        self,
        *,
        export_topic="kr810/process/export",
        import_topic="kr810/process/import",
        raw_sensor_topic="esp32/sensor/status",
        sensor_interlock_topic="sim/esp32/sensor/interlock",
        conveyor_topic="sim/plc/conveyor/status",
        conveyor_command_topic="MASTER",
        conveyor_resume_payload="CONVON",
        sensor_trigger_mode="state-transition",
        detected_payload="ON",
        source="kr810_peripheral_sim",
        ready_settle_sec=0.5,
        conveyor_delay_sec=1.5,
    ):
        topics = {
            "export_topic": str(export_topic),
            "import_topic": str(import_topic),
            "raw_sensor_topic": str(raw_sensor_topic),
            "sensor_interlock_topic": str(sensor_interlock_topic),
            "conveyor_topic": str(conveyor_topic),
            "conveyor_command_topic": str(conveyor_command_topic),
        }
        empty = [name for name, value in topics.items() if not value.strip()]
        if empty:
            raise ValueError("MQTT topics must be non-empty: " + ", ".join(empty))
        if topics["raw_sensor_topic"] == topics["sensor_interlock_topic"]:
            raise ValueError("raw sensor and normalized interlock topics must differ")
        sensor_trigger_mode = str(sensor_trigger_mode).strip().lower()
        if sensor_trigger_mode not in {"state-transition", "detect-only"}:
            raise ValueError(
                "sensor_trigger_mode must be 'state-transition' or 'detect-only'"
            )
        detected_payload = str(detected_payload).strip()
        conveyor_resume_payload = str(conveyor_resume_payload).strip()
        if not detected_payload:
            raise ValueError("detected_payload must be non-empty")
        if not conveyor_resume_payload:
            raise ValueError("conveyor_resume_payload must be non-empty")
        if float(ready_settle_sec) < 0.0 or float(conveyor_delay_sec) < 0.0:
            raise ValueError("simulation delays must be non-negative")

        self.export_topic = topics["export_topic"]
        self.import_topic = topics["import_topic"]
        self.raw_sensor_topic = topics["raw_sensor_topic"]
        self.sensor_interlock_topic = topics["sensor_interlock_topic"]
        self.conveyor_topic = topics["conveyor_topic"]
        self.conveyor_command_topic = topics["conveyor_command_topic"]
        self.conveyor_resume_payload = conveyor_resume_payload
        self.sensor_trigger_mode = sensor_trigger_mode
        self.detected_payload = detected_payload
        self.source = str(source).strip() or "kr810_peripheral_sim"
        self.ready_settle_sec = float(ready_settle_sec)
        self.conveyor_delay_sec = float(conveyor_delay_sec)

        self.active = None
        self.last_sensor_state = None
        self.sensor_armed = False
        self.ready_monotonic = None
        self.item_sent = False
        self.conveyor_due_monotonic = None
        self.conveyor_sent = False

    @staticmethod
    def _json_object(raw_payload):
        try:
            text = (
                raw_payload.decode("utf-8").strip()
                if isinstance(raw_payload, bytes)
                else str(raw_payload).strip()
            )
            payload = json.loads(text)
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError):
            return None
        return payload if isinstance(payload, dict) else None

    @staticmethod
    def _raw_text(raw_payload):
        try:
            return (
                raw_payload.decode("utf-8").strip()
                if isinstance(raw_payload, bytes)
                else str(raw_payload).strip()
            )
        except UnicodeDecodeError:
            return None

    @classmethod
    def _sensor_state(cls, raw_payload):
        text = cls._raw_text(raw_payload)
        if text is None:
            return None
        value = text.upper()
        return value if value in {"ON", "OFF"} else None

    @staticmethod
    def _job_matches(process, job_id):
        value = str(job_id or "").strip()
        match = JOB_ID_PATTERN.fullmatch(value)
        if match is None:
            return False
        return match.group(1) == ("EXP" if process == "export" else "IMP")

    def _payload(self, event, *, wall_time):
        return {
            "event": str(event),
            "process": self.active["process"],
            "job_id": self.active["job_id"],
            "source": self.source,
            "timestamp": float(wall_time),
        }

    def _start_process(self, process, job_id, *, wall_time, monotonic_time):
        if self.active == {"process": process, "job_id": job_id}:
            return []
        self.active = {"process": process, "job_id": job_id}
        self.sensor_armed = (
            self.sensor_trigger_mode == "detect-only"
            or self.last_sensor_state == "OFF"
        )
        self.ready_monotonic = float(monotonic_time)
        self.item_sent = False
        self.conveyor_due_monotonic = None
        self.conveyor_sent = False
        ready_event = "export_ready" if process == "export" else "import_ready"
        return [
            PublishAction(
                self.sensor_interlock_topic,
                self._payload(ready_event, wall_time=wall_time),
                "external controller ready",
            )
        ]

    def _finish_process(self, process, job_id):
        if self.active != {"process": process, "job_id": job_id}:
            return
        self.active = None
        self.sensor_armed = False
        self.ready_monotonic = None
        self.item_sent = False
        self.conveyor_due_monotonic = None
        self.conveyor_sent = False

    def _handle_process(self, topic, raw_payload, retained, wall_time, monotonic_time):
        if retained:
            return []
        payload = self._json_object(raw_payload)
        if payload is None:
            return []
        process = "export" if topic == self.export_topic else "import"
        event = payload.get("event")
        job_id = str(payload.get("job_id", "")).strip()
        timestamp = payload.get("timestamp")
        if isinstance(timestamp, bool) or not isinstance(timestamp, (int, float)):
            return []
        timestamp = float(timestamp)
        if not math.isfinite(timestamp):
            return []
        if not (
            float(wall_time) - PROCESS_MESSAGE_MAX_AGE_SEC
            <= timestamp
            <= float(wall_time) + PROCESS_MESSAGE_FUTURE_TOLERANCE_SEC
        ):
            return []
        if (
            payload.get("process") != process
            or payload.get("source") != "kr810_app"
            or not self._job_matches(process, job_id)
        ):
            return []
        if event == f"{process}_start":
            return self._start_process(
                process,
                job_id,
                wall_time=wall_time,
                monotonic_time=monotonic_time,
            )
        if event == f"{process}_done":
            can_resume = (
                self.active == {"process": process, "job_id": job_id}
                and self.item_sent
                and self.conveyor_sent
            )
            self._finish_process(process, job_id)
            if can_resume:
                return [
                    PublishAction(
                        self.conveyor_command_topic,
                        self.conveyor_resume_payload,
                        "robot completed successfully; resume conveyor",
                    )
                ]
            return []
        if event in {f"{process}_fault", f"{process}_aborted"}:
            self._finish_process(process, job_id)
        return []

    def _handle_sensor(self, raw_payload, retained, wall_time, monotonic_time):
        if self.sensor_trigger_mode == "detect-only":
            return self._handle_detect_only_sensor(
                raw_payload, retained, wall_time, monotonic_time
            )

        state = self._sensor_state(raw_payload)
        if state is None:
            return []
        self.last_sensor_state = state

        # OFF is a safe arming baseline, including a retained OFF received when
        # the simulator first subscribes.  A retained ON can never release an
        # interlock.
        if state == "OFF":
            if self.active is not None:
                self.sensor_armed = True
            return []
        if retained or self.active is None or self.item_sent or not self.sensor_armed:
            return []
        if self.ready_monotonic is None:
            return []
        if float(monotonic_time) < self.ready_monotonic + self.ready_settle_sec:
            self.sensor_armed = False
            return []

        self.sensor_armed = False
        self.item_sent = True
        self.conveyor_due_monotonic = float(monotonic_time) + self.conveyor_delay_sec
        return [
            PublishAction(
                self.sensor_interlock_topic,
                self._payload("item_at_station", wall_time=wall_time),
                "fresh real ESP32 OFF-to-ON detection",
            )
        ]

    def _handle_detect_only_sensor(
        self, raw_payload, retained, wall_time, monotonic_time
    ):
        payload = self._raw_text(raw_payload)
        if payload != self.detected_payload:
            return []
        if retained or self.active is None or self.item_sent:
            return []
        if self.ready_monotonic is None:
            return []
        if float(monotonic_time) < self.ready_monotonic + self.ready_settle_sec:
            return []

        self.sensor_armed = False
        self.item_sent = True
        self.conveyor_due_monotonic = float(monotonic_time) + self.conveyor_delay_sec
        return [
            PublishAction(
                self.sensor_interlock_topic,
                self._payload("item_at_station", wall_time=wall_time),
                "fresh real ESP32 detect-only payload",
            )
        ]

    def handle_message(
        self,
        topic,
        raw_payload,
        *,
        retained=False,
        wall_time=None,
        monotonic_time=None,
    ):
        wall_time = time.time() if wall_time is None else float(wall_time)
        monotonic_time = (
            time.monotonic() if monotonic_time is None else float(monotonic_time)
        )
        topic = str(topic)
        if topic in {self.export_topic, self.import_topic}:
            return self._handle_process(
                topic, raw_payload, bool(retained), wall_time, monotonic_time
            )
        if topic == self.raw_sensor_topic:
            return self._handle_sensor(
                raw_payload, bool(retained), wall_time, monotonic_time
            )
        return []

    def tick(self, *, wall_time=None, monotonic_time=None):
        wall_time = time.time() if wall_time is None else float(wall_time)
        monotonic_time = (
            time.monotonic() if monotonic_time is None else float(monotonic_time)
        )
        if (
            self.active is None
            or not self.item_sent
            or self.conveyor_sent
            or self.conveyor_due_monotonic is None
            or monotonic_time < self.conveyor_due_monotonic
        ):
            return []
        self.conveyor_sent = True
        return [
            PublishAction(
                self.conveyor_topic,
                self._payload("conveyor_stopped", wall_time=wall_time),
                "assumed conveyor stopped after configured delay; no PLC acknowledgement",
            )
        ]
