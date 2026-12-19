"""Rate policy for the retained MQTT status publication.

The GUI receives every status update (throttled to 5 Hz by the application).
The broker only needs a status when something meaningful changed, plus a slow
heartbeat so a subscriber that joins later sees a recent value. Continuously
changing measurements (ages, TCP pose, elapsed time) do not count as a change.
"""

import time

VOLATILE_STATUS_KEYS = frozenset(
    {
        "system_state_age",
        "joint_feedback_age",
        "tcp_pos",
        "tcp_rot",
        "process_elapsed_sec",
        "master_speed_pct",
    }
)


def status_signature(status):
    return tuple(
        sorted(
            (key, repr(value))
            for key, value in dict(status).items()
            if key not in VOLATILE_STATUS_KEYS
        )
    )


class StatusPublishPolicy:
    def __init__(self, heartbeat_sec=1.0, monotonic=time.monotonic):
        self.heartbeat_sec = float(heartbeat_sec)
        self._monotonic = monotonic
        self._last_signature = None
        self._last_publish = 0.0

    def should_publish(self, status, force=False):
        now = self._monotonic()
        signature = status_signature(status)
        due = (
            force
            or signature != self._last_signature
            or now - self._last_publish >= self.heartbeat_sec
        )
        if due:
            self._last_signature = signature
            self._last_publish = now
        return due
