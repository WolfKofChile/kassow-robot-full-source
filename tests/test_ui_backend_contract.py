"""UI freshness rules must match the application's own gates (offline backend only)."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from kr810_gui.offline.backend import OfflineBackend
from kr810_gui.runtime.mqtt_flow_config import MqttFlowConfigRepository
from kr810_gui.settings.motion import STATE_STALE_SEC
from kr810_gui.ui.readiness import evaluate_readiness, joint_feedback_stale

NOW = 10_000.0
AGES = (None, 0.0, 0.01, STATE_STALE_SEC - 0.01, STATE_STALE_SEC, STATE_STALE_SEC + 0.01, 60.0)


class FreshnessContractTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        repo = MqttFlowConfigRepository(Path(self._tmp.name) / "mqtt_flow.json")
        self.backend = OfflineBackend(time_scale=50.0, mqtt_flow_repository=repo)
        self.backend.shutdown()  # stop the simulated cell so it cannot refresh the stamps

    def tearDown(self):
        self._tmp.cleanup()

    def _status_at(self, joint_age, system_age):
        self.backend._last_state_monotonic = 0.0 if joint_age is None else NOW - joint_age
        self.backend._last_system_state_monotonic = 0.0 if system_age is None else NOW - system_age
        with patch("kr810_gui.application.core.time.monotonic", return_value=NOW):
            return (
                self.backend._status_dict(),
                self.backend._joint_state_is_fresh(),
                self.backend._state_is_fresh(),
            )

    def test_joint_feedback_staleness_matches_joint_state_is_fresh(self):
        for age in AGES:
            with self.subTest(age=age):
                status, joint_fresh, _ = self._status_at(age, 0.1)
                self.assertEqual(joint_feedback_stale(status), not joint_fresh)

    def test_robot_state_row_matches_state_is_fresh(self):
        points = {"A": True, "A'": True, "B": True, "B'": True}
        for age in AGES:
            with self.subTest(age=age):
                status, _, state_fresh = self._status_at(0.1, age)
                rows = {c.key: c for c in evaluate_readiness(status, points, {}, None, "robot")}
                self.assertEqual(rows["robot_state"].state == "ok", state_fresh)


if __name__ == "__main__":
    unittest.main()
