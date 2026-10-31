import unittest

from kr810_gui.application.status_publisher import StatusPublishPolicy


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class StatusPublishPolicyTests(unittest.TestCase):
    def test_volatile_changes_wait_for_heartbeat_and_real_changes_publish(self):
        clock = Clock()
        policy = StatusPublishPolicy(heartbeat_sec=1.0, monotonic=clock)
        status = {"process_state": "IDLE", "tcp_pos": [0, 0, 0], "system_state_age": 0.01}
        self.assertTrue(policy.should_publish(status))
        clock.now += 0.2
        self.assertFalse(policy.should_publish({**status, "tcp_pos": [1, 2, 3], "system_state_age": 0.2}))
        clock.now += 0.2
        self.assertTrue(policy.should_publish({**status, "process_state": "STARTING"}))
        clock.now += 1.1
        self.assertTrue(policy.should_publish({**status, "process_state": "STARTING"}))

    def test_force_always_publishes(self):
        policy = StatusPublishPolicy(monotonic=Clock())
        self.assertTrue(policy.should_publish({"a": 1}))
        self.assertTrue(policy.should_publish({"a": 1}, force=True))


if __name__ == "__main__":
    unittest.main()
