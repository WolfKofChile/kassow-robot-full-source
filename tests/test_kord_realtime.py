import unittest

from kr810_gui.kord.realtime import KordRealtimeAdapter, parse_kord_line


class FakeClock:
    def __init__(self, value=10.0):
        self.value = value

    def monotonic(self):
        return self.value


class FakeProcess:
    def __init__(self, exit_code=None):
        self.exit_code = exit_code

    def poll(self):
        return self.exit_code


class KordRealtimeTests(unittest.TestCase):
    def test_ready_parsing(self):
        self.assertEqual(parse_kord_line("READY").kind, "ready")

    def test_valid_seven_joint_line(self):
        parsed = parse_kord_line("J,1,2,3,4,5,6,7")
        self.assertEqual(parsed.kind, "joints")
        self.assertEqual(parsed.joints_deg, (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0))

    def test_malformed_lines_and_joint_counts_are_ignored(self):
        for line in ("", "noise", "J,1,2,3,4,5,6", "J,1,2,3,4,5,6,7,8,9", "J,1,x,3,4,5,6,7"):
            with self.subTest(line=line):
                self.assertEqual(parse_kord_line(line).kind, "ignored")

    def test_master_speed_parsing_preserves_normalization(self):
        self.assertEqual(parse_kord_line("J,1,2,3,4,5,6,7,0.5").master_speed_pct, 50.0)
        self.assertEqual(parse_kord_line("J,1,2,3,4,5,6,7,75").master_speed_pct, 75.0)
        self.assertEqual(parse_kord_line("J,1,2,3,4,5,6,7,200").master_speed_pct, 100.0)
        self.assertIsNone(parse_kord_line("J,1,2,3,4,5,6,7,nan").master_speed_pct)

    def test_unavailable_and_stale_feedback_are_not_live(self):
        clock = FakeClock()
        adapter = KordRealtimeAdapter(monotonic=clock.monotonic)
        self.assertFalse(adapter.live())
        adapter.process = FakeProcess()
        adapter.owned = True
        adapter.source_kind = "direct"
        adapter.handle_stdout_line("READY")
        adapter.handle_stdout_line("J,1,2,3,4,5,6,7")
        self.assertTrue(adapter.live())
        clock.value += 0.76
        self.assertFalse(adapter.live())

    def test_valid_sample_callback_carries_seven_joints_and_timestamp(self):
        clock = FakeClock(42.0)
        samples = []
        adapter = KordRealtimeAdapter(
            monotonic=clock.monotonic,
            on_sample=lambda joints, speed, timestamp: samples.append(
                (joints, speed, timestamp)
            ),
        )
        adapter.handle_stdout_line("J,-1,-2,-3,-4,-5,-6,-7,0.8")
        self.assertEqual(samples, [([-1.0, -2.0, -3.0, -4.0, -5.0, -6.0, -7.0], 80.0, 42.0)])

    def test_ready_state_does_not_imply_physical_feedback(self):
        adapter = KordRealtimeAdapter()
        adapter.handle_stdout_line("READY")
        self.assertTrue(adapter.ready)
        self.assertFalse(adapter.live())

    def test_cached_sample_after_direct_helper_exit_is_not_live(self):
        clock = FakeClock()
        process = FakeProcess()
        adapter = KordRealtimeAdapter(monotonic=clock.monotonic)
        adapter.process = process
        adapter.owned = True
        adapter.source_kind = "direct"
        adapter.handle_stdout_line("READY")
        adapter.handle_stdout_line("J,1,2,3,4,5,6,7")
        self.assertTrue(adapter.live())
        process.exit_code = 1
        self.assertFalse(adapter.live())

    def test_ros_fallback_never_counts_as_direct_kord(self):
        adapter = KordRealtimeAdapter(monotonic=FakeClock().monotonic)
        adapter.process = FakeProcess()
        adapter.owned = True
        adapter.ready = True
        adapter.source_kind = "ros_fallback"
        adapter.last_sample_monotonic = 10.0
        self.assertFalse(adapter.live())


if __name__ == "__main__":
    unittest.main()
