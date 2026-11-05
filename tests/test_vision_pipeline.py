"""Latest-frame pipeline: threads, dropping, rate limit, terminal states."""

import threading
import time
import unittest

import numpy as np

from kr810_gui.vision.detectors import NullDetector
from kr810_gui.vision.pipeline import LatestSlot, VisionPipeline
from kr810_gui.vision.types import Frame


class FakeSource:
    source_id = "fake"

    def __init__(self, fps=200.0, frames=None, fail_at=None, block=None):
        self.nominal_fps = fps
        self.frames = frames
        self.fail_at = fail_at
        self.block = block
        self.seq = 0
        self.closed = False

    def open(self):
        pass

    def read(self):
        if self.block is not None:
            self.block.wait(5.0)
        self.seq += 1
        if self.fail_at is not None and self.seq >= self.fail_at:
            raise OSError("camera unplugged")
        if self.frames is not None and self.seq > self.frames:
            return None
        return Frame(np.zeros((4, 4, 3), np.uint8), self.seq, time.monotonic(), time.time(), "fake")

    def close(self):
        self.closed = True


class SlowDetector(NullDetector):
    name = "slow"

    def __init__(self, delay=0.05, fail=False):
        self.delay = delay
        self.fail = fail
        self.closed = False

    def detect(self, frame):
        time.sleep(self.delay)
        if self.fail:
            raise RuntimeError("model crashed")
        return ()

    def close(self):
        self.closed = True


class Collector:
    def __init__(self):
        self.items = []
        self.threads = {}
        self.lock = threading.Lock()

    def __call__(self, snapshot):
        with self.lock:
            self.items.append(snapshot)
            self.threads.setdefault(snapshot.state, set()).add(threading.current_thread().name)

    def states(self):
        with self.lock:
            return [s.state for s in self.items]

    def running(self):
        with self.lock:
            return [s for s in self.items if s.state == "running"]


def wait_for(predicate, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return False


class LatestSlotTests(unittest.TestCase):
    def test_overwrites_and_counts_drops(self):
        slot = LatestSlot()
        self.assertFalse(slot.put(1))
        self.assertTrue(slot.put(2))
        self.assertEqual(slot.dropped, 1)
        self.assertEqual(slot.take(0.01), 2)
        self.assertIsNone(slot.take(0.01))

    def test_close_wakes_a_waiting_taker(self):
        slot = LatestSlot()
        result = []
        worker = threading.Thread(target=lambda: result.append(slot.take(5.0)))
        worker.start()
        slot.close()
        worker.join(1.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(result, [None])


class PipelineTests(unittest.TestCase):
    def run_pipeline(self, source, detector, seconds=0.4, ui_fps=50.0):
        sink = Collector()
        pipeline = VisionPipeline(source, detector, sink, ui_fps=ui_fps)
        pipeline.start()
        time.sleep(seconds)
        pipeline.stop()
        return pipeline, sink

    def test_runs_off_the_calling_thread_and_stops_cleanly(self):
        pipeline, sink = self.run_pipeline(FakeSource(fps=100.0), NullDetector())
        running = sink.running()
        self.assertGreater(len(running), 3)
        # frames are processed off the caller's thread; only stop() itself may publish "stopped" here
        self.assertEqual(sink.threads["running"], {"vision-inference"})
        seqs = [s.frame.seq for s in running]
        self.assertEqual(seqs, sorted(set(seqs)))
        self.assertEqual(sink.states()[-1], "stopped")
        self.assertEqual(pipeline.state, "stopped")
        self.assertFalse(pipeline.stats()["alive"])
        self.assertTrue(pipeline.source.closed)

    def test_slow_detector_drops_frames_instead_of_queueing(self):
        pipeline, sink = self.run_pipeline(FakeSource(fps=200.0), SlowDetector(0.05), seconds=0.6)
        running = sink.running()
        self.assertGreater(pipeline.stats()["dropped"], 10)
        self.assertLess(running[-1].latency_ms, 150.0)  # no backlog: newest frame is processed
        gaps = [b.frame.seq - a.frame.seq for a, b in zip(running, running[1:])]
        self.assertTrue(any(gap > 1 for gap in gaps))
        self.assertGreater(running[-1].inference_ms, 40.0)

    def test_ui_rate_limit(self):
        _pipeline, sink = self.run_pipeline(FakeSource(fps=200.0), NullDetector(), seconds=0.5, ui_fps=10.0)
        self.assertLessEqual(len(sink.running()), 7)

    def test_end_of_source_publishes_ended(self):
        sink = Collector()
        pipeline = VisionPipeline(FakeSource(fps=100.0, frames=5), NullDetector(), sink, ui_fps=100.0)
        pipeline.start()
        self.assertTrue(wait_for(lambda: "ended" in sink.states()))
        self.assertEqual(pipeline.state, "ended")
        pipeline.stop()

    def test_source_error_becomes_error_snapshot(self):
        sink = Collector()
        pipeline = VisionPipeline(FakeSource(fps=100.0, fail_at=3), NullDetector(), sink)
        pipeline.start()
        self.assertTrue(wait_for(lambda: "error" in sink.states()))
        error = [s for s in sink.items if s.state == "error"][0]
        self.assertIn("camera unplugged", error.message)
        pipeline.stop()

    def test_detector_error_becomes_error_snapshot(self):
        sink = Collector()
        detector = SlowDetector(0.0, fail=True)
        pipeline = VisionPipeline(FakeSource(fps=100.0), detector, sink)
        pipeline.start()
        self.assertTrue(wait_for(lambda: "error" in sink.states()))
        pipeline.stop()
        self.assertTrue(detector.closed)

    def test_stop_returns_even_if_source_blocks_and_is_idempotent(self):
        block = threading.Event()
        sink = Collector()
        pipeline = VisionPipeline(FakeSource(fps=100.0, block=block), NullDetector(), sink)
        pipeline.start()
        time.sleep(0.05)
        started = time.monotonic()
        pipeline.stop(timeout=0.3)
        self.assertLess(time.monotonic() - started, 1.0)
        self.assertEqual(pipeline.state, "stopped")
        pipeline.stop(timeout=0.3)
        self.assertEqual(sink.states().count("stopped"), 1)
        block.set()

    def test_callback_errors_do_not_kill_the_pipeline(self):
        calls = []

        def flaky(snapshot):
            calls.append(snapshot)
            if len(calls) == 1:
                raise ValueError("gui went away")

        pipeline = VisionPipeline(FakeSource(fps=100.0), NullDetector(), flaky, ui_fps=50.0)
        pipeline.start()
        self.assertTrue(wait_for(lambda: len(calls) > 3))
        pipeline.stop()
        self.assertGreaterEqual(pipeline.stats()["callback_errors"], 1)


class OwnershipSource(FakeSource):
    """Records which thread closes it and whether close() raced a read()."""

    def __init__(self, block_read=None, block_open=None):
        super().__init__(fps=100.0, block=block_read)
        self.block_open = block_open
        self.in_read = False
        self.closed_during_read = False
        self.closed_by = None
        self.opened = False

    def open(self):
        if self.block_open is not None:
            self.block_open.wait(5.0)
        self.opened = True

    def read(self):
        self.in_read = True
        try:
            return super().read()
        finally:
            self.in_read = False

    def close(self):
        self.closed_during_read = self.closed_during_read or self.in_read
        self.closed_by = threading.current_thread().name
        self.closed = True


class ResourceOwnershipTests(unittest.TestCase):
    def test_source_is_closed_by_its_own_thread_never_mid_read(self):
        block = threading.Event()
        source = OwnershipSource(block_read=block)
        pipeline = VisionPipeline(source, NullDetector(), Collector())
        pipeline.start()
        time.sleep(0.05)
        pipeline.stop(timeout=0.2)  # capture thread is stuck inside read()
        self.assertFalse(source.closed_during_read)
        block.set()
        self.assertTrue(wait_for(lambda: source.closed))
        self.assertEqual(source.closed_by, "vision-capture")
        self.assertFalse(source.closed_during_read)

    def test_source_opened_after_stop_is_still_closed(self):
        gate = threading.Event()
        source = OwnershipSource(block_open=gate)
        pipeline = VisionPipeline(source, NullDetector(), Collector())
        pipeline.start()
        pipeline.stop(timeout=0.1)  # open() still blocking
        gate.set()
        self.assertTrue(wait_for(lambda: source.opened and source.closed))

    def test_detector_failure_also_stops_capture(self):
        source = OwnershipSource()
        sink = Collector()
        pipeline = VisionPipeline(source, SlowDetector(0.0, fail=True), sink)
        pipeline.start()
        self.assertTrue(wait_for(lambda: "error" in sink.states()))
        self.assertTrue(wait_for(lambda: not pipeline.stats()["alive"]))
        self.assertTrue(source.closed)
        pipeline.stop()

    def test_start_after_stop_is_refused(self):
        pipeline = VisionPipeline(FakeSource(), NullDetector(), Collector())
        pipeline.start()
        pipeline.stop()
        with self.assertRaises(RuntimeError):
            pipeline.start()
        never_started = VisionPipeline(FakeSource(), NullDetector(), Collector())
        never_started.stop()
        with self.assertRaises(RuntimeError):
            never_started.start()

    def test_no_running_snapshot_after_stopped(self):
        sink = Collector()
        pipeline = VisionPipeline(FakeSource(fps=200.0), SlowDetector(0.02), sink, ui_fps=0)
        pipeline.start()
        time.sleep(0.15)
        pipeline.stop(timeout=0.01)
        time.sleep(0.15)
        states = sink.states()
        self.assertEqual(states[-1], "stopped")
        self.assertEqual(states.count("stopped"), 1)


if __name__ == "__main__":
    unittest.main()
