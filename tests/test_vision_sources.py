"""Offline frame sources. No real camera is ever opened here."""

import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from kr810_gui.settings.vision import load_vision_config
from kr810_gui.vision.sources import (
    ImageFolderSource,
    SyntheticSource,
    UsbCameraSource,
    VideoFileSource,
    make_source,
)


def write_video(path, frames=6, fps=10.0, size=(64, 48)):
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), fps, size)
    for index in range(frames):
        image = np.full((size[1], size[0], 3), index * 20, dtype=np.uint8)
        writer.write(image)
    writer.release()


class SyntheticSourceTests(unittest.TestCase):
    def test_frames_have_ground_truth_and_motion(self):
        source = SyntheticSource(width=320, height=180, fps=20.0)
        source.open()
        first, second = source.read(), source.read()
        source.close()
        self.assertEqual((first.width, first.height), (320, 180))
        self.assertEqual((first.seq, second.seq), (1, 2))
        self.assertEqual(first.source_id, "synthetic")
        self.assertEqual(len(first.ground_truth), 1)
        self.assertIn("giả lập", first.ground_truth[0].label)
        self.assertEqual(first.ground_truth[0].source, "synthetic")
        self.assertNotEqual(first.ground_truth[0].box.x, second.ground_truth[0].box.x)
        self.assertEqual(source.nominal_fps, 20.0)

    def test_read_before_open_fails(self):
        with self.assertRaises(RuntimeError):
            SyntheticSource().read()


class VideoFileSourceTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.path = Path(self._tmp.name) / "clip.avi"
        write_video(self.path)

    def tearDown(self):
        self._tmp.cleanup()

    def test_reads_all_frames_then_ends(self):
        source = VideoFileSource(self.path, loop=False)
        source.open()
        frames = []
        while True:
            frame = source.read()
            if frame is None:
                break
            frames.append(frame)
        source.close()
        self.assertEqual(len(frames), 6)
        self.assertEqual([f.seq for f in frames], list(range(1, 7)))
        self.assertEqual((frames[0].width, frames[0].height), (64, 48))
        self.assertAlmostEqual(source.nominal_fps, 10.0, places=0)

    def test_loop_restarts_with_increasing_seq(self):
        source = VideoFileSource(self.path, loop=True)
        source.open()
        seqs = [source.read().seq for _ in range(9)]
        source.close()
        self.assertEqual(seqs, list(range(1, 10)))

    def test_missing_file(self):
        with self.assertRaises(FileNotFoundError):
            VideoFileSource(Path(self._tmp.name) / "none.avi").open()


class ImageFolderSourceTests(unittest.TestCase):
    def test_sorted_images_and_end(self):
        with tempfile.TemporaryDirectory() as folder:
            for name, value in (("b.png", 2), ("a.png", 1), ("c.jpg", 3)):
                cv2.imwrite(str(Path(folder) / name), np.full((10, 12, 3), value * 40, dtype=np.uint8))
            (Path(folder) / "notes.txt").write_text("ignored")
            source = ImageFolderSource(folder, loop=False)
            source.open()
            frames = [source.read() for _ in range(3)]
            self.assertIsNone(source.read())
            source.close()
        self.assertEqual([f.source_id for f in frames], ["folder:a.png", "folder:b.png", "folder:c.jpg"])

    def test_empty_folder(self):
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(FileNotFoundError):
                ImageFolderSource(folder).open()


class MakeSourceTests(unittest.TestCase):
    def test_factory(self):
        synthetic = make_source(load_vision_config({"KR810_VISION_SOURCE": "synthetic",
                                                    "KR810_VISION_CAPTURE_FPS": "12"}))
        self.assertIsInstance(synthetic, SyntheticSource)
        self.assertEqual(synthetic.nominal_fps, 12.0)
        video = make_source(load_vision_config({"KR810_VISION_SOURCE": "file:/tmp/x.avi"}))
        self.assertIsInstance(video, VideoFileSource)
        folder = make_source(load_vision_config({"KR810_VISION_SOURCE": "folder:/tmp"}))
        self.assertIsInstance(folder, ImageFolderSource)

    def test_disabled_source_is_an_error(self):
        with self.assertRaises(ValueError):
            make_source(load_vision_config({}))

    def test_usb_needs_explicit_permission_and_is_not_opened(self):
        with self.assertRaises(PermissionError):
            make_source(load_vision_config({"KR810_VISION_SOURCE": "usb:0"}))
        usb = make_source(load_vision_config({"KR810_VISION_SOURCE": "usb:0", "KR810_VISION_ALLOW_USB": "1"}))
        self.assertIsInstance(usb, UsbCameraSource)
        self.assertFalse(usb.is_open)


if __name__ == "__main__":
    unittest.main()
