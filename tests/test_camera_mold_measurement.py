"""Empty-mold measurement: only one whole, empty mold mouth counts (no camera, no robot)."""

import unittest

import numpy as np

from kr810_gui.camera_pick.measurement import MeasurementRejected, summarize_mold
from kr810_gui.vision.worker.camera_pick_worker import detect


class Cal:
    mm_per_px = np.eye(2) * 0.35


def mold(**changes):
    return {"x": 600.0, "y": 300.0, "source": "cup_circle", "conf": 0.97, "partial": False, "occupied": False,
            "cup_radius_px": 110.0, **changes}


def frames(*places, picks=(), count=15):
    return [{"captured_at": 10.0 + i, "picks": list(picks), "places": [dict(p) for p in places]}
            for i in range(count)]


class MoldMeasurementTests(unittest.TestCase):
    def test_one_empty_mold(self):
        m = summarize_mold(frames(mold()), Cal, not_before=10.0)
        self.assertEqual(m.pixel.tolist(), [600.0, 300.0])
        self.assertEqual((m.valid, m.total), (15, 15))

    def test_a_partial_detection_at_the_border_is_ignored(self):
        # Lab capture pose 2026-12-12: the real mold (conf 0.98) plus a white cable loop seen as a partial mold.
        ghost = mold(x=244.0, y=715.0, conf=0.81, partial=True, cup_radius_px=106.0)
        m = summarize_mold(frames(mold(x=629.2, y=373.6, conf=0.98), ghost), Cal, not_before=10.0)
        self.assertEqual(m.pixel.tolist(), [629.2, 373.6])
        m = summarize_mold(frames(mold(), dict(ghost, occupied=True)), Cal, not_before=10.0)   # not our mold
        self.assertEqual(m.valid, 15)

    def test_small_round_part_outside_the_mold_is_ignored(self):
        bolt = {"x": 21.0, "y": 353.0, "source": "disc_circle", "conf": 0.504, "partial": False,
                "disc_radius_px": 15.0}
        m = summarize_mold(frames(mold(), picks=[bolt]), Cal, not_before=10.0)
        self.assertEqual(m.valid, 15)
        inside = dict(bolt, x=620.0, y=310.0)          # small metal inside the mold still counts
        with self.assertRaises(MeasurementRejected) as caught:
            summarize_mold(frames(mold(), picks=[inside]), Cal, not_before=10.0)
        self.assertIn("not empty", str(caught.exception))

    def test_pair_ignores_a_small_round_part_beside_the_disc(self):
        from kr810_gui.camera_pick.measurement import summarize_pair
        disc = {"x": 640.5, "y": 359.6, "source": "hub", "conf": 0.914, "partial": False, "disc_radius_px": 82.9}
        bolt = {"x": 21.0, "y": 353.0, "source": "disc_circle", "conf": 0.504, "partial": False,
                "disc_radius_px": 15.0}
        m = summarize_pair(frames(mold(x=640.9, y=363.6, occupied=True), picks=[disc, bolt]), Cal, not_before=10.0)
        self.assertEqual(m.valid, 15)
        self.assertEqual(m.pixel.tolist(), [640.5, 359.6])

    def test_refused(self):
        disc = {"x": 600.0, "y": 300.0, "conf": 0.9, "partial": False}
        tray = mold(source="tray_center", cup_radius_px=None)
        moving = [dict(f, places=[mold(x=600.0 + i)]) for i, f in enumerate(frames(mold()))]
        one_occupied = frames(mold())
        one_occupied[7] = frames(mold(occupied=True))[7]
        cases = {"occupied": (frames(mold(occupied=True)), "not empty"), "disc": (frames(mold(), picks=[disc]), "not empty"),
                 "one occupied frame": (one_occupied, "not empty"),
                 "two": (frames(mold(), mold(x=900.0)), "more than one"), "cut": (frames(mold(partial=True)), "border"),
                 "tray only": (frames(tray), "mouth"), "tray beside": (frames(mold(), tray), "more than one"),
                 "low": (frames(mold(conf=0.4)), "only 0"), "none": (frames(), "only 0"), "moving": (moving, "spread"),
                 "old worker": ([{"captured_at": 11.0, "picks": []}] * 15, "restart")}
        for name, (data, text) in cases.items():
            with self.subTest(name), self.assertRaises(MeasurementRejected) as caught:
                summarize_mold(data, Cal, not_before=10.0)
            self.assertIn(text, str(caught.exception))
        with self.assertRaises(MeasurementRejected):
            summarize_mold(frames(mold()), Cal, not_before=20.0)     # 5 fresh frames only

    def test_worker_marks_a_mold_with_only_a_hub_visible_as_occupied(self):
        result = {"picks": [], "places": [mold()],
                  "objects": [{"cls": "metal_center", "circle": {"cx": 610.0, "cy": 305.0, "r": 9.0}}]}
        picks, places = detect(lambda _image: result, None)
        self.assertEqual(picks, [])
        self.assertTrue(places[0]["occupied"])
        result["objects"][0]["circle"]["cx"] = 900.0
        result["places"] = [mold()]
        self.assertFalse(detect(lambda _image: result, None)[1][0]["occupied"])


if __name__ == "__main__":
    unittest.main()
