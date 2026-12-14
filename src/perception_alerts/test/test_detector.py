import unittest

import numpy as np

from perception_alerts.detector import Detector, class_columns
from perception_alerts.targets import parse_targets

ENTRY = {"enabled": True, "label": 1, "alert": True, "coco_classes": [2], "min_score": 0.5,
         "min_sightings": 2, "merge_radius_m": 4.0, "center_height_m": 0.7}
TARGETS = parse_targets({"targets": {"car": ENTRY,
                                     "tree": {**ENTRY, "label": 2, "coco_classes": []}}})


class FakeNet:
    """Une seule cellule active : (0, 0) au pas 8, boîte de 32 px centrée en (16, 16)."""

    def setInput(self, blob):
        pass

    def forward(self):
        out = np.zeros((1, 52 * 52 + 26 * 26 + 13 * 13, 85), np.float32)
        out[0, 0, :5] = (2, 2, np.log(4), np.log(4), 0.9)
        out[0, 0, 5 + 2] = 0.8
        return out


class DetectorTest(unittest.TestCase):
    def test_columns(self):
        self.assertEqual(class_columns(TARGETS, 80, None), {"car": [2]})
        self.assertEqual(class_columns(TARGETS, 2, ["tree", "car"]), {"car": [1], "tree": [0]})
        self.assertEqual(class_columns(TARGETS, 1, None), {"car": [0]})
        with self.assertRaises(ValueError):
            class_columns(TARGETS, 2, None)

    def test_decode_and_letterbox(self):
        detector = Detector.__new__(Detector)
        detector.net, detector.targets, detector.size, detector.tiles = FakeNet(), TARGETS, 416, 1
        detector.columns = {"car": [2]}
        # Image deux fois plus grande que l'entrée : les pixels sont remis à son échelle.
        found = detector.detect(np.zeros((832, 832, 3), np.uint8))
        self.assertEqual([d.target for d in found], ["car"])
        self.assertAlmostEqual(found[0].score, 0.72, places=5)
        np.testing.assert_allclose(found[0].box, (0, 0, 64, 64), atol=1e-4)


if __name__ == "__main__":
    unittest.main()
