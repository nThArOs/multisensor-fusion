"""eval_detector.py doit mesurer le détecteur du drone, pas une copie qui s'en écarte."""
import contextlib
import importlib.util
import io
import pathlib
import sys
import tempfile
import unittest
from unittest import mock

import cv2
import numpy as np

from perception_alerts import detector
from perception_alerts.targets import parse_targets

SCRIPT = pathlib.Path(__file__).resolve().parents[2] / "perception_sim/scripts/eval_detector.py"
TARGETS = """targets:
  car: &car {enabled: true, label: 1, alert: true, coco_classes: [2], min_score: 0.5,
             min_sightings: 2, merge_radius_m: 4.0, center_height_m: 0.7}
  tree: {<<: *car, label: 2, coco_classes: []}
"""


class FakeNet:
    """Modèle à deux classes, une cellule active : voiture 0,8 et arbre 0,7, boîte de 32 px."""

    def setInput(self, blob):
        pass

    def forward(self):
        out = np.zeros((1, 52 * 52 + 26 * 26 + 13 * 13, 7), np.float32)
        out[0, 0] = (2, 2, np.log(4), np.log(4), 1.0, 0.8, 0.7)
        return out


@unittest.skipUnless(SCRIPT.is_file(), "script de simulation absent")
class EvalDetectorTest(unittest.TestCase):
    def test_uses_the_onboard_decoding(self):
        spec = importlib.util.spec_from_file_location("eval_detector", SCRIPT)
        module = importlib.util.module_from_spec(spec)
        with mock.patch.object(sys, "path", list(sys.path)):
            spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as folder:
            root = pathlib.Path(folder)
            (root / "images").mkdir()
            (root / "labels").mkdir()
            cv2.imwrite(str(root / "images/a.jpg"), np.zeros((416, 416, 3), np.uint8))
            (root / "labels/a.txt").write_text(f"0 {16 / 416} {16 / 416} {32 / 416} {32 / 416}\n")
            (root / "classes.txt").write_text("car\ntree\n")
            (root / "model.classes.txt").write_text("car\ntree\n")
            (root / "targets.yaml").write_text(TARGETS)
            argv = ["eval", folder, str(root / "model.onnx"), "--targets",
                    str(root / "targets.yaml")]
            output = io.StringIO()
            with mock.patch.object(cv2.dnn, "readNetFromONNX", lambda path: FakeNet()), \
                    mock.patch.object(sys, "argv", argv), contextlib.redirect_stdout(output):
                module.main()
        self.assertIs(module.Detector, detector.Detector)
        text = output.getvalue()
        self.assertIn("[car] 1 à trouver, AP@0.5 : 100.0 %", text)
        self.assertIn("seuil 0.50 (seuil de vol)", text)
        # À bord, une cellule ne désigne qu'une cible : aucun « arbre » sur cette voiture.
        self.assertIn("[tree] aucune annotation à trouver (0 fausses détections)", text)

    def test_score_floor_overrides_target_threshold(self):
        targets = parse_targets({"targets": {"car": {
            "enabled": True, "label": 1, "alert": True, "coco_classes": [2], "min_score": 0.9,
            "min_sightings": 2, "merge_radius_m": 4.0, "center_height_m": 0.7}}})
        net = detector.Detector.__new__(detector.Detector)
        net.net, net.targets, net.size, net.tiles = FakeNet(), targets, 416, 1
        net.columns = {"car": [0]}
        image = np.zeros((416, 416, 3), np.uint8)
        self.assertEqual(net.detect(image), [])
        self.assertEqual(len(net.detect(image, min_score=0.01)), 1)


if __name__ == "__main__":
    unittest.main()
