import copy
import pathlib
import unittest

from perception_alerts.targets import enabled_names, load_targets, parse_targets

CONFIG = pathlib.Path(__file__).parents[1] / "config" / "targets.yaml"
CAR = {"enabled": True, "label": 1, "alert": True, "coco_classes": [2], "min_score": 0.5,
       "min_sightings": 2, "merge_radius_m": 4.0, "center_height_m": 0.7}


class TargetsTest(unittest.TestCase):
    def test_shipped_file(self):
        targets = load_targets(CONFIG)
        self.assertEqual(list(targets), ["car", "tree", "person"])
        self.assertEqual(enabled_names(targets),
                         [n for n, t in targets.items() if t.enabled])
        self.assertEqual(targets["car"].coco_classes, (2, 5, 7))
        self.assertFalse(targets["tree"].alert)

    def rejects(self, message, **changes):
        entry = copy.deepcopy(CAR)
        entry.update(changes)
        with self.assertRaisesRegex(ValueError, message):
            parse_targets({"targets": {"car": entry}})

    def test_invalid_entries(self):
        self.rejects("clé inconnue 'colour'", colour="red")
        self.rejects("label", label=0)
        self.rejects("label", label=True)
        self.rejects("min_score", min_score=2)
        self.rejects("coco_classes", coco_classes=[80])
        self.rejects("min_sightings", min_sightings=1.5)
        self.rejects("clé manquante 'models'", sim={"placement": "road"})

    def test_duplicate_label_and_unsafe_name(self):
        with self.assertRaisesRegex(ValueError, "label 1 déjà pris"):
            parse_targets({"targets": {"car": CAR, "bus": CAR}})
        with self.assertRaisesRegex(ValueError, "nom limité"):
            parse_targets({"targets": {"../car": CAR}})
        with self.assertRaises(ValueError):
            parse_targets({"targets": {}})


if __name__ == "__main__":
    unittest.main()
