import pathlib
import tempfile
import unittest
from unittest import mock

import numpy as np
from helpers import TARGETS, sighting

from perception_alerts import dedup as dedup_module
from perception_alerts.dedup import Deduplicator, crop_around, encode_jpeg


class DedupTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.state = pathlib.Path(temporary.name) / "onboard.json"
        self.dedup = Deduplicator(TARGETS, self.state)

    def see(self, dedup, x, start, count=3):
        return [a for t in range(start, start + count)
                for a in dedup.add_frame(t, [sighting(x)])]

    def test_needs_distinct_frames(self):
        self.assertEqual(self.dedup.add_frame(1.0, [sighting(), sighting(1.0)]), [])
        self.assertEqual(self.dedup.add_frame(1.0, [sighting()]), [])  # même image
        self.assertEqual(self.dedup.add_frame(2.0, [sighting(1.0, 0.9)]), [])
        raised = self.dedup.add_frame(3.0, [sighting(0.5)])
        self.assertEqual([(a["sightings"], a["score"]) for a in raised], [(3, 0.9)])
        self.assertEqual(self.dedup.add_frame(4.0, [sighting()]), [])  # levée une seule fois

    def test_distance_and_non_alert_targets(self):
        self.assertEqual(len(self.see(self.dedup, 0.0, 0)), 1)
        self.assertEqual(len(self.see(self.dedup, 20.0, 10)), 1)
        for t in range(20, 25):
            self.assertEqual(self.dedup.add_frame(t, [sighting(50.0, target="tree")]), [])

    def test_updates_are_spaced(self):
        self.see(self.dedup, 0.0, 0)
        self.assertEqual([a["sightings"] for a in self.dedup.due(100.0)], [3])
        self.dedup.add_frame(3, [sighting()])
        self.assertEqual(self.dedup.due(101.0), [])
        self.assertEqual([a["sightings"] for a in self.dedup.due(102.0)], [4])
        self.assertEqual(self.dedup.due(200.0), [])  # rien de neuf

    def test_unknown_position_does_not_flood(self):
        # Même cible vue en continu, puis en clignotant, sans position : une seule alerte.
        raised = self.see(self.dedup, None, 0, 100)
        raised += [a for t in range(100, 400, 20)
                   for a in self.dedup.add_frame(t, [sighting(None), sighting(None, 0.9)])]
        self.assertEqual(len(raised), 1)
        self.assertIsNone(raised[0]["position"])
        # Disparue plus longtemps que la fenêtre : nouvel épisode, une seule nouvelle alerte.
        self.assertEqual(len(self.see(self.dedup, None, 500, 10)), 1)

    def test_unknown_and_located_alerts_stay_apart(self):
        self.assertEqual(len(self.see(self.dedup, 0.0, 0)), 1)
        self.assertEqual(len(self.see(self.dedup, None, 3)), 1)
        self.assertEqual(self.see(self.dedup, 0.0, 6), [])

    def test_stale_unlocated_candidate_is_forgotten(self):
        self.see(self.dedup, None, 0, 2)
        self.assertEqual(self.dedup.add_frame(100, [sighting(None)]), [])

    def test_memory_survives_restart(self):
        first = self.see(self.dedup, 0.0, 0)[0]
        reloaded = Deduplicator(TARGETS, self.state)
        self.assertEqual(self.see(reloaded, 1.0, 10), [])
        self.assertEqual(reloaded.alerts[0]["uuid"], first["uuid"])
        self.state.write_text("{abîmé", encoding="utf-8")
        messages = []
        self.assertEqual(Deduplicator(TARGETS, self.state, log=messages.append).alerts, [])
        self.assertEqual(len(messages), 1)

    def test_memory_is_bounded(self):
        with mock.patch.multiple(dedup_module, MAX_CANDIDATES=5, MAX_IMAGES=2):
            for t in range(20):
                self.dedup.add_frame(t, [sighting(100.0 * t)])  # détections isolées
            self.assertEqual(len(self.dedup.candidates), 5)
            for i in range(4):
                self.see(self.dedup, -100.0 * (i + 1), 100 + 10 * i)
                self.dedup.due(1000.0)
                self.dedup.add_frame(105 + 10 * i, [])
            self.assertEqual(sum(a["crop"] is not None for a in self.dedup.alerts), 2)

    def test_failed_upload_is_offered_again(self):
        self.see(self.dedup, 0.0, 0)
        record = self.dedup.due(0.0)[0]
        self.dedup.retry(record["uuid"])
        self.assertEqual([a["uuid"] for a in self.dedup.due(10.0)], [record["uuid"]])

    def test_crop_and_jpeg(self):
        image = np.zeros((100, 100, 3), np.uint8)
        crop, box = crop_around(image, (40, 40, 60, 60))
        self.assertEqual(crop.shape, (40, 40, 3))
        self.assertEqual(box, (0.5, 0.5, 0.5, 0.5))
        crop, _ = crop_around(image, (0, 0, 20, 20))
        self.assertEqual(crop.shape, (30, 30, 3))
        self.assertEqual(encode_jpeg(np.zeros((3000, 4000, 3), np.uint8))[:2], b"\xff\xd8")


if __name__ == "__main__":
    unittest.main()
