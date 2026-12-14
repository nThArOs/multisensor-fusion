"""Données communes aux tests."""
import numpy as np

from perception_alerts.contract import alert_payload
from perception_alerts.dedup import Deduplicator, Sighting
from perception_alerts.targets import parse_targets

ENTRY = {"enabled": True, "label": 1, "alert": True, "coco_classes": [2], "min_score": 0.3,
         "min_sightings": 3, "merge_radius_m": 4.0, "center_height_m": 0.7}
TARGETS = parse_targets({"targets": {"car": ENTRY,
                                     "tree": {**ENTRY, "label": 2, "alert": False}}})


def sighting(x=0.0, score=0.5, target="car"):
    """x None : position inconnue."""
    crop = np.full((20, 30, 3), 128, np.uint8)
    position = None if x is None else (x, 0.0, 0.7)
    return Sighting(target, score, position, crop, (0.5, 0.5, 0.4, 0.4), b"\xff\xd8\xff-image")


def payload(drone_id="drone1", x=0.0, frames=3, score=0.5):
    """Message d'alerte tel qu'un drone le construit."""
    dedup = Deduplicator(TARGETS)
    for stamp in range(frames):
        dedup.add_frame(stamp, [sighting(x, score)])
    return alert_payload(drone_id, dedup.due(0.0)[0], 0)
