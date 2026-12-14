import pathlib
import unittest

import numpy as np
from helpers import TARGETS

from perception_alerts.contract import alert_payload, parse_alert, parse_status
from perception_alerts.dedup import Deduplicator
from perception_alerts.detector import Detection
from perception_alerts.drone_profile import load_profile, parse_profile
from perception_alerts.geometry import pitch_yaw_quat
from perception_alerts.pipeline import Pipeline

CONFIG = pathlib.Path(__file__).parents[1] / "config"
IMAGE = np.zeros((720, 1280, 3), np.uint8)
CAR = [Detection("car", 0.8, (600.0, 340.0, 680.0, 380.0))]
DOWN = pitch_yaw_quat(0.8, 0.0)
CAMERA = {"camera": {"topic": "/cam/image"}}
WITH_POSE = {**CAMERA, "pose": {"topic": "/drone/pose"}}


def pipeline(profile=WITH_POSE):
    return Pipeline(parse_profile(profile), TARGETS, Deduplicator(TARGETS))


class PipelineTest(unittest.TestCase):
    def fly(self, p, start, count, pose=True):
        """count images à 5 Hz, chacune suivie d'une pose si pose."""
        raised = []
        for i in range(count):
            t = start + 0.2 * i
            raised += p.on_image(t, IMAGE, CAR, t)
            if pose:
                raised += p.on_pose(t + 0.05, (0, 0, 18), DOWN, t)
        return raised

    def test_located_with_pose(self):
        raised = self.fly(pipeline(), 0.0, 5)
        self.assertEqual(len(raised), 1)
        self.assertAlmostEqual(raised[0]["position"][0], 17.3 / np.tan(0.8), places=1)

    def test_without_pose_sensor(self):
        p = pipeline(CAMERA)
        raised = self.fly(p, 0.0, 50, pose=False)
        self.assertEqual([a["position"] for a in raised], [None])
        self.assertEqual(p.health(10.0), {"camera": "ok", "camera_info": "absent",
                                          "pose": "absent"})

    def test_pose_lost_then_stale(self):
        p = pipeline()
        self.assertEqual(self.fly(p, 100.0, 15, pose=False)[0]["position"], None)  # jamais reçue

        p = pipeline()
        self.fly(p, 0.0, 5)
        raised = self.fly(p, 1.0, 40, pose=False)
        self.assertEqual([a["position"] for a in raised], [None])
        self.assertEqual(p.health(9.0)["pose"], "stale")
        status = p.status("drone1", 9.0, False, 2)
        self.assertEqual((status["position"], status["detector"]), (None, "absent"))
        self.assertEqual(parse_status(status)["sensors"]["pose"], "stale")

    def test_images_during_a_jump_are_ignored(self):
        p = pipeline()
        p.on_pose(0.0, (0, 0, 18), DOWN, 0.0)
        p.on_pose(0.1, None, None, 0.1)  # annonce du saut
        for i in range(5):
            self.assertEqual(p.on_image(0.2 + 0.1 * i, IMAGE, CAR, 0.3), [])
            self.assertEqual(p.on_pose(0.25 + 0.1 * i, None, None, 0.3), [])
        self.assertEqual(p.dedup.candidates, [])

    def test_long_jump_does_not_raise_unlocated_alerts(self):
        p = pipeline()
        p.on_pose(0.0, (0, 0, 18), DOWN, 0.0)
        p.on_pose(0.1, None, None, 0.1)  # saut plus long que pose_timeout_s
        for i in range(12):
            t = 0.2 + 0.2 * i
            self.assertEqual(p.on_image(t, IMAGE, CAR, t), [])
        # Le porteur ne revient pas : au-delà de cinq délais, position inconnue.
        raised = [a for i in range(10) for a in p.on_image(6.0 + i, IMAGE, CAR, 6.0 + i)]
        self.assertEqual([a["position"] for a in raised], [None])

    def test_payload_passes_the_platform_checks(self):
        p = pipeline()
        self.fly(p, 0.0, 5)
        record = p.dedup.due(0.0)[0]
        message = parse_alert(alert_payload("drone1", record, 0))
        self.assertEqual(message["position_source"], "pose")
        self.assertEqual(message["frame"][:2], b"\xff\xd8")


class ProfileTest(unittest.TestCase):
    def test_shipped_profiles(self):
        profile = load_profile(CONFIG / "drone.yaml")
        self.assertEqual((profile.image_topic, profile.pose_topic), ("/cam/image", "/drone/pose"))
        inspection = load_profile(CONFIG / "drone_inspection.yaml")
        self.assertEqual((inspection.pose_type, inspection.camera_info_topic),
                         ("odometry", None))

    def test_disabled_and_invalid(self):
        profile = parse_profile({**CAMERA, "pose": {"enabled": False, "topic": "/p"}})
        self.assertIsNone(profile.pose_topic)
        for data in ({}, {"pose": {"topic": "/p"}}, {**CAMERA, "lidar": {}},
                     {"camera": {"topic": "/c", "enabled": False}},
                     {**CAMERA, "pose": {"topic": "/p", "type": "tf"}},
                     {**CAMERA, "pose": {"topic": "/p", "timeout_s": 0}},
                     {"camera": {"topic": "/c", "mount": {"xyz": [1]}}}):
            with self.assertRaises(ValueError, msg=data):
                parse_profile(data)


if __name__ == "__main__":
    unittest.main()
