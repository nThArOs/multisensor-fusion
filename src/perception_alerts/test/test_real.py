"""Entrées d'un drone réel : profil, télémètre, calibration obligatoire, distorsion."""
import math
import pathlib
import unittest

import cv2
import numpy as np
from helpers import TARGETS

from perception_alerts import geometry
from perception_alerts.dedup import Deduplicator
from perception_alerts.detector import Detection
from perception_alerts.drone_profile import load_profile, override_topics, parse_profile
from perception_alerts.pipeline import Pipeline, image_to_bgr

CONFIG = pathlib.Path(__file__).parents[1] / "config"
IMAGE = np.zeros((720, 1280, 3), np.uint8)
DOWN = geometry.pitch_yaw_quat(math.pi / 2, 0.0)  # porteur piqué : caméra à la verticale
LEVEL = geometry.pitch_yaw_quat(0.0, 0.0)
CAMERA = {"topic": "/c", "mount": {"rpy": [0.0, math.pi / 2, 0.0]}}
BASE = {"camera": CAMERA, "pose": {"topic": "/p"}}
RANGE = {**BASE, "rangefinder": {"topic": "/r"}}
INFO = {**BASE, "camera_info": {"topic": "/i", "required": True}}
K = (900.0, 900.0, 640.0, 360.0)
HEIGHT = 0.7  # center_height_m de la cible


def car(u, v):
    return [Detection("car", 0.8, (u - 20.0, v - 20.0, u + 20.0, v + 20.0))]


def pipeline(profile):
    return Pipeline(parse_profile(profile), TARGETS, Deduplicator(TARGETS))


def fly(p, detections, quaternion=LEVEL, altitude=18.0, ranging=None, start=0.0):
    """Cinq images posées ; ranging(p, t) ajoute une mesure avant chacune."""
    raised = []
    for i in range(5):
        t = start + 0.2 * i
        if ranging:
            ranging(p, t)
        p.on_pose(t, (0, 0, altitude), quaternion, t)
        raised += p.on_image(t, IMAGE, detections, t)
    return raised


def measure(value, offset=0.0):
    return lambda p, t: p.on_range(t + offset, value, 0.1, 40.0, t)


class RangefinderTest(unittest.TestCase):
    # Caméra à la verticale, cible 90 px à droite de l'axe : y = -(hauteur sur plan) / 10.
    TARGET = car(730.0, 360.0)

    def locate(self, p, **kwargs):
        p.on_intrinsics(K, 0.0)
        return fly(p, self.TARGET, **kwargs)[0]["position"]

    def test_height_above_ground(self):
        p = pipeline(RANGE)
        # Décollage 10 m plus haut que la zone : la distance au sol est 28 m, pas 18.
        position = self.locate(p, ranging=measure(28.0))
        self.assertAlmostEqual(position[2], -10.0 + HEIGHT)
        self.assertAlmostEqual(position[1], -(28.0 - HEIGHT) / 10)
        self.assertEqual(p.health(0.8)["rangefinder"], "ok")

    def test_tilted_carrier(self):
        p = pipeline(RANGE)
        roll = (math.sin(0.15), 0.0, 0.0, math.cos(0.15))  # 0,3 rad
        for i in range(5):
            p.on_range(0.2 * i, 18.0 / math.cos(0.3), 0.1, 40.0, 0.2 * i)
        p.on_intrinsics(K, 0.0)
        position = fly(p, car(640.0, 360.0), quaternion=roll)
        self.assertAlmostEqual(position[0]["position"][2], HEIGHT)  # distance oblique redressée

    def test_fallback_to_flat_ground(self):
        cases = {"sans mesure": (None, "absent"),
                 "hors portée": (measure(math.inf), "absent"),
                 "autre horloge": (measure(28.0, offset=1000.0), "stale")}
        for name, (ranging, health) in cases.items():
            p = pipeline(RANGE)
            self.assertAlmostEqual(self.locate(p, ranging=ranging)[2], HEIGHT, msg=name)
            self.assertEqual(p.health(0.8)["rangefinder"], health, name)

    def test_silent_rangefinder_goes_stale(self):
        p = pipeline(RANGE)
        self.locate(p, ranging=measure(28.0))
        self.assertEqual(p.health(3.0)["rangefinder"], "stale")
        fly(p, self.TARGET, start=3.0)
        self.assertTrue(p.range_missed)

    def test_not_declared_not_reported(self):
        self.assertNotIn("rangefinder", pipeline(BASE).health(0.0))


class CameraInfoTest(unittest.TestCase):
    def test_required_refuses_to_guess(self):
        p = pipeline(INFO)
        self.assertFalse(p.on_intrinsics((0.0, 0.0, 0.0, 0.0), 0.0))  # pilote non calibré
        self.assertIsNone(fly(p, car(640.0, 360.0))[0]["position"])
        self.assertEqual(p.health(0.8)["camera_info"], "absent")

        p = pipeline(INFO)
        self.assertTrue(p.on_intrinsics(K, 0.0, size=(1280, 720)))
        self.assertIsNotNone(fly(p, car(640.0, 360.0))[0]["position"])

    def test_other_resolution(self):
        p = pipeline(INFO)
        p.on_intrinsics(K, 0.0, size=(640, 480))
        self.assertIsNone(fly(p, car(640.0, 360.0))[0]["position"])
        self.assertEqual(p.health(0.8)["camera_info"], "stale")

    def test_lens_distortion_is_removed(self):
        d = (-0.3, 0.1, 0.001, -0.001, 0.0)
        matrix = np.array([[900.0, 0, 640], [0, 900, 360], [0, 0, 1]])
        ray = np.array([[[0.4, 0.25, 1.0]]])  # à droite et en bas de l'axe optique
        for model, project, coefficients in (
                ("plumb_bob", cv2.projectPoints, d),
                ("equidistant", cv2.fisheye.projectPoints, (-0.05, 0.01, 0.0, 0.0))):
            u, v = project(ray, np.zeros(3), np.zeros(3), matrix,
                           np.array(coefficients))[0].ravel()
            p = pipeline(INFO)
            self.assertTrue(p.on_intrinsics(K, 0.0, coefficients, model, (1280, 720)))
            position = fly(p, car(u, v))[0]["position"]
            height = 18.0 - HEIGHT
            np.testing.assert_allclose(position[:2], (-0.25 * height, -0.4 * height), atol=0.05,
                                       err_msg=model)

    def test_unknown_distortion_model(self):
        p = pipeline(INFO)
        self.assertFalse(p.on_intrinsics(K, 0.0, (0.1, 0.0, 0.0, 0.0), "inconnu"))
        self.assertIsNone(p.intrinsics)


class ProfileAndImageTest(unittest.TestCase):
    def test_real_profile(self):
        profile = load_profile(CONFIG / "drone_real.yaml")
        self.assertEqual((profile.pose_topic, profile.pose_type), ("/drone/odom", "odometry"))
        self.assertTrue(profile.camera_info_required)
        self.assertIsNone(profile.rangefinder_topic)
        changed = override_topics(profile, image="/image_raw", rangefinder="/r", pose="")
        self.assertEqual((changed.image_topic, changed.pose_topic, changed.rangefinder_topic),
                         ("/image_raw", "/drone/odom", "/r"))
        np.testing.assert_allclose(  # montage par défaut : faisceau vers le bas
            geometry.rpy_matrix(*changed.rangefinder_rpy)[:, 0], (0, 0, -1), atol=1e-5)

    def test_disabled_rangefinder_keeps_its_mount(self):
        section = {"enabled": False, "topic": "/r", "timeout_s": 2.0,
                   "mount": {"xyz": [0.1, 0.0, -0.05]}}
        profile = parse_profile({**BASE, "rangefinder": section})
        self.assertIsNone(profile.rangefinder_topic)
        changed = override_topics(profile, rangefinder="/x")
        self.assertEqual((changed.rangefinder_xyz, changed.rangefinder_timeout_s),
                         ((0.1, 0.0, -0.05), 2.0))

    def test_invalid(self):
        for data in ({**BASE, "camera_info": {"topic": "/i", "required": 1}},
                     {**BASE, "rangefinder": {"topic": "/r", "timeout_s": -1}},
                     {**BASE, "rangefinder": {}}):
            with self.assertRaises(ValueError, msg=data):
                parse_profile(data)

    def test_image_encodings(self):
        pixel = bytes([10, 20, 30, 0])  # une ligne d'un pixel et un octet de remplissage
        self.assertEqual(image_to_bgr("rgb8", 1, 1, 4, pixel).tolist(), [[[30, 20, 10]]])
        self.assertEqual(image_to_bgr("bgr8", 1, 1, 4, pixel).tolist(), [[[10, 20, 30]]])
        self.assertIsNone(image_to_bgr("yuyv", 1, 1, 4, pixel))
        self.assertIsNone(image_to_bgr("rgb8", 2, 1, 4, pixel))


if __name__ == "__main__":
    unittest.main()
