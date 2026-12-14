import math
import unittest

import numpy as np

from perception_alerts import geometry as g

INTRINSICS = g.intrinsics_from_fov(1280, 720, 1.2)


class GeometryTest(unittest.TestCase):
    def ground(self, u, v, pitch=0.8, yaw=0.0, plane=0.0, max_range=80.0):
        rotation = g.quat_matrix(g.pitch_yaw_quat(pitch, yaw))
        return g.pixel_to_plane(u, v, INTRINSICS, (1.0, 2.0, 18.0), rotation, plane, max_range)

    def test_centre_of_image(self):
        ahead = 18.0 / math.tan(0.8)
        np.testing.assert_allclose(self.ground(640, 360), (1 + ahead, 2, 0), atol=1e-9)
        np.testing.assert_allclose(self.ground(640, 360, yaw=math.pi / 2), (1, 2 + ahead, 0),
                                   atol=1e-9)

    def test_left_and_down_of_image(self):
        centre = self.ground(640, 360)
        self.assertGreater(self.ground(100, 360)[1], centre[1])  # gauche de l'image : +y
        self.assertLess(self.ground(640, 700)[0], centre[0])     # bas de l'image : plus près

    def test_rejections(self):
        self.assertIsNone(self.ground(640, 0, pitch=0.0))     # au-dessus de l'horizon
        self.assertIsNone(self.ground(640, 360, pitch=0.1))   # trop loin
        self.assertIsNone(self.ground(640, 360, plane=30.0))  # plan au-dessus de la caméra

    def test_rpy_matches_quaternion(self):
        np.testing.assert_allclose(g.rpy_matrix(0, 0.3, 1.2),
                                   g.quat_matrix(g.pitch_yaw_quat(0.3, 1.2)), atol=1e-12)

    def test_pose_interpolation(self):
        buffer = g.PoseBuffer()
        self.assertIsNone(buffer.at(1.0))
        buffer.add(1.0, (0, 0, 10), g.pitch_yaw_quat(0, 0))
        buffer.add(1.2, (2, 0, 10), g.pitch_yaw_quat(0, 1.0))
        position, quaternion = buffer.at(1.1)
        np.testing.assert_allclose(position, (1, 0, 10))
        self.assertAlmostEqual(g.yaw_of(quaternion), 0.5)
        np.testing.assert_allclose(buffer.at(1.3)[0], (2, 0, 10))
        self.assertIsNone(buffer.at(5.0))
        buffer.add(0.1, (9, 0, 10), g.pitch_yaw_quat(0, 0))  # horloge relancée
        np.testing.assert_allclose(buffer.at(0.1)[0], (9, 0, 10))

    def test_images_during_a_jump_are_not_located(self):
        buffer = g.PoseBuffer()
        q = g.pitch_yaw_quat(0, 0)
        buffer.add(1.0, (0, 0, 10), q)
        buffer.add(1.1, None, None)  # annonce du saut
        buffer.add(1.6, (6, 0, 10), q)
        np.testing.assert_allclose(buffer.at(1.05)[0], (0, 0, 10))
        for stamp in (1.1, 1.3, 1.59):
            self.assertIsNone(buffer.at(stamp), stamp)
        np.testing.assert_allclose(buffer.at(1.6)[0], (6, 0, 10))
        buffer.add(1.6, None, None)  # annonce au même instant que la dernière pose
        self.assertIsNone(buffer.at(1.6))
        self.assertIsNone(buffer.at(1.7))

    def test_route(self):
        route = [(0, 0), (10, 0), (10, 10)]
        np.testing.assert_allclose(g.route_pose(route, 5), (5, 0, 0))
        np.testing.assert_allclose(g.route_pose(route, 15), (10, 5, math.pi / 2))
        total = 20 + math.hypot(10, 10)
        np.testing.assert_allclose(g.route_pose(route, total + 5), (5, 0, 0), atol=1e-9)


if __name__ == "__main__":
    unittest.main()
