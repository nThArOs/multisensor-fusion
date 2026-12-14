import math
import pathlib
import unittest

from perception_alerts.geometry import pitch_yaw_quat, yaw_of
from perception_alerts.pose_noise import PoseNoise, turn
from perception_alerts.worldmap import load_map

CITY = pathlib.Path(__file__).parents[2] / "perception_sim" / "worlds" / "city_world.sdf"


class NoiseTest(unittest.TestCase):
    def test_disabled_noise_is_exact(self):
        noise = PoseNoise(gnss="none", heading_deg=0.0)
        self.assertEqual(noise.at(1.0), (0.0, 0.0, 0.0))

    def test_same_seed_same_errors_and_plausible_spread(self):
        a, b = PoseNoise(seed=4), PoseNoise(seed=4)
        self.assertEqual([a.at(t) for t in range(20)], [b.at(t) for t in range(20)])
        errors = [math.hypot(*PoseNoise(seed=s).at(0.0)[:2]) for s in range(400)]
        self.assertTrue(1.5 < sum(errors) / len(errors) < 2.5)  # Rayleigh, sigma ~1,5 m

    def test_heading_turns_around_world_vertical(self):
        q = turn(0.2, pitch_yaw_quat(0.8, 1.0))
        self.assertAlmostEqual(yaw_of(q), 1.2)
        for got, expected in zip(q, pitch_yaw_quat(0.8, 1.2)):
            self.assertAlmostEqual(got, expected)

    def test_map_reads_city_roads(self):
        shapes = load_map(CITY)
        self.assertIn({"kind": "road", "x": 100.0, "y": 0.0, "w": 320.0, "h": 16.0}, shapes)
        self.assertEqual(shapes[0]["kind"], "walk")


if __name__ == "__main__":
    unittest.main()
