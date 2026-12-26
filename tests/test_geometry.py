import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from traversability_core.geometry import RobotGeometry, Pose2D, wheel_centers_world

class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.robot = RobotGeometry(a=0.2, b=0.15, r=0.05)

    def test_nominal_centers(self):
        self.assertEqual(wheel_centers_world(self.robot, Pose2D(0, 0, 0)),
                         ((0.2, 0.15), (0.2, -0.15), (-0.2, 0.15), (-0.2, -0.15)))

    def test_rotation_translation(self):
        actual = wheel_centers_world(self.robot, Pose2D(1, 2, math.pi/2))[0]
        self.assertAlmostEqual(actual[0], 1 - 0.15)
        self.assertAlmostEqual(actual[1], 2 + 0.2)

    def test_degenerate_geometries(self):
        with self.assertRaises(ValueError):
            RobotGeometry(a=0, b=0.15, r=0.05)

    def test_invalid_pose(self):
        with self.assertRaises(ValueError):
            wheel_centers_world(self.robot, Pose2D(float('nan'), 0, 0))

if __name__ == "__main__":
    unittest.main()
