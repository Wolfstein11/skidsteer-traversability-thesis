"""Tests for the conservative geometric screening reference (no ROS 2)."""
from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from traversability_core.geometry import Pose2D, RobotGeometry
from traversability_core.screening import (
    ElevationGrid,
    GroundTruthSurface,
    ScreeningConfig,
    screen_pose,
    sweep_headings,
)
from traversability_core.terrain import Depression, TerrainConfig, TerrainField


class FunctionSurface:
    def __init__(self, fn):
        self.fn = fn

    def height_at(self, x, y):
        return self.fn(x, y)


class ScreeningTests(unittest.TestCase):
    def setUp(self):
        self.geom = RobotGeometry(a=0.22, b=0.19, r=0.09)
        self.pose = Pose2D(0, 0, 0)
        self.config = ScreeningConfig()

    def test_flat_terrain_is_geometrically_safe(self):
        result = screen_pose(FunctionSurface(lambda x, y: 0.0),
                             self.geom, self.pose)
        self.assertEqual(result.status, "safe")
        self.assertEqual(result.reasons, ())
        self.assertAlmostEqual(result.max_support_mismatch_m, 0)
        self.assertAlmostEqual(result.pitch_deg, 0)
        self.assertAlmostEqual(result.roll_deg, 0)
        self.assertAlmostEqual(result.min_belly_clearance_m, 0.16)
        self.assertEqual(result.unknown_floor_samples, 0)

    def test_plane_slope_is_reconstructed_and_screened(self):
        surface = FunctionSurface(lambda x, y: 0.6 * x)
        result = screen_pose(surface, self.geom, self.pose)
        self.assertEqual(result.status, "unsafe")
        self.assertIn("slope_exceeded", result.reasons)
        self.assertAlmostEqual(result.pitch_deg, math.degrees(math.atan(.6)))
        self.assertAlmostEqual(result.roll_deg, 0, places=7)
        self.assertAlmostEqual(result.max_support_mismatch_m, 0, places=7)
        self.assertAlmostEqual(result.min_belly_clearance_m, .16, places=7)

    def test_non_coplanar_four_wheel_supports(self):
        # Anticlastic ground: FL/RR elevated, FR/RL depressed.
        surface = FunctionSurface(lambda x, y: 0.4 * x * y)
        rigid = screen_pose(surface, self.geom, self.pose)
        suspended = screen_pose(surface, self.geom, self.pose,
                                replace(self.config, mode="suspended"))
        expected = 0.4 * self.geom.a * self.geom.b
        self.assertAlmostEqual(rigid.max_support_mismatch_m, expected)
        self.assertEqual(rigid.status, "unsafe")
        self.assertIn("four_point_height_mismatch", rigid.reasons)
        self.assertEqual(suspended.status, "safe")
        self.assertAlmostEqual(suspended.max_support_mismatch_m, expected)
        self.assertLess(expected, self.config.suspension_travel_m)

    def test_raised_ground_inside_footprint_reduces_clearance(self):
        def narrow_bump(x, y):
            return 0.19 if abs(x) < 0.06 and abs(y) < 0.06 else 0.0
        result = screen_pose(FunctionSurface(narrow_bump),
                             self.geom, self.pose)
        self.assertEqual(result.status, "unsafe")
        self.assertIn("low_belly_clearance", result.reasons)
        self.assertLess(result.min_belly_clearance_m, 0)

    def test_negative_depression_at_wheel_is_detected(self):
        def wheel_pothole(x, y):
            return -0.12 if x > 0.2 and y > 0.18 else 0.0
        result = screen_pose(FunctionSurface(wheel_pothole),
                             self.geom, self.pose)
        self.assertEqual(result.status, "unsafe")
        self.assertAlmostEqual(result.max_support_mismatch_m, 0.03)
        self.assertEqual(result.wheel_heights_m, (-0.12, 0, 0, 0))
        self.assertIn("four_point_height_mismatch", result.reasons)

    def test_unknown_wheel_is_not_marked_safe(self):
        surface = FunctionSurface(
            lambda x, y: None if x > 0.2 and y > 0.18 else 0.0
        )
        result = screen_pose(surface, self.geom, self.pose)
        self.assertEqual(result.status, "unknown")
        self.assertEqual(result.reasons, ("unknown_wheel_elevation",))
        self.assertIsNone(result.max_support_mismatch_m)
        self.assertIsNone(result.min_belly_clearance_m)

    def test_unknown_belly_footprint_is_not_marked_safe(self):
        surface = FunctionSurface(
            lambda x, y: None if abs(x) < .05 and abs(y) < .05 else 0.0
        )
        result = screen_pose(surface, self.geom, self.pose)
        self.assertEqual(result.status, "unknown")
        self.assertEqual(result.reasons, ("unknown_chassis_footprint",))
        self.assertGreater(result.unknown_floor_samples, 0)

    def test_known_hazard_outweighs_other_unknown_regions(self):
        def mixed(x, y):
            if abs(x) < .03 and abs(y) < .03:
                return None
            return 0.9 * x
        result = screen_pose(FunctionSurface(mixed), self.geom, self.pose)
        self.assertEqual(result.status, "unsafe")
        self.assertIn("slope_exceeded", result.reasons)
        self.assertIn("unknown_chassis_footprint", result.reasons)

    def test_ground_truth_surface_outside_is_unknown(self):
        field = TerrainField(TerrainConfig(size_m=8, cells=32, count=0), ())
        surface = GroundTruthSurface(field)
        self.assertEqual(surface.height_at(0, 0), 0.0)
        self.assertIsNone(surface.height_at(4.01, 0))
        result = screen_pose(surface, self.geom, Pose2D(3.8, 0, 0))
        self.assertEqual(result.status, "unknown")

    def test_ground_truth_depression_depth(self):
        field = TerrainField(
            TerrainConfig(size_m=8, cells=32, count=0),
            (Depression(0, 0, .5, .6, .3),),
        )
        surface = GroundTruthSurface(field)
        self.assertAlmostEqual(surface.height_at(0, 0), -.3)
        self.assertEqual(surface.height_at(2, 2), 0)
        result = screen_pose(surface, self.geom, self.pose)
        self.assertIn(result.status, ("safe", "unsafe"))
        self.assertNotIn("unknown_chassis_footprint", result.reasons)

    def test_orientation_changes_four_point_compatibility(self):
        # A narrow elliptical trench intersects different wheel pairs
        # at different orientations. This is a screening test, not collision.
        def trench(x, y):
            return -.15 if (x / .4)**2 + (y / .10)**2 < 1 else 0.0
        result = sweep_headings(FunctionSurface(trench), self.geom, 0, 0,
                                (0, 45, 90), self.config)
        self.assertEqual(result[0].status, "safe")
        self.assertEqual(result[1].status, "unsafe")
        self.assertIn("four_point_height_mismatch", result[1].reasons)
        self.assertEqual(result[2].pose.theta, math.pi / 2)
        self.assertAlmostEqual(result[0].max_support_mismatch_m, 0)
        self.assertGreater(result[1].max_support_mismatch_m, .07)

    def test_grid_interpolation_and_unknown(self):
        grid = ElevationGrid(
            x_min_m=0.0, y_max_m=2.0, resolution_m=1.0,
            rows=((0., 1., 2.), (1., None, 3.), (2., 3., 4.)),
        )
        self.assertEqual(grid.height_at(0, 2), 0)
        self.assertEqual(grid.height_at(2, 0), 4)
        self.assertIsNone(grid.height_at(.5, 1.5))
        self.assertIsNone(grid.height_at(-.1, 1))
        self.assertIsNone(grid.height_at(3, 1))
        self.assertEqual(grid.height_at(0, 1), 1.0)
        uniform = ElevationGrid(
            0., 1., 1., ((0., 1.), (1., 2.))
        )
        self.assertAlmostEqual(uniform.height_at(.25, .75), .5)

    def test_grid_validation(self):
        with self.assertRaises(ValueError):
            ElevationGrid(0, 1, 0, ((0, 0), (0, 0)))
        with self.assertRaises(ValueError):
            ElevationGrid(0, 1, 1, ((0, 0), (0,)))
        with self.assertRaises(ValueError):
            ElevationGrid(0, 1, 1, ((0, float("nan")), (0, 1)))

    def test_screening_config_validation(self):
        for bad in (
            {"mode": "magic"},
            {"min_clearance_m": -1},
            {"max_slope_deg": 90},
            {"sample_step_m": 0},
            {"rigid_contact_tolerance_m": -0.1},
            {"suspension_travel_m": -0.1},
            {"chassis_width_m": float("inf")},
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                ScreeningConfig(**bad)

    def test_invalid_surface_height_and_pose(self):
        with self.assertRaises(ValueError):
            screen_pose(FunctionSurface(lambda x, y: float("nan")),
                        self.geom, self.pose)
        with self.assertRaises(ValueError):
            screen_pose(FunctionSurface(lambda x, y: 0), self.geom,
                        Pose2D(float("inf"), 0, 0))
        with self.assertRaises(ValueError):
            sweep_headings(FunctionSurface(lambda x, y: 0),
                           self.geom, 0, 0, (float("nan"),))

    def test_finer_sampling_does_not_reduce_detected_hazard(self):
        # The central bump may be missed by a coarse sample: sparse
        # screening cannot guarantee safety between sampled points.
        surface = FunctionSurface(
            lambda x, y: 0.20 if abs(x) < .025 and abs(y) < .025 else 0
        )
        coarse = screen_pose(surface, self.geom, self.pose,
                             replace(self.config, sample_step_m=.17))
        fine = screen_pose(surface, self.geom, self.pose,
                           replace(self.config, sample_step_m=.02))
        self.assertGreaterEqual(coarse.min_belly_clearance_m,
                                fine.min_belly_clearance_m)
        self.assertEqual(fine.status, "unsafe")


if __name__ == "__main__":
    unittest.main()
