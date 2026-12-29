"""Unit tests for incomplete observations and marginal uncertainty envelopes.

The tests do not claim physical safety or statistical calibration.
"""
from dataclasses import replace
from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from traversability_core.geometry import Pose2D, RobotGeometry
from traversability_core.screening import ScreeningConfig
from traversability_core.terrain import TerrainConfig, TerrainField, Depression
from traversability_core.uncertainty import (
    EnvelopeConfig, HeightEstimate, Interval, ObservedGrid,
    SyntheticObservationConfig, make_synthetic_observations,
    screen_uncertain_pose,
)


class EstimatedFunction:
    def __init__(self, fn):
        self.fn = fn

    def height_at(self, x, y):
        return self.fn(x, y)


class UncertaintyTests(unittest.TestCase):
    def setUp(self):
        self.geom = RobotGeometry(.22, .19, .09)
        self.pose = Pose2D(0, 0, 0)
        self.rigid = ScreeningConfig(mode="rigid")

    def constant(self, mean=0., sigma=0.):
        return EstimatedFunction(lambda x, y: HeightEstimate(mean, sigma))

    def test_flat_zero_uncertainty_safe_only_as_geometric_screen(self):
        r = screen_uncertain_pose(self.constant(), self.geom, self.pose)
        self.assertEqual(r.status, "safe")
        self.assertFalse(r.has_missing_observations)
        self.assertEqual(r.definite_hazards, ())
        self.assertEqual(r.possible_hazards, ())
        self.assertEqual(r.support_mismatch_bounds_m, (0, 0))
        self.assertAlmostEqual(r.minimum_clearance_bounds_m[0], .16)
        self.assertAlmostEqual(r.minimum_clearance_bounds_m[1], .16)

    def test_uncertainty_adds_caution_without_changing_means(self):
        r = screen_uncertain_pose(self.constant(sigma=.015), self.geom, self.pose)
        self.assertEqual(r.status, "caution")
        self.assertIn("four_point_height_mismatch", r.possible_hazards)
        self.assertNotIn("four_point_height_mismatch", r.definite_hazards)
        self.assertGreater(r.support_mismatch_bounds_m[1], .005)
        nominal = screen_uncertain_pose(
            self.constant(sigma=.015), self.geom, self.pose,
            envelope=EnvelopeConfig(k_sigma=0),
        )
        self.assertEqual(nominal.status, "safe")

    def test_definite_non_coplanarity_with_noise(self):
        # Residual of z=0.4xy at four wheel centers is ~0.01672 m.
        surface = EstimatedFunction(
            lambda x, y: HeightEstimate(.4*x*y, .001)
        )
        result = screen_uncertain_pose(surface, self.geom, self.pose)
        self.assertEqual(result.status, "unsafe")
        self.assertIn("four_point_height_mismatch", result.definite_hazards)
        self.assertGreater(result.support_mismatch_bounds_m[0], .005)

    def test_suspended_is_only_more_tolerant_not_physically_validated(self):
        surface = EstimatedFunction(
            lambda x, y: HeightEstimate(.4*x*y, 0)
        )
        rigid = screen_uncertain_pose(surface, self.geom, self.pose, self.rigid)
        suspend = screen_uncertain_pose(
            surface, self.geom, self.pose,
            replace(self.rigid, mode="suspended"),
        )
        self.assertEqual(rigid.status, "unsafe")
        self.assertEqual(suspend.status, "safe")
        self.assertAlmostEqual(
            rigid.support_mismatch_bounds_m[1],
            suspend.support_mismatch_bounds_m[1],
        )

    def test_definite_slope(self):
        s = EstimatedFunction(lambda x, y: HeightEstimate(.75*x, .0001))
        r = screen_uncertain_pose(s, self.geom, self.pose)
        self.assertEqual(r.status, "unsafe")
        self.assertIn("slope_exceeded", r.definite_hazards)
        self.assertGreater(r.slope_bounds_deg[0], self.rigid.max_slope_deg)

    def test_definite_belly_hazard(self):
        s = EstimatedFunction(lambda x, y: HeightEstimate(
            .19 if abs(x) < .04 and abs(y) < .04 else 0, 0
        ))
        r = screen_uncertain_pose(s, self.geom, self.pose)
        self.assertEqual(r.status, "unsafe")
        self.assertIn("low_belly_clearance", r.definite_hazards)
        self.assertLess(r.minimum_clearance_bounds_m[1], .025)

    def test_possible_belly_hazard_from_uncertainty(self):
        s = EstimatedFunction(lambda x, y: HeightEstimate(
            .13 if abs(x) < .04 and abs(y) < .04 else 0, .01
        ))
        r = screen_uncertain_pose(s, self.geom, self.pose)
        self.assertEqual(r.status, "caution")
        self.assertIn("low_belly_clearance", r.possible_hazards)

    def test_missing_wheel_returns_unknown(self):
        s = EstimatedFunction(lambda x, y: (
            None if x > .2 and y > .18 else HeightEstimate(0, 0)
        ))
        r = screen_uncertain_pose(s, self.geom, self.pose)
        self.assertEqual(r.status, "unknown")
        self.assertEqual(r.missing_wheels, 1)
        self.assertIsNone(r.support_mismatch_bounds_m)
        self.assertIsNone(r.minimum_clearance_bounds_m)

    def test_missing_chassis_sample_unknown(self):
        s = EstimatedFunction(lambda x, y: (
            None if abs(x) < .04 and abs(y) < .04
            else HeightEstimate(0, 0)
        ))
        r = screen_uncertain_pose(s, self.geom, self.pose)
        self.assertEqual(r.status, "unknown")
        self.assertEqual(r.missing_wheels, 0)
        self.assertGreater(r.missing_chassis_samples, 0)
        self.assertTrue(r.has_missing_observations)

    def test_definite_hazard_dominates_missing_footprint(self):
        def sample(x, y):
            if abs(x) < .04 and abs(y) < .04:
                return None
            return HeightEstimate(.75*x, 0)
        r = screen_uncertain_pose(EstimatedFunction(sample), self.geom, self.pose)
        self.assertEqual(r.status, "unsafe")
        self.assertGreater(r.missing_chassis_samples, 0)
        self.assertIn("slope_exceeded", r.definite_hazards)

    def test_missing_footprint_dominates_possible_only(self):
        def sample(x, y):
            if abs(x) < .04 and abs(y) < .04:
                return None
            return HeightEstimate(0, .015)
        r = screen_uncertain_pose(EstimatedFunction(sample), self.geom, self.pose)
        self.assertEqual(r.status, "unknown")
        self.assertGreater(len(r.possible_hazards), 0)

    def test_estimate_and_config_validation(self):
        for mean, sigma in ((float("nan"), 0), (0, -1), (0, float("inf"))):
            with self.subTest(mean=mean, sigma=sigma), self.assertRaises(ValueError):
                HeightEstimate(mean, sigma)
        with self.assertRaises(ValueError):
            EnvelopeConfig(float("nan"))
        with self.assertRaises(ValueError):
            EnvelopeConfig(-1)
        with self.assertRaises(ValueError):
            Interval(2, 1)
        with self.assertRaises(ValueError):
            ObservedGrid(0, 0, 1, ((HeightEstimate(0,0),),))

    def test_surface_contract_rejects_nan_or_raw_float(self):
        s = EstimatedFunction(lambda x, y: 0.0)
        with self.assertRaises(ValueError):
            screen_uncertain_pose(s, self.geom, self.pose)

    def test_interval_abs_when_crossing_zero(self):
        self.assertEqual(Interval(-2, 3).nearest_abs, 0.)
        self.assertEqual(Interval(-2, 3).farthest_abs, 3)
        self.assertEqual(Interval(2, 3).nearest_abs, 2)
        self.assertEqual(Interval(-3, -2).nearest_abs, 2)

    def test_observed_grid_mean_and_conservative_sigma(self):
        g = ObservedGrid(
            0, 1, 1,
            ((HeightEstimate(0,.1), HeightEstimate(2,.2)),
             (HeightEstimate(2,.3), HeightEstimate(4,.4))),
        )
        value = g.height_at(.5, .5)
        self.assertAlmostEqual(value.mean_m, 2.0)
        self.assertAlmostEqual(value.sigma_m, .25)
        self.assertEqual(g.total_cells, 4)
        self.assertEqual(g.observed_cells, 4)
        self.assertIsNone(g.height_at(-.1, .5))
        self.assertIsNone(g.height_at(2, .5))

    def test_grid_keeps_missing_and_boundary_zero_weight(self):
        g = ObservedGrid(
            0, 1, 1,
            ((HeightEstimate(7,.02), None),
             (None, None)),
        )
        self.assertEqual(g.height_at(0, 1), HeightEstimate(7,.02))
        self.assertIsNone(g.height_at(.5, .5))
        self.assertEqual(g.observed_cells, 1)
        with self.assertRaises(ValueError):
            g.height_at(float("inf"), 1)

    def test_grid_constructor_rejects_bad_measurements(self):
        with self.assertRaises(ValueError):
            ObservedGrid(0, 1, 0, ((HeightEstimate(0,0),)*2,)*2)
        with self.assertRaises(ValueError):
            ObservedGrid(0, 1, 1, ((HeightEstimate(0,0), 0), (None, None)))
        with self.assertRaises(ValueError):
            ObservedGrid(0, 1, 1, ((None, None), (None,)))

    def test_sensor_configuration_validation(self):
        cases = (
            {"range_m": 0}, {"fov_deg": 361}, {"fov_deg": 0},
            {"noise_sigma_m": -1}, {"dropout_probability": -0.1},
            {"dropout_probability": 1.1}, {"seed": 1.5},
            {"heading_deg": float("nan")},
        )
        for kwargs in cases:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                SyntheticObservationConfig(**kwargs)

    def test_fov_range_and_dropout_masks(self):
        field = TerrainField(TerrainConfig(size_m=8, cells=16, count=0), ())
        base = SyntheticObservationConfig(range_m=2, fov_deg=90,
                                          noise_sigma_m=0,
                                          dropout_probability=0, seed=1)
        grid = make_synthetic_observations(field, base)
        self.assertIsNotNone(grid.height_at(0, 0))
        self.assertIsNotNone(grid.height_at(1, 0))
        self.assertIsNone(grid.height_at(-1, 0))
        self.assertIsNone(grid.height_at(0, 3))
        self.assertGreater(grid.observed_cells, 0)
        full_drop = make_synthetic_observations(
            field, replace(base, fov_deg=360, dropout_probability=1)
        )
        self.assertEqual(full_drop.observed_cells, 0)
        self.assertIsNone(full_drop.height_at(0, 0))

    def test_synthetic_measurements_reproducible_and_seed_sensitive(self):
        field = TerrainField(TerrainConfig(size_m=8, cells=16, count=0), (
            Depression(0, 0, 1, 1, .2),
        ))
        cfg = SyntheticObservationConfig(range_m=10, fov_deg=360,
                                          dropout_probability=.1, seed=42)
        a = make_synthetic_observations(field, cfg)
        b = make_synthetic_observations(field, cfg)
        c = make_synthetic_observations(field, replace(cfg, seed=43))
        self.assertEqual(a, b)
        self.assertNotEqual(a, c)
        self.assertEqual(a.total_cells, 17*17)
        self.assertGreater(a.observed_cells, 0)

    def test_full_coverage_no_noise_matches_flat_oracle(self):
        field = TerrainField(TerrainConfig(size_m=8, cells=32, count=0), ())
        grid = make_synthetic_observations(
            field, SyntheticObservationConfig(
                range_m=10, fov_deg=360, dropout_probability=0,
                noise_sigma_m=0
            ),
        )
        self.assertEqual(grid.observed_cells, grid.total_cells)
        r = screen_uncertain_pose(grid, self.geom, self.pose)
        self.assertEqual(r.status, "safe")
        self.assertEqual(r.support_mismatch_bounds_m, (0, 0))

    def test_missing_observation_causes_unknown_under_sensor_coverage(self):
        field = TerrainField(TerrainConfig(size_m=8, cells=32, count=0), ())
        grid = make_synthetic_observations(
            field, SyntheticObservationConfig(
                range_m=4, fov_deg=90, noise_sigma_m=0,
                dropout_probability=0
            ),
        )
        r = screen_uncertain_pose(grid, self.geom, self.pose)
        self.assertEqual(r.status, "unknown")
        self.assertGreater(r.missing_wheels, 0)


if __name__ == "__main__":
    unittest.main()
