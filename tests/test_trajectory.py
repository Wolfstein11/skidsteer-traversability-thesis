"""Discrete route evaluation tests (no ROS, Nav2 or Gazebo physics)."""
from dataclasses import replace
from math import atan2, cos, degrees, hypot, isclose, pi, radians, sin
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from traversability_core.geometry import Pose2D, RobotGeometry
from traversability_core.screening import ScreeningConfig
from traversability_core.trajectory import (
    SamplingConfig, WaypointPath, compare_routes, sample_waypoint_path,
    screen_route,
)
from traversability_core.uncertainty import (
    EnvelopeConfig, HeightEstimate,
)


class FunctionSurface:
    def __init__(self, fn):
        self.fn = fn

    def height_at(self, x, y):
        return self.fn(x, y)


class RouteTests(unittest.TestCase):
    def setUp(self):
        self.geom = RobotGeometry(a=.22, b=.19, r=.09)
        self.flat = FunctionSurface(lambda x, y: HeightEstimate(0., 0.))
        self.path = WaypointPath(
            "straight", (Pose2D(-.6, 0, 0), Pose2D(.6, 0, 0))
        )

    def test_flat_route_stays_screened_safe(self):
        out = screen_route(self.flat, self.geom, self.path)
        self.assertEqual(out.status, "safe")
        self.assertAlmostEqual(out.distance_m, 1.2)
        self.assertEqual(out.heading_change_deg, 0)
        self.assertGreater(out.sample_count, 3)
        self.assertEqual(out.status_counts["safe"], out.sample_count)
        self.assertIsNone(out.first_non_safe_sample)
        self.assertIsNone(out.first_unsafe_sample)
        self.assertEqual(out.confirmed_hazards, ())
        self.assertEqual(out.missing_wheel_queries, 0)
        self.assertAlmostEqual(out.min_clearance_bounds_m[0], .16)

    def test_all_route_waypoints_included_without_duplicate_junctions(self):
        route = WaypointPath("L", (
            Pose2D(0, 0, 0), Pose2D(.3, 0, 0), Pose2D(.3, .4, pi / 2)
        ))
        values = sample_waypoint_path(route)
        self.assertEqual(values[0].segment_index, 0)
        self.assertAlmostEqual(values[0].distance_along_m, 0.)
        self.assertEqual(
            sum(isclose(item.pose.x, .3, abs_tol=1e-10)
                and isclose(item.pose.y, 0., abs_tol=1e-10)
                for item in values),
            1,
        )
        self.assertAlmostEqual(values[-1].pose.x, .3)
        self.assertAlmostEqual(values[-1].pose.y, .4)
        self.assertAlmostEqual(values[-1].distance_along_m, .7)
        self.assertEqual(values[-1].segment_index, 1)
        self.assertEqual(values[-1].segment_fraction, 1.)

    def test_translation_spacing_bound(self):
        sampling = SamplingConfig(
            max_translation_step_m=.12, max_heading_step_deg=45,
            max_corner_motion_m=.12,
        )
        points = sample_waypoint_path(self.path, sampling=sampling)
        self.assertEqual(len(points), 11)
        for a, b in zip(points, points[1:]):
            self.assertLessEqual(
                hypot(a.pose.x - b.pose.x, a.pose.y - b.pose.y),
                .12 + 1e-10,
            )

    def test_heading_wrap_takes_shortest_arc(self):
        route = WaypointPath("wrap", (
            Pose2D(0, 0, radians(179)),
            Pose2D(0, 0, radians(-179)),
        ))
        poses = sample_waypoint_path(route)
        self.assertEqual(len(poses), 2)
        out = screen_route(self.flat, self.geom, route)
        self.assertAlmostEqual(out.heading_change_deg, 2., places=7)
        self.assertAlmostEqual(
            degrees(atan2(sin(poses[-1].pose.theta),
                          cos(poses[-1].pose.theta))),
            -179, places=7,
        )

    def test_in_place_rotation_respects_swept_corner_bound(self):
        route = WaypointPath("turn", (
            Pose2D(0, 0, 0), Pose2D(0, 0, pi),
        ))
        cfg = SamplingConfig(
            max_translation_step_m=1,
            max_heading_step_deg=180,
            max_corner_motion_m=.04,
        )
        poses = sample_waypoint_path(route, sampling=cfg)
        self.assertGreater(len(poses), 20)
        radius = hypot(.56/2, .34/2)
        for a, b in zip(poses, poses[1:]):
            da = atan2(
                sin(b.pose.theta - a.pose.theta),
                cos(b.pose.theta - a.pose.theta),
            )
            self.assertLessEqual(radius * abs(da), .04 + 1e-10)
        out = screen_route(self.flat, self.geom, route, sampling=cfg)
        self.assertEqual(out.status, "safe")
        self.assertEqual(out.distance_m, 0.)
        self.assertAlmostEqual(out.heading_change_deg, 180)

    def test_distance_and_angle_bounds_on_combined_motion(self):
        route = WaypointPath("curve", (
            Pose2D(0, 0, 0), Pose2D(.2, .3, pi/2)
        ))
        cfg = SamplingConfig(
            max_translation_step_m=.1,
            max_heading_step_deg=10,
            max_corner_motion_m=.09,
        )
        poses = sample_waypoint_path(route, sampling=cfg)
        radius = hypot(.56/2, .34/2)
        for a, b in zip(poses, poses[1:]):
            translation = hypot(
                b.pose.x - a.pose.x, b.pose.y - a.pose.y
            )
            angle = abs(atan2(
                sin(b.pose.theta - a.pose.theta),
                cos(b.pose.theta - a.pose.theta),
            ))
            self.assertLessEqual(translation, .1 + 1e-10)
            self.assertLessEqual(degrees(angle), 10 + 1e-10)
            self.assertLessEqual(translation + radius * angle, .09 + 1e-10)

    def test_sample_budget_is_enforced_before_allocation(self):
        with self.assertRaisesRegex(ValueError, "sample budget|max_samples"):
            sample_waypoint_path(
                WaypointPath("long", (Pose2D(0, 0, 0), Pose2D(10000, 0, 0))),
                sampling=SamplingConfig(max_samples=10),
            )
        with self.assertRaises(ValueError):
            sample_waypoint_path(
                WaypointPath("not enough", (
                    Pose2D(0, 0, 0), Pose2D(1, 0, 0))),
                sampling=SamplingConfig(max_samples=2),
            )

    def test_invalid_routes_and_sampling_configs(self):
        for name, wp in (
            ("", (Pose2D(0,0,0), Pose2D(1,0,0))),
            ("empty", ()),
            ("single", (Pose2D(0,0,0),)),
            ("bad", (Pose2D(float("nan"),0,0), Pose2D(1,0,0))),
        ):
            with self.subTest(name=name), self.assertRaises(ValueError):
                WaypointPath(name, wp)
        for options in (
            {"max_translation_step_m": 0},
            {"max_heading_step_deg": 181},
            {"max_corner_motion_m": float("nan")},
            {"max_samples": 1},
            {"max_samples": 2.5},
        ):
            with self.subTest(options=options), self.assertRaises(ValueError):
                SamplingConfig(**options)

    def test_missing_measurement_makes_route_unknown(self):
        def unknown(x, y):
            if .1 < x < .45:
                return None
            return HeightEstimate(0, 0)
        result = screen_route(
            FunctionSurface(unknown), self.geom, self.path
        )
        self.assertEqual(result.status, "unknown")
        self.assertGreater(result.status_counts["unknown"], 0)
        self.assertGreater(result.missing_wheel_queries
                           + result.missing_chassis_queries, 0)
        self.assertIsNotNone(result.first_non_safe_sample)
        self.assertIsNone(result.first_unsafe_sample)

    def test_definite_hazard_overrides_unknown_on_other_segments(self):
        def measured(x, y):
            if -.4 < x < -.15:
                return None
            if .2 < x < .5:
                return HeightEstimate(.9*x, 0)
            return HeightEstimate(0, 0)
        out = screen_route(
            FunctionSurface(measured), self.geom, self.path
        )
        self.assertEqual(out.status, "unsafe")
        self.assertGreater(out.status_counts["unsafe"], 0)
        self.assertGreater(out.status_counts["unknown"], 0)
        self.assertIsNotNone(out.first_unsafe_sample)
        self.assertIsNotNone(out.first_non_safe_sample)

    def test_caution_aggregates_without_missing_measurements(self):
        out = screen_route(
            FunctionSurface(lambda x,y: HeightEstimate(0,.012)),
            self.geom, self.path,
        )
        self.assertEqual(out.status, "caution")
        self.assertEqual(out.status_counts["caution"], out.sample_count)
        self.assertIn("four_point_height_mismatch", out.possible_hazards)

    def test_unobserved_overrides_caution_without_definite_hazard(self):
        def partial(x, y):
            if .2 < x < .4:
                return None
            return HeightEstimate(0, .015)
        out = screen_route(FunctionSurface(partial),
                           self.geom, self.path)
        self.assertEqual(out.status, "unknown")
        self.assertGreater(out.status_counts["caution"], 0)
        self.assertGreater(out.status_counts["unknown"], 0)

    def test_known_midway_hazard_detected_after_sampling(self):
        def dip(x, y):
            return HeightEstimate(
                -.13 if .0 < x < .25 and y > .13 else 0,
                0,
            )
        result = screen_route(FunctionSurface(dip),
                              self.geom, self.path)
        self.assertEqual(result.status, "unsafe")
        self.assertIn("four_point_height_mismatch",
                      result.confirmed_hazards)

    def test_compare_same_surface_no_ranking_or_privileged_truth(self):
        routes = (
            WaypointPath("straight", (
                Pose2D(-1, 0, 0), Pose2D(1, 0, 0))),
            WaypointPath("offset", (
                Pose2D(-1, 1, 0), Pose2D(1, 1, 0))),
        )
        def valley(x, y):
            return HeightEstimate(
                -.12 if .0 < x < .3 and abs(y) < .3 else 0,
                0,
            )
        reports = compare_routes(FunctionSurface(valley),
                                 self.geom, routes)
        self.assertEqual([r.name for r in reports],
                         ["straight", "offset"])
        self.assertEqual(reports[0].status, "unsafe")
        self.assertEqual(reports[1].status, "safe")
        self.assertEqual(reports[0].distance_m,
                         reports[1].distance_m)
        with self.assertRaises(ValueError):
            compare_routes(self.flat, self.geom, ())
        with self.assertRaises(ValueError):
            compare_routes(self.flat, self.geom,
                           (routes[0], routes[0]))

    def test_route_mode_propagates_but_is_not_suspension_dynamics(self):
        def warped(x,y):
            return HeightEstimate(.4*x*y, 0)
        rigid = screen_route(FunctionSurface(warped), self.geom, self.path)
        spring = screen_route(
            FunctionSurface(warped), self.geom, self.path,
            screening=ScreeningConfig(mode="suspended"),
        )
        self.assertEqual(rigid.mode, "rigid")
        self.assertEqual(spring.mode, "suspended")
        self.assertEqual(rigid.status, "unsafe")
        self.assertEqual(spring.status, "safe")

    def test_clearance_minimum_is_across_all_route_samples(self):
        def bump(x, y):
            return HeightEstimate(
                .19 if .25 < x < .38 and abs(y) < .05 else 0,
                0,
            )
        r = screen_route(FunctionSurface(bump), self.geom, self.path)
        self.assertEqual(r.status, "unsafe")
        self.assertLess(r.min_clearance_bounds_m[0], 0)
        vals = [s.assessment.minimum_clearance_bounds_m for s in r.samples
                if s.assessment.minimum_clearance_bounds_m is not None]
        self.assertAlmostEqual(r.min_clearance_bounds_m[0],
                               min(v[0] for v in vals))
        self.assertAlmostEqual(r.min_clearance_bounds_m[1],
                               min(v[1] for v in vals))

    def test_same_path_inputs_produce_same_report(self):
        a = screen_route(self.flat, self.geom, self.path)
        b = screen_route(self.flat, self.geom, self.path)
        self.assertEqual(a, b)


if __name__ == "__main__":
    unittest.main()
