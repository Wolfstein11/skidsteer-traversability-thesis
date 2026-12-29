"""Sample a pose path and aggregate observation-aware geometric screening.

A sampled swept-footprint *approximation*, not continuous collision checking
or a dynamically feasible skid-steering trajectory. The elevation provider
is an observed map; the path evaluator NEVER needs analytic terrain ground
truth, terrain labels, or oracle-derived heights.

Both translation and shortest-arc heading interpolation are bounded, plus
the displacement of the farthest chassis corner between sampled poses.
No finite sampling interval can guarantee obstacle-free motion.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import atan2, ceil, cos, degrees, hypot, isfinite, pi, radians, sin
from typing import Literal

from .geometry import Pose2D, RobotGeometry
from .screening import ScreeningConfig
from .uncertainty import (
    EnvelopeConfig, EstimatedSurface, UncertaintyScreening,
    screen_uncertain_pose,
)

RouteStatus = Literal["safe", "caution", "unknown", "unsafe"]
_STATUSES: tuple[RouteStatus, ...] = ("safe", "caution", "unknown", "unsafe")
_PRIORITY = {status: i for i, status in enumerate(_STATUSES)}


@dataclass(frozen=True)
class WaypointPath:
    name: str
    waypoints: tuple[Pose2D, ...]

    def __post_init__(self) -> None:
        if not self.name or not self.name.strip():
            raise ValueError("Path name cannot be empty")
        if len(self.waypoints) < 2:
            raise ValueError("A path needs at least two poses")
        if any(
            not isinstance(p, Pose2D)
            or not all(isfinite(v) for v in (p.x, p.y, p.theta))
            for p in self.waypoints
        ):
            raise ValueError("Waypoints must be finite Pose2D objects")


@dataclass(frozen=True)
class SamplingConfig:
    max_translation_step_m: float = 0.08
    max_heading_step_deg: float = 8.0
    max_corner_motion_m: float = 0.10
    max_samples: int = 1000

    def __post_init__(self) -> None:
        vals = (self.max_translation_step_m, self.max_heading_step_deg,
                self.max_corner_motion_m)
        if not all(isfinite(x) and x > 0 for x in vals):
            raise ValueError("All sampling limits must be finite and positive")
        if self.max_heading_step_deg > 180:
            raise ValueError("Maximum heading step must be <= 180 degrees")
        if type(self.max_samples) is not int or self.max_samples < 2:
            raise ValueError("max_samples must be an integer >= 2")


@dataclass(frozen=True)
class RouteSample:
    pose: Pose2D
    segment_index: int
    segment_fraction: float
    distance_along_m: float


@dataclass(frozen=True)
class ScreenedSample:
    route_sample: RouteSample
    assessment: UncertaintyScreening


@dataclass(frozen=True)
class RouteScreening:
    name: str
    mode: Literal["rigid", "suspended"]
    status: RouteStatus
    distance_m: float
    heading_change_deg: float
    sample_count: int
    status_counts: dict[str, int]
    first_non_safe_sample: int | None
    first_unsafe_sample: int | None
    confirmed_hazards: tuple[str, ...]
    possible_hazards: tuple[str, ...]
    missing_wheel_queries: int
    missing_chassis_queries: int
    min_clearance_bounds_m: tuple[float, float] | None
    samples: tuple[ScreenedSample, ...]


def _shortest_heading_delta(a: float, b: float) -> float:
    """Signed smallest angular change in radians, robust across +/-pi."""
    # Avoid directly subtracting huge floating point headings.
    delta = atan2(sin(b) * cos(a) - cos(b) * sin(a),
                  cos(b) * cos(a) + sin(b) * sin(a))
    return delta


def sample_waypoint_path(
    path: WaypointPath,
    screening: ScreeningConfig = ScreeningConfig(),
    sampling: SamplingConfig = SamplingConfig(),
) -> tuple[RouteSample, ...]:
    """Interpolate SE(2) waypoints and bound sampled chassis-corner motion.

    Waypoint endpoints are always included; duplicate endpoints are retained.
    This is linear interpolation in x/y plus shortest-angle interpolation,
    which does NOT enforce nonholonomic kinematic feasibility.
    """
    radius = hypot(screening.chassis_length_m / 2,
                   screening.chassis_width_m / 2)
    first = path.waypoints[0]
    result = [RouteSample(
        Pose2D(first.x, first.y, atan2(sin(first.theta), cos(first.theta))),
        0, 0., 0.,
    )]
    distance_so_far = 0.
    for index, (a, b) in enumerate(
        zip(path.waypoints, path.waypoints[1:])
    ):
        length = hypot(b.x - a.x, b.y - a.y)
        angle = _shortest_heading_delta(a.theta, b.theta)
        corner_motion_bound = length + radius * abs(angle)
        if not all(isfinite(v) for v in (length, corner_motion_bound)):
            raise ValueError("Waypoint segment displacement overflowed")
        ratios = (
            length / sampling.max_translation_step_m,
            abs(degrees(angle)) / sampling.max_heading_step_deg,
            corner_motion_bound / sampling.max_corner_motion_m,
        )
        if any(not isfinite(v) or v > sampling.max_samples for v in ratios):
            raise ValueError("Path exceeds the sample budget")
        steps = max(1, *(ceil(ratio) for ratio in ratios))
        if len(result) + steps > sampling.max_samples:
            raise ValueError("Path exceeds max_samples")
        for step in range(1, steps + 1):
            t = step / steps
            theta = a.theta + t * angle
            result.append(RouteSample(
                pose=Pose2D(
                    a.x + (b.x - a.x) * t,
                    a.y + (b.y - a.y) * t,
                    atan2(sin(theta), cos(theta)),
                ),
                segment_index=index,
                segment_fraction=t,
                distance_along_m=distance_so_far + length * t,
            ))
        distance_so_far += length
    return tuple(result)


def screen_route(
    surface: EstimatedSurface,
    geom: RobotGeometry,
    path: WaypointPath,
    screening: ScreeningConfig = ScreeningConfig(),
    envelope: EnvelopeConfig = EnvelopeConfig(),
    sampling: SamplingConfig = SamplingConfig(),
) -> RouteScreening:
    """Apply uncertainty screening at all path samples and summarize hazards.

    Priority unsafe > unknown > caution > safe. A definite hazard anywhere
    makes the *sampled path* unsafe; any missing observation prevents a 'safe'
    aggregate unless a definite hazard has already been found.
    """
    poses = sample_waypoint_path(path, screening, sampling)
    assessments = tuple(
        ScreenedSample(item, screen_uncertain_pose(
            surface, geom, item.pose, screening, envelope,
        ))
        for item in poses
    )
    counts = {status: 0 for status in _STATUSES}
    definite: set[str] = set()
    possible: set[str] = set()
    missing_wheels = 0
    missing_chassis = 0
    lower_min: float | None = None
    upper_min: float | None = None
    first_not_safe = None
    first_unsafe = None

    for index, item in enumerate(assessments):
        r = item.assessment
        counts[r.status] += 1
        definite.update(r.definite_hazards)
        possible.update(r.possible_hazards)
        missing_wheels += r.missing_wheels
        missing_chassis += r.missing_chassis_samples
        if r.status != "safe" and first_not_safe is None:
            first_not_safe = index
        if r.status == "unsafe" and first_unsafe is None:
            first_unsafe = index
        if r.minimum_clearance_bounds_m is not None:
            low, high = r.minimum_clearance_bounds_m
            lower_min = low if lower_min is None else min(low, lower_min)
            upper_min = high if upper_min is None else min(high, upper_min)

    status = max(_STATUSES, key=lambda value: (
        _PRIORITY[value] if counts[value] else -1
    ))
    change_deg = sum(
        abs(degrees(_shortest_heading_delta(a.theta, b.theta)))
        for a, b in zip(path.waypoints, path.waypoints[1:])
    )
    return RouteScreening(
        name=path.name, mode=screening.mode, status=status,
        distance_m=poses[-1].distance_along_m,
        heading_change_deg=change_deg,
        sample_count=len(assessments), status_counts=counts,
        first_non_safe_sample=first_not_safe,
        first_unsafe_sample=first_unsafe,
        confirmed_hazards=tuple(sorted(definite)),
        possible_hazards=tuple(sorted(possible)),
        missing_wheel_queries=missing_wheels,
        missing_chassis_queries=missing_chassis,
        min_clearance_bounds_m=(
            (lower_min, upper_min) if lower_min is not None else None
        ),
        samples=assessments,
    )


def compare_routes(
    surface: EstimatedSurface,
    geom: RobotGeometry,
    routes: tuple[WaypointPath, ...],
    screening: ScreeningConfig = ScreeningConfig(),
    envelope: EnvelopeConfig = EnvelopeConfig(),
    sampling: SamplingConfig = SamplingConfig(),
) -> tuple[RouteScreening, ...]:
    """Compare named routes against ONE common observed map without ranking.

    No 'best route' is selected: missing data, uncertain geometry,
    kinematics and dynamics preclude a defensible safety ranking.
    """
    if not routes or len({route.name for route in routes}) != len(routes):
        raise ValueError("Provide at least one route with a unique name")
    return tuple(
        screen_route(surface, geom, route, screening, envelope, sampling)
        for route in routes
    )
