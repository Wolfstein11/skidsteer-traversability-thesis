"""Bounded geometric uncertainty and synthetic observation coverage.

An elevation estimate is a mean and a non-negative standard deviation.
k*sigma envelopes are *marginal heuristics*, not joint probability bounds:
errors can be correlated and the noise model is not sensor-calibrated.

A positive "safe" result only means that the sampled geometry passes all
screening thresholds under the chosen finite uncertainty envelopes. It is
NEVER a statement that physical traversal is safe.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import atan, atan2, ceil, cos, degrees, floor, hypot, isfinite, pi, radians, sin, sqrt
import random
from typing import Literal, Protocol, TYPE_CHECKING

from .geometry import Pose2D, RobotGeometry, wheel_centers_world
from .screening import ScreeningConfig

if TYPE_CHECKING:
    from .terrain import TerrainField


@dataclass(frozen=True)
class HeightEstimate:
    mean_m: float
    sigma_m: float

    def __post_init__(self) -> None:
        if not isfinite(self.mean_m) or not isfinite(self.sigma_m) or self.sigma_m < 0:
            raise ValueError("mean must be finite; sigma must be finite and >= 0")


class EstimatedSurface(Protocol):
    """Spatial measurement interface; None means *not observed*."""

    def height_at(self, x_m: float, y_m: float) -> HeightEstimate | None: ...


@dataclass(frozen=True)
class ObservedGrid:
    """Gridded observations with explicit missing cells.

    Row 0 corresponds to the maximum y coordinate and columns increase in x.
    The interpolated sigma is a conservative *linear* combination of sigmas;
    no unwarranted independence between neighboring cells is assumed.
    """

    x_min_m: float
    y_max_m: float
    resolution_m: float
    rows: tuple[tuple[HeightEstimate | None, ...], ...]

    def __post_init__(self) -> None:
        if not all(isfinite(v) for v in (
            self.x_min_m, self.y_max_m, self.resolution_m
        )) or self.resolution_m <= 0:
            raise ValueError("Invalid grid origin or resolution")
        if len(self.rows) < 2 or len(self.rows[0]) < 2:
            raise ValueError("Grid must contain at least 2x2 samples")
        width = len(self.rows[0])
        for row in self.rows:
            if len(row) != width:
                raise ValueError("Grid must be rectangular")
            if any(cell is not None and not isinstance(cell, HeightEstimate)
                   for cell in row):
                raise ValueError("Each cell must be HeightEstimate or None")

    @property
    def total_cells(self) -> int:
        return len(self.rows) * len(self.rows[0])

    @property
    def observed_cells(self) -> int:
        return sum(cell is not None for row in self.rows for cell in row)

    def height_at(self, x_m: float, y_m: float) -> HeightEstimate | None:
        if not all(isfinite(v) for v in (x_m, y_m)):
            raise ValueError("Query coordinates must be finite")
        u = (x_m - self.x_min_m) / self.resolution_m
        v = (self.y_max_m - y_m) / self.resolution_m
        max_u, max_v = len(self.rows[0]) - 1, len(self.rows) - 1
        if u < -1e-10 or v < -1e-10 or u > max_u + 1e-10 or v > max_v + 1e-10:
            return None
        u, v = min(max_u, max(0., u)), min(max_v, max(0., v))
        col, row = min(max_u - 1, floor(u)), min(max_v - 1, floor(v))
        dx, dy = u - col, v - row
        weighted = (
            (self.rows[row][col], (1-dx)*(1-dy)),
            (self.rows[row][col+1], dx*(1-dy)),
            (self.rows[row+1][col], (1-dx)*dy),
            (self.rows[row+1][col+1], dx*dy),
        )
        mean, sigma = 0., 0.
        for cell, weight in weighted:
            # Zero-weight neighbors do not invalidate a boundary sample.
            if weight > 1e-12:
                if cell is None:
                    return None
                mean += weight * cell.mean_m
                sigma += weight * cell.sigma_m
        return HeightEstimate(mean, sigma)


@dataclass(frozen=True)
class SyntheticObservationConfig:
    """Simplified coverage/noise generator; NOT a LiDAR or occlusion model."""

    x_m: float = 0.
    y_m: float = 0.
    heading_deg: float = 0.
    range_m: float = 5.
    fov_deg: float = 180.
    noise_sigma_m: float = 0.01
    dropout_probability: float = 0.05
    seed: int = 1337

    def __post_init__(self) -> None:
        vals = (self.x_m, self.y_m, self.heading_deg, self.range_m,
                self.fov_deg, self.noise_sigma_m, self.dropout_probability)
        if not all(isfinite(v) for v in vals):
            raise ValueError("Sensor parameters must be finite")
        if self.range_m <= 0 or not 0 < self.fov_deg <= 360:
            raise ValueError("Range must be positive and FoV in (0,360]")
        if self.noise_sigma_m < 0 or not 0 <= self.dropout_probability <= 1:
            raise ValueError("Noise must be >=0 and dropout in [0,1]")
        if type(self.seed) is not int:
            raise ValueError("Random seed must be an integer")


def make_synthetic_observations(
    field: TerrainField, config: SyntheticObservationConfig
) -> ObservedGrid:
    """Build a gridded synthetic observation from an analytic terrain oracle.

    Ground truth is accessed ONLY to construct simulated measurements.
    Downstream screening receives ObservedGrid, not TerrainField. This
    simulates range/FoV/dropout and IID height noise at each grid point;
    it does NOT simulate occlusion from terrain, raycasting or sensor bias.
    """
    rng = random.Random(config.seed)
    n = field.config.cells + 1
    rows: list[tuple[HeightEstimate | None, ...]] = []
    heading = radians(config.heading_deg)
    for row in range(n):
        items: list[HeightEstimate | None] = []
        for col in range(n):
            x, y = field.coordinate(row, col)
            dx, dy = x-config.x_m, y-config.y_m
            distance = hypot(dx, dy)
            relative = atan2(sin(atan2(dy, dx)-heading),
                             cos(atan2(dy, dx)-heading))
            visible = (
                distance <= config.range_m + 1e-10
                and (config.fov_deg == 360
                     or distance <= 1e-12
                     or abs(degrees(relative)) <= config.fov_deg/2 + 1e-10)
            )
            if not visible:
                items.append(None)
            elif rng.random() < config.dropout_probability:
                items.append(None)
            else:
                mean = field.sample(x, y)[0]
                if config.noise_sigma_m:
                    mean += rng.gauss(0, config.noise_sigma_m)
                items.append(HeightEstimate(mean, config.noise_sigma_m))
        rows.append(tuple(items))
    return ObservedGrid(-field.config.size_m / 2,
                        field.config.size_m / 2,
                        field.config.spacing_m,
                        tuple(rows))


@dataclass(frozen=True)
class EnvelopeConfig:
    """k_sigma is a chosen marginal screening margin, not a probability."""

    k_sigma: float = 2.

    def __post_init__(self) -> None:
        if not isfinite(self.k_sigma) or self.k_sigma < 0:
            raise ValueError("k_sigma must be finite and nonnegative")


@dataclass(frozen=True)
class Interval:
    low: float
    high: float

    def __post_init__(self) -> None:
        if not all(isfinite(v) for v in (self.low, self.high)) or self.low > self.high:
            raise ValueError("Invalid interval")

    @property
    def nearest_abs(self) -> float:
        if self.low <= 0 <= self.high:
            return 0.
        return min(abs(self.low), abs(self.high))

    @property
    def farthest_abs(self) -> float:
        return max(abs(self.low), abs(self.high))


def _interval_sum(terms: tuple[tuple[float, Interval], ...]) -> Interval:
    low = sum(coef * (item.low if coef >= 0 else item.high)
              for coef, item in terms)
    high = sum(coef * (item.high if coef >= 0 else item.low)
               for coef, item in terms)
    return Interval(low, high)


def _estimate_interval(estimate: HeightEstimate, envelope: EnvelopeConfig) -> Interval:
    margin = envelope.k_sigma * estimate.sigma_m
    if not isfinite(margin):
        raise ValueError("k_sigma*sigma overflow")
    return Interval(estimate.mean_m - margin, estimate.mean_m + margin)


def _query(surface: EstimatedSurface, x: float, y: float) -> HeightEstimate | None:
    value = surface.height_at(x, y)
    if value is not None and not isinstance(value, HeightEstimate):
        raise ValueError("Surface must return HeightEstimate or None")
    return value


@dataclass(frozen=True)
class UncertaintyScreening:
    pose: Pose2D
    mode: Literal["rigid", "suspended"]
    status: Literal["safe", "caution", "unsafe", "unknown"]
    definite_hazards: tuple[str, ...]
    possible_hazards: tuple[str, ...]
    has_missing_observations: bool
    missing_wheels: int
    missing_chassis_samples: int
    chassis_sample_count: int
    support_mismatch_bounds_m: tuple[float, float] | None
    slope_bounds_deg: tuple[float, float] | None
    minimum_clearance_bounds_m: tuple[float, float] | None
    k_sigma: float


def screen_uncertain_pose(
    surface: EstimatedSurface,
    geom: RobotGeometry,
    pose: Pose2D,
    screening: ScreeningConfig = ScreeningConfig(),
    envelope: EnvelopeConfig = EnvelopeConfig(),
) -> UncertaintyScreening:
    """Classify geometric threshold robustness under pointwise k*sigma bands.

    UNSAFE: known defect exceeds a threshold for every value in the bands.
    CAUTION: one or more band realizations could violate a threshold,
             with all sampled observations available.
    UNKNOWN: required measurements are missing and no definite hazard is known.
    SAFE: all sampled values in the bands satisfy the screening criteria.
          This is NOT evidence of safe real-world navigation.

    The error bands are marginal assumptions, not joint probability limits.
    """
    wheel_xy = wheel_centers_world(geom, pose)
    observations = tuple(_query(surface, x, y) for x, y in wheel_xy)
    missing_wheels = sum(x is None for x in observations)
    if missing_wheels:
        return UncertaintyScreening(
            pose, screening.mode, "unknown", (), (),
            True, missing_wheels, 0, 0, None, None, None, envelope.k_sigma,
        )

    intervals = tuple(_estimate_interval(x, envelope) for x in observations)
    fl, fr, rl, rr = intervals
    # Exact linear interval for 4-point least-squares residual:
    #   residual_FL = (z_FL-z_FR-z_RL+z_RR)/4; other residuals change sign.
    residual = _interval_sum((
        (0.25, fl), (-0.25, fr), (-0.25, rl), (0.25, rr)
    ))
    residual_bounds = (residual.nearest_abs, residual.farthest_abs)

    gx = _interval_sum((
        (1/(4*geom.a), fl), (1/(4*geom.a), fr),
        (-1/(4*geom.a), rl), (-1/(4*geom.a), rr),
    ))
    gy = _interval_sum((
        (1/(4*geom.b), fl), (-1/(4*geom.b), fr),
        (1/(4*geom.b), rl), (-1/(4*geom.b), rr),
    ))
    slope_bounds = (
        degrees(atan(hypot(gx.nearest_abs, gy.nearest_abs))),
        degrees(atan(hypot(gx.farthest_abs, gy.farthest_abs))),
    )
    tol = screening.rigid_contact_tolerance_m
    if screening.mode == "suspended":
        tol += screening.suspension_travel_m

    definite: list[str] = []
    possible: list[str] = []
    eps = 1e-10
    if residual_bounds[0] > tol + eps:
        definite.append("four_point_height_mismatch")
    elif residual_bounds[1] > tol + eps:
        possible.append("four_point_height_mismatch")
    if slope_bounds[0] > screening.max_slope_deg + eps:
        definite.append("slope_exceeded")
    elif slope_bounds[1] > screening.max_slope_deg + eps:
        possible.append("slope_exceeded")

    c, s = cos(pose.theta), sin(pose.theta)
    nx = ceil(screening.chassis_length_m / screening.sample_step_m) + 1
    ny = ceil(screening.chassis_width_m / screening.sample_step_m) + 1
    lower_clearance = float("inf")
    upper_clearance = float("inf")
    missing_chassis = 0

    for i in range(nx):
        bx = screening.chassis_length_m * (i/(nx-1) - .5)
        for j in range(ny):
            by = screening.chassis_width_m * (j/(ny-1) - .5)
            wx, wy = pose.x + c*bx - s*by, pose.y + s*bx + c*by
            observed = _query(surface, wx, wy)
            if observed is None:
                missing_chassis += 1
                continue
            terrain = _estimate_interval(observed, envelope)
            # Plane-fitting coefficients at body point (bx,by).
            plane = _interval_sum((
                (.25 + bx/(4*geom.a) + by/(4*geom.b), fl),
                (.25 + bx/(4*geom.a) - by/(4*geom.b), fr),
                (.25 - bx/(4*geom.a) + by/(4*geom.b), rl),
                (.25 - bx/(4*geom.a) - by/(4*geom.b), rr),
            ))
            lower_clearance = min(
                lower_clearance,
                plane.low + screening.belly_clearance_m - terrain.high,
            )
            upper_clearance = min(
                upper_clearance,
                plane.high + screening.belly_clearance_m - terrain.low,
            )

    min_clearance = None
    if lower_clearance != float("inf"):
        min_clearance = (lower_clearance, upper_clearance)
        if upper_clearance < screening.min_clearance_m - eps:
            definite.append("low_belly_clearance")
        elif lower_clearance < screening.min_clearance_m - eps:
            possible.append("low_belly_clearance")

    has_missing = missing_chassis > 0
    status: Literal["safe", "caution", "unsafe", "unknown"]
    if definite:
        status = "unsafe"
    elif has_missing:
        status = "unknown"
    elif possible:
        status = "caution"
    else:
        status = "safe"

    return UncertaintyScreening(
        pose=pose, mode=screening.mode, status=status,
        definite_hazards=tuple(definite), possible_hazards=tuple(possible),
        has_missing_observations=has_missing, missing_wheels=0,
        missing_chassis_samples=missing_chassis,
        chassis_sample_count=nx * ny,
        support_mismatch_bounds_m=residual_bounds,
        slope_bounds_deg=slope_bounds,
        minimum_clearance_bounds_m=min_clearance,
        k_sigma=envelope.k_sigma,
    )
