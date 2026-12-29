"""Conservative geometric *screening*, not physical traversability validation.

This module computes a least-squares plane through four point-sampled wheel
heights, compares four-point non-coplanarity against a configurable tolerance,
and samples the chassis underside over an elevation surface. No contact
forces, tire footprint, slip, suspension dynamics, or sensor errors are modeled.

The source of elevations is an interchangeable interface; ground truth is
exclusively an oracle baseline, never a deployable perception measurement.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import atan, ceil, cos, degrees, floor, hypot, isfinite, radians, sin
from typing import Literal, Protocol, TYPE_CHECKING

from .geometry import Pose2D, RobotGeometry, wheel_centers_world

if TYPE_CHECKING:
    from .terrain import TerrainField


class ElevationSurface(Protocol):
    """Query elevation in metres; None means outside map or not observed."""

    def height_at(self, x_m: float, y_m: float) -> float | None: ...


@dataclass(frozen=True)
class GroundTruthSurface:
    """Analytic terrain oracle FOR EXPERIMENTS ONLY (never online mapping)."""

    field: TerrainField

    def height_at(self, x_m: float, y_m: float) -> float | None:
        if not isfinite(x_m) or not isfinite(y_m):
            raise ValueError("Coordinates must be finite")
        half = self.field.config.size_m / 2
        if abs(x_m) > half + 1e-10 or abs(y_m) > half + 1e-10:
            return None
        return self.field.sample(x_m, y_m)[0]


@dataclass(frozen=True)
class ElevationGrid:
    """Measured elevation grid: row 0 at y_max, columns toward increasing x.

    Missing cells are None; bilinear sampling never imputes missing data.
    This is a geometry-only interface. Variance belongs to a later stage.
    """

    x_min_m: float
    y_max_m: float
    resolution_m: float
    rows: tuple[tuple[float | None, ...], ...]

    def __post_init__(self) -> None:
        if not all(isfinite(v) for v in (
            self.x_min_m, self.y_max_m, self.resolution_m
        )) or self.resolution_m <= 0:
            raise ValueError("Grid origin and resolution must be finite; resolution > 0")
        if len(self.rows) < 2 or len(self.rows[0]) < 2:
            raise ValueError("Grid must contain at least 2 by 2 samples")
        width = len(self.rows[0])
        for row in self.rows:
            if len(row) != width:
                raise ValueError("Grid rows must have equal lengths")
            if any(v is not None and not isfinite(v) for v in row):
                raise ValueError("Grid heights must be finite or None")

    def height_at(self, x_m: float, y_m: float) -> float | None:
        if not all(isfinite(v) for v in (x_m, y_m)):
            raise ValueError("Coordinates must be finite")
        u = (x_m - self.x_min_m) / self.resolution_m
        v = (self.y_max_m - y_m) / self.resolution_m
        w = len(self.rows[0]) - 1
        h = len(self.rows) - 1
        if u < -1e-10 or v < -1e-10 or u > w + 1e-10 or v > h + 1e-10:
            return None
        u, v = min(w, max(0.0, u)), min(h, max(0.0, v))
        x0, y0 = min(w - 1, floor(u)), min(h - 1, floor(v))
        du, dv = u - x0, v - y0
        samples = (
            (self.rows[y0][x0], (1 - du) * (1 - dv)),
            (self.rows[y0][x0 + 1], du * (1 - dv)),
            (self.rows[y0 + 1][x0], (1 - du) * dv),
            (self.rows[y0 + 1][x0 + 1], du * dv),
        )
        total = 0.0
        for value, weight in samples:
            if weight > 1e-12:
                if value is None:
                    return None
                total += value * weight
        return total


@dataclass(frozen=True)
class ScreeningConfig:
    """Robot dimensions in metres; defaults mirror provisional Xacro values.

    belly_clearance_m: nominal flat-ground distance from chassis underside
    to terrain when tire-point contacts share a single plane.
    """

    chassis_length_m: float = 0.56
    chassis_width_m: float = 0.34
    belly_clearance_m: float = 0.16
    min_clearance_m: float = 0.025
    sample_step_m: float = 0.04
    max_slope_deg: float = 25.0
    rigid_contact_tolerance_m: float = 0.005
    suspension_travel_m: float = 0.03
    mode: Literal["rigid", "suspended"] = "rigid"

    def __post_init__(self) -> None:
        fields = (self.chassis_length_m, self.chassis_width_m,
                  self.belly_clearance_m, self.min_clearance_m,
                  self.sample_step_m, self.max_slope_deg,
                  self.rigid_contact_tolerance_m, self.suspension_travel_m)
        if not all(isfinite(v) for v in fields):
            raise ValueError("Screening parameters must be finite")
        if self.chassis_length_m <= 0 or self.chassis_width_m <= 0:
            raise ValueError("Chassis footprint must have positive dimensions")
        if self.belly_clearance_m <= 0 or self.min_clearance_m < 0:
            raise ValueError("Clearance parameters must be nonnegative and nominal > 0")
        if not 0 < self.sample_step_m <= min(self.chassis_length_m, self.chassis_width_m):
            raise ValueError("Sample step must fit inside the footprint")
        if not 0 < self.max_slope_deg < 90:
            raise ValueError("Slope threshold must be between 0 and 90 degrees")
        if self.rigid_contact_tolerance_m < 0 or self.suspension_travel_m < 0:
            raise ValueError("Contact tolerance / suspension travel cannot be negative")
        if self.mode not in ("rigid", "suspended"):
            raise ValueError("mode must be rigid or suspended")


@dataclass(frozen=True)
class PoseScreening:
    pose: Pose2D
    mode: Literal["rigid", "suspended"]
    status: Literal["safe", "unsafe", "unknown"]
    reasons: tuple[str, ...]
    wheel_heights_m: tuple[float, float, float, float] | None
    max_support_mismatch_m: float | None
    pitch_deg: float | None
    roll_deg: float | None
    slope_deg: float | None
    min_belly_clearance_m: float | None
    floor_sample_count: int
    unknown_floor_samples: int


def _query(surface: ElevationSurface, x: float, y: float) -> float | None:
    value = surface.height_at(x, y)
    if value is not None and not isfinite(value):
        raise ValueError("Surface returned a non-finite height; use None for unknown")
    return value


def screen_pose(
    surface: ElevationSurface,
    geom: RobotGeometry,
    pose: Pose2D,
    config: ScreeningConfig = ScreeningConfig(),
) -> PoseScreening:
    """Evaluate 4-point geometric compatibility and belly clearance.

    A 'safe' screening result is NOT a claim of physically safe traversal.
    Four fixed wheels cannot generally maintain four independent exact
    supports on a twisted surface. The least-squares support plane and
    residual are a heuristic for identifying geometrically incompatible
    configurations, not a solution of wheel-terrain mechanics.
    """
    wheel_xy = wheel_centers_world(geom, pose)  # validates finite pose
    raw_wheels = tuple(_query(surface, x, y) for x, y in wheel_xy)
    if any(z is None for z in raw_wheels):
        return PoseScreening(
            pose, config.mode, "unknown", ("unknown_wheel_elevation",),
            None, None, None, None, None, None, 0, 0,
        )

    # After checking all wheel observations, heights are guaranteed known.
    heights = tuple(float(z) for z in raw_wheels)
    fl, fr, rl, rr = heights
    mean = sum(heights) / 4.0
    # Least-squares plane z(x_body,y_body) = mean + gx*x_body + gy*y_body.
    gx = (fl + fr - rl - rr) / (4.0 * geom.a)
    gy = (fl + rl - fr - rr) / (4.0 * geom.b)
    corners = geom.wheel_centers_body
    mismatch = max(
        abs(z - (mean + gx * x + gy * y))
        for z, (x, y) in zip(heights, corners)
    )
    pitch = degrees(atan(gx))
    roll = degrees(atan(gy))
    slope = degrees(atan(hypot(gx, gy)))
    tol = config.rigid_contact_tolerance_m
    if config.mode == "suspended":
        # Simplified symmetric vertical travel budget, NOT a spring force model.
        tol += config.suspension_travel_m

    reasons: list[str] = []
    if mismatch > tol + 1e-10:
        reasons.append("four_point_height_mismatch")
    if slope > config.max_slope_deg + 1e-10:
        reasons.append("slope_exceeded")

    c, s = cos(pose.theta), sin(pose.theta)
    nx = ceil(config.chassis_length_m / config.sample_step_m) + 1
    ny = ceil(config.chassis_width_m / config.sample_step_m) + 1
    minimum = float("inf")
    missing = 0
    for i in range(nx):
        bx = config.chassis_length_m * (i / (nx - 1) - 0.5)
        for j in range(ny):
            by = config.chassis_width_m * (j / (ny - 1) - 0.5)
            wx = pose.x + c * bx - s * by
            wy = pose.y + s * bx + c * by
            terrain_z = _query(surface, wx, wy)
            if terrain_z is None:
                missing += 1
                continue
            # Wheel point-contact support estimate; body tilt rigidly follows
            # its fitted plane; suspension deformation is not dynamically solved.
            bottom_z = mean + config.belly_clearance_m + gx * bx + gy * by
            minimum = min(minimum, bottom_z - terrain_z)

    if minimum < config.min_clearance_m - 1e-10:
        reasons.append("low_belly_clearance")
    if missing:
        reasons.append("unknown_chassis_footprint")

    # An observed critical hazard remains unsafe even if other cells are unknown.
    critical = any(r != "unknown_chassis_footprint" for r in reasons)
    status = "unsafe" if critical else "unknown" if missing else "safe"
    return PoseScreening(
        pose=pose, mode=config.mode, status=status, reasons=tuple(reasons),
        wheel_heights_m=heights,
        max_support_mismatch_m=mismatch,
        pitch_deg=pitch, roll_deg=roll, slope_deg=slope,
        min_belly_clearance_m=minimum if minimum != float("inf") else None,
        floor_sample_count=nx * ny, unknown_floor_samples=missing,
    )


def sweep_headings(
    surface: ElevationSurface,
    geom: RobotGeometry,
    x_m: float,
    y_m: float,
    headings_deg: tuple[float, ...],
    config: ScreeningConfig = ScreeningConfig(),
) -> tuple[PoseScreening, ...]:
    """Evaluate a position at specified headings; preserve input order."""
    if not all(isfinite(v) for v in (x_m, y_m, *headings_deg)):
        raise ValueError("Pose coordinates and headings must be finite")
    return tuple(
        screen_pose(surface, geom, Pose2D(x_m, y_m, radians(heading)), config)
        for heading in headings_deg
    )
