"""Compare predeclared paths on ONE common synthetic observed heightmap.

This is an offline illustration, NOT route planning and NOT physically safe
navigation. Both routes are designed for a fixed scenario; neither is chosen
by an algorithm using secret terrain labels. The screening evaluator receives
only the partial noisy ObservedGrid, never the analytic TerrainField.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import json
from math import pi
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from traversability_core.geometry import Pose2D, RobotGeometry
from traversability_core.screening import ScreeningConfig
from traversability_core.terrain import Depression, TerrainConfig, TerrainField
from traversability_core.trajectory import (
    SamplingConfig, WaypointPath, compare_routes,
)
from traversability_core.uncertainty import (
    EnvelopeConfig, SyntheticObservationConfig, make_synthetic_observations,
)


def predefined_routes() -> tuple[WaypointPath, ...]:
    """Direct route and idealized turn-drive detour for a central basin.

    Detour consists of in-place turns followed by straight legs.
    Not a certified motion plan: slip, steering control and body dynamics
    are omitted, and route corners require realistic clearance validation.
    """
    return (
        WaypointPath("direct", (
            Pose2D(-1.5, 0., 0.), Pose2D(1.5, 0., 0.),
        )),
        WaypointPath("north_detour", (
            Pose2D(-1.5, 0., 0.),
            Pose2D(-1.5, 0., pi/2),
            Pose2D(-1.5, 1.15, pi/2),
            Pose2D(-1.5, 1.15, 0.),
            Pose2D(1.5, 1.15, 0.),
            Pose2D(1.5, 1.15, -pi/2),
            Pose2D(1.5, 0., -pi/2),
            Pose2D(1.5, 0., 0.),
        )),
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cells", type=int, default=128)
    parser.add_argument("--sensor-seed", type=int, default=1337)
    parser.add_argument("--dropout", type=float, default=0.)
    parser.add_argument("--noise-sigma-m", type=float, default=.005)
    parser.add_argument("--range-m", type=float, default=8.)
    parser.add_argument("--fov-deg", type=float, default=360.)
    parser.add_argument("--k-sigma", type=float, default=2.)
    parser.add_argument("--mode", choices=("rigid", "suspended", "both"),
                        default="both")
    parser.add_argument("--step-m", type=float, default=.08)
    parser.add_argument("--corner-step-m", type=float, default=.10)
    parser.add_argument("--heading-step-deg", type=float, default=8.)
    parser.add_argument("--include-poses", action="store_true",
                        help="Include all sampled per-pose evaluations in JSON")
    parser.add_argument("--output", type=Path,
                        default=Path("generated/trajectory_comparison.json"))
    args = parser.parse_args(argv)
    try:
        # Fixed reference scenario; its design is public and not a
        # fair comparison of planners with hidden test terrain.
        config = TerrainConfig(size_m=8., cells=args.cells, count=0)
        basin = Depression(0., 0., .65, .45, .22)
        field = TerrainField(config, (basin,))
        sensor = SyntheticObservationConfig(
            x_m=0., y_m=0., heading_deg=0.,
            range_m=args.range_m, fov_deg=args.fov_deg,
            noise_sigma_m=args.noise_sigma_m,
            dropout_probability=args.dropout, seed=args.sensor_seed,
        )
        grid = make_synthetic_observations(field, sensor)
        sampling = SamplingConfig(
            max_translation_step_m=args.step_m,
            max_corner_motion_m=args.corner_step_m,
            max_heading_step_deg=args.heading_step_deg,
        )
        envelope = EnvelopeConfig(k_sigma=args.k_sigma)
        geom = RobotGeometry(a=.22, b=.19, r=.09)
        modes = ("rigid", "suspended") if args.mode == "both" else (args.mode,)
        routes = predefined_routes()
        reports = [
            compare_routes(
                grid, geom, routes,
                screening=ScreeningConfig(mode=mode),
                envelope=envelope, sampling=sampling,
            )
            for mode in modes
        ]
    except (ValueError, OverflowError) as exc:
        parser.error(str(exc))

    evaluated = []
    for mode_reports in reports:
        for item in mode_reports:
            d = asdict(item)
            if not args.include_poses:
                del d["samples"]
            evaluated.append(d)
    payload = {
        "purpose": "OFFLINE_SYNTHETIC_GEOMETRIC_ROUTE_SCREENING_ONLY",
        "warning": "Sampled clearance and k*sigma heuristics cannot prove "
                   "continuous collision avoidance or physical traversability",
        "scenario": {
            "known_to_experiment_designer": True,
            "ground_truth_not_passed_to_evaluator": True,
            "basin": asdict(basin),
            "terrain": asdict(config),
            "predeclared_route_names": [r.name for r in routes],
        },
        "observations": {
            "sensor": asdict(sensor),
            "observed_cells": grid.observed_cells,
            "total_cells": grid.total_cells,
            "observed_fraction": grid.observed_cells / grid.total_cells,
        },
        "evaluation_settings": {
            "sampling": asdict(sampling),
            "envelope": asdict(envelope),
            "robot": asdict(geom),
            "screening_modes": list(modes),
        },
        "results": evaluated,
        "recommendation": None,
        "recommendation_explanation": "The program does not select a route; "
          "unknown, marginal uncertainty, continuous collisions and robot "
          "dynamics remain unvalidated.",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print("OFFLINE geometric path screening; NOT a validated planner")
    print(f"Observation coverage: {grid.observed_cells}/{grid.total_cells}")
    for row in evaluated:
        print(
            f"{row['mode']:9s} {row['name']:13s} "
            f"status={row['status']:7s} "
            f"samples={row['sample_count']:3d} "
            f"distance={row['distance_m']:.2f}m "
            f"known_hazards={','.join(row['confirmed_hazards']) or '-'}"
        )
    print(f"Saved report: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
