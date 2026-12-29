"""Generate synthetic observations and perform uncertainty-envelope screening.

Research illustration only. Uses ground truth to SYNTHESIZE measurements; the
screening algorithm receives only the partial/noisy ObservedGrid. It does
not receive the analytic TerrainField or depression labels.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import json
from math import radians
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from traversability_core.geometry import Pose2D, RobotGeometry
from traversability_core.screening import ScreeningConfig
from traversability_core.terrain import TerrainConfig, generate_field
from traversability_core.uncertainty import (
    EnvelopeConfig, SyntheticObservationConfig,
    make_synthetic_observations, screen_uncertain_pose,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--terrain-seed", type=int, default=42)
    parser.add_argument("--sensor-seed", type=int, default=1337)
    parser.add_argument("--cells", type=int, default=128)
    parser.add_argument("--size-m", type=float, default=12.8)
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument("--sensor-x", type=float, default=0.)
    parser.add_argument("--sensor-y", type=float, default=0.)
    parser.add_argument("--sensor-heading-deg", type=float, default=0.)
    parser.add_argument("--range-m", type=float, default=5.)
    parser.add_argument("--fov-deg", type=float, default=180.)
    parser.add_argument("--noise-sigma-m", type=float, default=.01)
    parser.add_argument("--dropout", type=float, default=.05)
    parser.add_argument("--k-sigma", type=float, default=2.)
    parser.add_argument("--robot-x", type=float, default=0.)
    parser.add_argument("--robot-y", type=float, default=0.)
    parser.add_argument("--first-basin", action="store_true",
                        help="Evaluate poses at the first synthetic basin centre")
    parser.add_argument("--headings", type=str, default="0,30,60,90")
    parser.add_argument("--mode", choices=("rigid", "suspended", "both"),
                        default="both")
    parser.add_argument("--output", type=Path,
                        default=Path("generated/uncertainty_42.json"))
    args = parser.parse_args(argv)

    try:
        headings = tuple(float(x.strip()) for x in args.headings.split(","))
        if not headings:
            raise ValueError("Provide at least one robot heading")
        field = generate_field(
            TerrainConfig(size_m=args.size_m, cells=args.cells,
                          count=args.count, seed=args.terrain_seed)
        )
        sensor_config = SyntheticObservationConfig(
            x_m=args.sensor_x, y_m=args.sensor_y,
            heading_deg=args.sensor_heading_deg, range_m=args.range_m,
            fov_deg=args.fov_deg, noise_sigma_m=args.noise_sigma_m,
            dropout_probability=args.dropout, seed=args.sensor_seed,
        )
        grid = make_synthetic_observations(field, sensor_config)
        env = EnvelopeConfig(k_sigma=args.k_sigma)
        x, y = args.robot_x, args.robot_y
        if args.first_basin:
            if not field.depressions:
                raise ValueError("--first-basin requires --count > 0")
            x, y = field.depressions[0].x_m, field.depressions[0].y_m
        geom = RobotGeometry(a=.22, b=.19, r=.09)
        modes = ("rigid", "suspended") if args.mode == "both" else (args.mode,)
        results = [
            asdict(screen_uncertain_pose(
                grid, geom, Pose2D(x, y, radians(heading)),
                replace(ScreeningConfig(), mode=mode),
                env,
            ))
            for mode in modes for heading in headings
        ]
    except (ValueError, OverflowError) as exc:
        parser.error(str(exc))

    payload = {
        "purpose": "SYNTHETIC_PARTIAL_OBSERVATIONS_NOT_VALIDATED_SENSORS",
        "warning": "k*sigma is a heuristic marginal bound, not calibrated "
                   "joint probability or proof of physical safety",
        "experiment": {
            "terrain_parameters": asdict(field.config),
            "sensor_parameters": asdict(sensor_config),
            "envelope_parameters": asdict(env),
            "robot_geometry": asdict(geom),
            "screening_geometry": asdict(ScreeningConfig()),
            "robot_position_m": [x, y],
            "headings_deg": list(headings),
        },
        "observations": {
            "measured_grid_samples": grid.observed_cells,
            "total_grid_samples": grid.total_cells,
            "coverage_fraction": grid.observed_cells / grid.total_cells,
        },
        "screening": results,
        "data_separation": "TerrainField used only to synthesize ObservedGrid; "
                           "screen_uncertain_pose receives only ObservedGrid.",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print("Synthetic observation experiment (not physical sensor validation)")
    print(f"Coverage: {grid.observed_cells}/{grid.total_cells} grid points")
    for result in results:
        print(
            f"{result['mode']:9s} "
            f"theta={result['pose']['theta']:.3f}rad "
            f"{result['status']:7s} "
            f"definite={','.join(result['definite_hazards']) or '-'} "
            f"possible={','.join(result['possible_hazards']) or '-'} "
            f"missing={result['missing_wheels'] + result['missing_chassis_samples']}"
        )
    print(f"Saved: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
