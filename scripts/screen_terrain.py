"""Run an oracle-based geometry screening experiment without ROS 2.

IMPORTANT: Uses analytic ground truth; scores are not valid for perception
or deployment, and 'safe' means ONLY 'no screen threshold was violated'.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from traversability_core.geometry import RobotGeometry
from traversability_core.screening import GroundTruthSurface, ScreeningConfig, sweep_headings
from traversability_core.terrain import TerrainConfig, generate_field


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument("--size-m", type=float, default=12.8)
    parser.add_argument("--cells", type=int, default=256)
    parser.add_argument("--x", type=float, default=0.0)
    parser.add_argument("--y", type=float, default=0.0)
    parser.add_argument(
        "--first-basin", action="store_true",
        help="Evaluate orientations at the centre of the first generated depression",
    )
    parser.add_argument(
        "--headings", type=str, default="0,30,45,60,90",
        help="Comma-separated headings in degrees",
    )
    parser.add_argument(
        "--mode", choices=("rigid", "suspended", "both"), default="both",
    )
    parser.add_argument(
        "--output", type=Path, default=Path("generated/screening_42.json"),
    )
    args = parser.parse_args(argv)

    try:
        headings = tuple(float(v.strip()) for v in args.headings.split(","))
        if not headings:
            parser.error("At least one heading is required")
        field = generate_field(
            TerrainConfig(size_m=args.size_m, cells=args.cells,
                          count=args.count, seed=args.seed)
        )
        x, y = args.x, args.y
        if args.first_basin:
            if not field.depressions:
                parser.error("--first-basin requires --count > 0")
            x, y = field.depressions[0].x_m, field.depressions[0].y_m
        configs = (
            ("rigid", "suspended") if args.mode == "both" else (args.mode,)
        )
        geom = RobotGeometry(a=.22, b=.19, r=.09)
        surface = GroundTruthSurface(field)
        assessments = []
        for mode in configs:
            config = replace(ScreeningConfig(), mode=mode)
            for item in sweep_headings(surface, geom, x, y, headings, config):
                assessments.append(asdict(item))
    except (ValueError, OverflowError) as exc:
        parser.error(str(exc))

    payload = {
        "purpose": "GROUND_TRUTH_GEOMETRIC_ORACLE_BASELINE_ONLY",
        "warning": "safe means no geometric screening criterion violated; "
                   "not physically safe nor sensor-validated",
        "terrain_parameters": asdict(field.config),
        "terrain_depressions": [asdict(d) for d in field.depressions],
        "robot_geometry": asdict(geom),
        "evaluation_xy_m": {"x": x, "y": y},
        "headings_deg": list(headings),
        "assessments": assessments,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print("GROUND-TRUTH ORACLE (not a real navigation safety assessment)")
    print(f"position=({x:.3f},{y:.3f})   results={len(assessments)}")
    for assessment in assessments:
        p = assessment["pose"]
        print(
            f"  {assessment['mode']:9s}  heading={p['theta']:.3f} rad "
            f"status={assessment['status']:7s} "
            f"min_clearance={assessment['min_belly_clearance_m']} "
            f"reasons={','.join(assessment['reasons']) or 'none'}"
        )
    print(f"Saved: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
