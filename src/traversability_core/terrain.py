"""Reproducible, analytic negative-obstacle heightfields (Python stdlib only).

Coordinate frame: x increases to the right; y increases upwards; z=0 is flat
ground, z<0 represents a depression. CSV image rows run from +y to -y.
Gazebo heightmap image export is a candidate integration, not yet runtime-tested.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import random
import struct
import zlib


@dataclass(frozen=True)
class Depression:
    x_m: float
    y_m: float
    radius_x_m: float
    radius_y_m: float
    depth_m: float

    def __post_init__(self) -> None:
        if not all(math.isfinite(v) for v in asdict(self).values()):
            raise ValueError("Depression parameters must be finite")
        if min(self.radius_x_m, self.radius_y_m, self.depth_m) <= 0:
            raise ValueError("Depression radii and depth must be positive")

    def depth_at(self, x_m: float, y_m: float) -> float:
        """Compact quartic ellipsoidal basin; zero value and slope at its rim."""
        rho2 = ((x_m - self.x_m) / self.radius_x_m) ** 2
        rho2 += ((y_m - self.y_m) / self.radius_y_m) ** 2
        return self.depth_m * (1 - rho2) ** 2 if rho2 < 1 else 0.0


@dataclass(frozen=True)
class TerrainConfig:
    size_m: float = 12.8
    cells: int = 256
    count: int = 5
    seed: int = 42
    min_radius_m: float = 0.35
    max_radius_m: float = 0.90
    min_depth_m: float = 0.08
    max_depth_m: float = 0.28
    edge_margin_m: float = 0.5

    def __post_init__(self) -> None:
        values = (self.size_m, self.min_radius_m, self.max_radius_m,
                  self.min_depth_m, self.max_depth_m, self.edge_margin_m)
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Terrain configuration contains non-finite values")
        if not isinstance(self.cells, int) or self.cells < 16 or self.cells > 1024:
            raise ValueError("cells must be an integer between 16 and 1024")
        if self.cells & (self.cells - 1):
            raise ValueError("cells must be a power of two (N+1 heightmap pixels)")
        if not isinstance(self.seed, int) or not isinstance(self.count, int):
            raise ValueError("seed and count must be integers")
        if self.count < 0:
            raise ValueError("count cannot be negative")
        if self.min_radius_m <= 0 or self.max_radius_m < self.min_radius_m:
            raise ValueError("Invalid radius interval")
        if self.min_depth_m <= 0 or self.max_depth_m < self.min_depth_m:
            raise ValueError("Invalid depth interval")
        if self.size_m <= 0 or self.edge_margin_m < 0:
            raise ValueError("Invalid field size / edge margin")
        if self.max_radius_m * 1.25 + self.edge_margin_m >= self.size_m / 2:
            raise ValueError("Terrain too small for the selected basin radii")

    @property
    def spacing_m(self) -> float:
        return self.size_m / self.cells


@dataclass(frozen=True)
class TerrainField:
    config: TerrainConfig
    depressions: tuple[Depression, ...]

    def sample(self, x_m: float, y_m: float) -> tuple[float, int]:
        """Return exact analytic elevation in metres and 1-based basin ID (0=flat)."""
        if not math.isfinite(x_m) or not math.isfinite(y_m):
            raise ValueError("Sampling coordinates must be finite")
        depth, region_id = 0.0, 0
        for i, basin in enumerate(self.depressions, start=1):
            candidate = basin.depth_at(x_m, y_m)
            if candidate > depth:
                depth, region_id = candidate, i
        return -depth, region_id

    def coordinate(self, row: int, col: int) -> tuple[float, float]:
        n = self.config.cells
        if not (0 <= row <= n and 0 <= col <= n):
            raise IndexError("Grid cell is out of bounds")
        dx = self.config.spacing_m
        return (-self.config.size_m / 2 + col * dx,
                 self.config.size_m / 2 - row * dx)


def generate_field(config: TerrainConfig) -> TerrainField:
    """Generate isolated elliptical depressions with deterministic RNG."""
    rng = random.Random(config.seed)
    basins: list[Depression] = []
    half = config.size_m / 2
    for index in range(config.count):
        for _ in range(2000):
            radius_x = rng.uniform(config.min_radius_m, config.max_radius_m)
            radius_y = radius_x * rng.uniform(0.8, 1.2)
            max_x = half - config.edge_margin_m - radius_x
            max_y = half - config.edge_margin_m - radius_y
            if min(max_x, max_y) <= 0:
                continue
            x = rng.uniform(-max_x, max_x)
            y = rng.uniform(-max_y, max_y)
            depth = rng.uniform(config.min_depth_m, config.max_depth_m)
            trial = Depression(x, y, radius_x, radius_y, depth)
            # Separation ensures labels remain unambiguous for the baseline.
            if all(math.hypot(x - d.x_m, y - d.y_m) >
                   max(radius_x, radius_y) + max(d.radius_x_m, d.radius_y_m) + 0.10
                   for d in basins):
                basins.append(trial)
                break
        else:
            raise ValueError(
                f"Could not fit {config.count} separated depressions "
                f"(placed {index}); reduce count or radii"
            )
    return TerrainField(config, tuple(basins))


def _png_chunk(kind: bytes, payload: bytes) -> bytes:
    raw = kind + payload
    return struct.pack(">I", len(payload)) + raw + struct.pack(">I", zlib.crc32(raw))


def write_grayscale_png(path: Path, rows: list[bytes]) -> None:
    """Encode a PNG colour type 0, 8-bit grayscale, without Pillow."""
    n = len(rows)
    if n == 0 or any(len(row) != n for row in rows):
        raise ValueError("Heightmap PNG must be a nonempty square grid")
    header = struct.pack(">IIBBBBB", n, n, 8, 0, 0, 0, 0)
    body = b"".join(b"\x00" + row for row in rows)  # PNG filter: None
    png = (b"\x89PNG\r\n\x1a\n" +
           _png_chunk(b"IHDR", header) +
           _png_chunk(b"IDAT", zlib.compress(body, level=9)) +
           _png_chunk(b"IEND", b""))
    path.write_bytes(png)


def _sdf_geometry(size_m: float, span_m: float) -> str:
    return (f"<heightmap>"
            f"<uri>model://thesis_terrain/heightmap.png</uri>"
            f"<size>{size_m:.8f} {size_m:.8f} {span_m:.8f}</size>"
            f"<pos>0 0 {-span_m:.8f}</pos>"
            f"</heightmap>")


def export_field(field: TerrainField, output: Path) -> dict:
    """Export analytic CSV, ID-labelled CSV, grayscale PNG and Gazebo SDF.

    Gazebo's raster transform, image-axis orientation and collision behaviour
    still require validation on Ubuntu with the selected Gazebo version.
    """
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    model = output / "thesis_terrain"
    model.mkdir(exist_ok=True)
    conf = field.config
    span_m = max((b.depth_m for b in field.depressions), default=0.01)
    side = conf.cells + 1

    pixels: list[bytes] = []
    with (output / "ground_truth.csv").open(
        "w", encoding="utf-8", newline=""
    ) as csv_file:
        writer = csv.writer(csv_file, lineterminator="\n")
        writer.writerow(["row", "col", "x_m", "y_m", "z_m", "depression_id"])
        for row in range(side):
            image_row = bytearray()
            for col in range(side):
                x, y = field.coordinate(row, col)
                z, region_id = field.sample(x, y)
                writer.writerow([
                    row, col, f"{x:.9f}", f"{y:.9f}", f"{z:.9f}", region_id
                ])
                image_row.append(max(0, min(255, round(255 * (z + span_m) / span_m))))
            pixels.append(bytes(image_row))

    write_grayscale_png(model / "heightmap.png", pixels)
    geometry = _sdf_geometry(conf.size_m, span_m)
    (model / "model.sdf").write_text(
        '<?xml version="1.0"?>\n'
        '<sdf version="1.9"><model name="thesis_terrain"><static>true</static>'
        '<link name="terrain">'
        f'<collision name="terrain_collision"><geometry>{geometry}</geometry></collision>'
        f'<visual name="terrain_visual"><geometry>{geometry}</geometry></visual>'
        '</link></model></sdf>\n',
        encoding="utf-8",
    )
    (model / "model.config").write_text(
        '<?xml version="1.0"?>\n'
        '<model><name>thesis_terrain</name><version>1.0</version>'
        '<sdf version="1.9">model.sdf</sdf>'
        '<author><name>Thesis research</name></author>'
        '<description>Analytic depression terrain, provisional Gazebo model.</description>'
        '</model>\n',
        encoding="utf-8",
    )
    (output / "world.sdf").write_text(
        '<?xml version="1.0"?>\n'
        '<sdf version="1.9"><world name="default">'
        '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
        '<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>'
        '<plugin filename="gz-sim-scene-broadcaster-system" '
        'name="gz::sim::systems::SceneBroadcaster"/>'
        '<include><uri>model://thesis_terrain</uri></include>'
        '</world></sdf>\n',
        encoding="utf-8",
    )
    metadata = {
        "schema_version": 1,
        "config": asdict(conf),
        "pixel_count": side,
        "spacing_m": conf.spacing_m,
        "frame": {"x": "right", "y": "up", "z": "up",
                  "image_row_0": "positive_y", "origin": "grid_center"},
        "height_model": "z=-max_i(depth_i * max(0,1-rho_i_squared)^2)",
        "depressions": [asdict(d) for d in field.depressions],
        "ground_truth": "ground_truth.csv (metres; analytic values, not quantized)",
        "png": "thesis_terrain/heightmap.png (8-bit grayscale, quantized)",
        "png_max_quantization_error_m": span_m / (2 * 255),
        "heightmap_span_m": span_m,
        "sdf_status": "Generated only; Gazebo geometry/axis alignment NOT yet tested",
    }
    (output / "metadata.json").write_text(
        json.dumps(metadata, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    return metadata


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("generated/terrain-42"))
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--size-m", type=float, default=12.8)
    parser.add_argument("--cells", type=int, default=256)
    parser.add_argument("--count", type=int, default=5)
    parser.add_argument("--min-radius-m", type=float, default=0.35)
    parser.add_argument("--max-radius-m", type=float, default=0.90)
    parser.add_argument("--min-depth-m", type=float, default=0.08)
    parser.add_argument("--max-depth-m", type=float, default=0.28)
    args = parser.parse_args(argv)
    try:
        cfg = TerrainConfig(
            size_m=args.size_m, cells=args.cells, count=args.count,
            seed=args.seed, min_radius_m=args.min_radius_m,
            max_radius_m=args.max_radius_m, min_depth_m=args.min_depth_m,
            max_depth_m=args.max_depth_m,
        )
        metadata = export_field(generate_field(cfg), args.output)
    except ValueError as exc:
        parser.error(str(exc))
    print(f"Wrote {metadata['pixel_count']}x{metadata['pixel_count']} heightmap "
          f"with {len(metadata['depressions'])} depressions to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
