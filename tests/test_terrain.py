"""Tests for analytic ground truth, raster export and reproducibility.

These are NOT a Gazebo runtime/physics validation.
"""
import csv
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from traversability_core.terrain import (
    Depression, TerrainConfig, TerrainField, export_field, generate_field
)


class TerrainTests(unittest.TestCase):
    def test_exact_basin_and_flat_rim(self):
        cfg = TerrainConfig(size_m=8.0, cells=32, count=0)
        d = Depression(0.0, 0.0, 1.0, 1.5, 0.3)
        field = TerrainField(cfg, (d,))
        self.assertAlmostEqual(field.sample(0, 0)[0], -0.3)
        self.assertEqual(field.sample(0, 0)[1], 1)
        self.assertEqual(field.sample(1, 0), (-0.0, 0))
        self.assertEqual(field.sample(3, 3), (-0.0, 0))
        self.assertAlmostEqual(field.sample(0.5, 0)[0], -0.3 * 0.75**2)

    def test_grid_coordinate_convention(self):
        cfg = TerrainConfig(size_m=8.0, cells=32, count=0)
        field = TerrainField(cfg, ())
        self.assertEqual(field.coordinate(0, 0), (-4.0, 4.0))
        self.assertEqual(field.coordinate(32, 32), (4.0, -4.0))
        self.assertEqual(field.coordinate(16, 16), (0.0, 0.0))
        with self.assertRaises(IndexError):
            field.coordinate(33, 1)

    def test_deterministic_generation_and_separation(self):
        cfg = TerrainConfig(size_m=10.0, cells=64, count=4, seed=2026)
        a, b = generate_field(cfg), generate_field(cfg)
        self.assertEqual(a, b)
        self.assertEqual(len(a.depressions), 4)
        self.assertNotEqual(a, generate_field(TerrainConfig(size_m=10.0, cells=64, count=4, seed=2027)))
        for i, d in enumerate(a.depressions):
            self.assertLess(abs(d.x_m) + d.radius_x_m, cfg.size_m / 2)
            self.assertLess(abs(d.y_m) + d.radius_y_m, cfg.size_m / 2)
            for other in a.depressions[i + 1:]:
                self.assertGreater(
                    ((d.x_m - other.x_m)**2 + (d.y_m - other.y_m)**2)**0.5,
                    max(d.radius_x_m, d.radius_y_m)
                    + max(other.radius_x_m, other.radius_y_m)
                )

    def test_invalid_config(self):
        for changes in (
            {"cells": 100}, {"count": -1},
            {"min_depth_m": -0.1}, {"size_m": 1},
            {"min_radius_m": 0}, {"seed": 1.5}
        ):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                TerrainConfig(**changes)
        with self.assertRaises(ValueError):
            Depression(0, 0, 1, 1, 0)
        with self.assertRaises(ValueError):
            TerrainField(TerrainConfig(), ()).sample(float("nan"), 0)

    def test_csv_png_metadata_and_sdf(self):
        cfg = TerrainConfig(size_m=8, cells=32, count=1, seed=9)
        field = generate_field(cfg)
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)
            a = p / "first"
            b = p / "second"
            meta = export_field(field, a)
            export_field(field, b)
            for file in (
                "ground_truth.csv", "metadata.json", "world.sdf",
                "thesis_terrain/model.sdf", "thesis_terrain/model.config",
                "thesis_terrain/heightmap.png"
            ):
                with self.subTest(file=file):
                    self.assertEqual((a / file).read_bytes(), (b / file).read_bytes())
            self.assertEqual(meta["pixel_count"], 33)
            self.assertEqual(meta["frame"]["image_row_0"], "positive_y")
            self.assertEqual(json.loads((a / "metadata.json").read_text())["config"]["seed"], 9)
            png = (a / "thesis_terrain/heightmap.png").read_bytes()
            self.assertTrue(png.startswith(b"\x89PNG\r\n\x1a\n"))
            self.assertEqual(struct.unpack(">II", png[16:24]), (33, 33))
            self.assertEqual(png[24:26], bytes([8, 0]))  # 8-bit grayscale, not RGB
            model = ET.parse(a / "thesis_terrain/model.sdf").getroot()
            self.assertEqual(len(model.findall(".//heightmap")), 2)
            ET.parse(a / "world.sdf")
            ET.parse(a / "thesis_terrain/model.config")
            with (a / "ground_truth.csv").open(newline="", encoding="utf-8") as fd:
                rows = list(csv.DictReader(fd))
            self.assertEqual(len(rows), 33**2)
            self.assertTrue(any(float(row["z_m"]) < 0 and int(row["depression_id"]) == 1
                                for row in rows))
            self.assertTrue(any(float(row["z_m"]) == 0 and int(row["depression_id"]) == 0
                                for row in rows))

    def test_flat_terrain_export(self):
        cfg = TerrainConfig(size_m=8, cells=32, count=0)
        with tempfile.TemporaryDirectory() as folder:
            meta = export_field(generate_field(cfg), Path(folder))
            self.assertEqual(meta["depressions"], [])
            with (Path(folder) / "ground_truth.csv").open(newline="", encoding="utf-8") as fd:
                rows = list(csv.DictReader(fd))
            self.assertTrue(all(float(row["z_m"]) == 0 for row in rows))


if __name__ == "__main__":
    unittest.main()
