"""End-to-end standard-library CLI tests for synthetic observation experiments."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "simulate_uncertainty.py"


class UncertaintyCliTests(unittest.TestCase):
    def run_cli(self, *args):
        return subprocess.run(
            [sys.executable, str(SCRIPT), *args],
            cwd=ROOT, text=True, capture_output=True,
        )

    def test_reproducible_synthetic_observation_report(self):
        with tempfile.TemporaryDirectory() as temporary:
            first, second = (Path(temporary) / x for x in ("a.json", "b.json"))
            args = [
                "--terrain-seed", "19", "--sensor-seed", "78",
                "--cells", "32", "--size-m", "8", "--count", "1",
                "--fov-deg", "360", "--range-m", "9",
                "--noise-sigma-m", ".01", "--dropout", ".05",
                "--headings", "0,45", "--mode", "both",
            ]
            for path in (first, second):
                run = self.run_cli(*args, "--output", str(path))
                self.assertEqual(run.returncode, 0, msg=run.stderr)
                self.assertIn("Synthetic observation", run.stdout)
            self.assertEqual(first.read_bytes(), second.read_bytes())
            data = json.loads(first.read_text(encoding="utf-8"))
            self.assertEqual(
                data["purpose"],
                "SYNTHETIC_PARTIAL_OBSERVATIONS_NOT_VALIDATED_SENSORS",
            )
            self.assertEqual(len(data["screening"]), 4)
            self.assertEqual(data["observations"]["total_grid_samples"], 33**2)
            self.assertGreater(data["observations"]["coverage_fraction"], 0)
            self.assertLess(data["observations"]["coverage_fraction"], 1)
            self.assertEqual(
                {x["mode"] for x in data["screening"]},
                {"rigid", "suspended"},
            )

    def test_full_observation_flat_synthetic_data_passes_screening(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "flat.json"
            run = self.run_cli(
                "--cells", "32", "--size-m", "8", "--count", "0",
                "--fov-deg", "360", "--range-m", "10",
                "--noise-sigma-m", "0", "--dropout", "0",
                "--mode", "rigid", "--headings", "0",
                "--output", str(path),
            )
            self.assertEqual(run.returncode, 0, msg=run.stderr)
            data = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(data["screening"][0]["status"], "safe")
            self.assertEqual(
                data["observations"]["measured_grid_samples"],
                data["observations"]["total_grid_samples"],
            )

    def test_all_dropout_means_unknown_not_safe(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "unknown.json"
            run = self.run_cli(
                "--cells", "32", "--size-m", "8", "--count", "0",
                "--fov-deg", "360", "--range-m", "10",
                "--noise-sigma-m", "0", "--dropout", "1",
                "--mode", "both", "--headings", "0",
                "--output", str(path),
            )
            self.assertEqual(run.returncode, 0, msg=run.stderr)
            data = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(data["observations"]["measured_grid_samples"], 0)
            self.assertEqual(
                [x["status"] for x in data["screening"]],
                ["unknown", "unknown"],
            )

    def test_invalid_first_basin_is_error_without_output(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "missing.json"
            run = self.run_cli(
                "--cells", "32", "--count", "0", "--first-basin",
                "--output", str(path),
            )
            self.assertNotEqual(run.returncode, 0)
            self.assertIn("--first-basin requires --count > 0", run.stderr)
            self.assertFalse(path.exists())


if __name__ == "__main__":
    unittest.main()
