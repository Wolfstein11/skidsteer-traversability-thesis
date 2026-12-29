"""CLI reproducibility and evidence isolation (no ROS 2)."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/compare_trajectories.py"


class CompareTrajectoriesCliTests(unittest.TestCase):
    def run_cli(self, *args):
        return subprocess.run(
            [sys.executable, str(SCRIPT), *args],
            cwd=ROOT, text=True, capture_output=True,
        )

    def test_fixed_map_routed_comparison_and_reproducibility(self):
        with tempfile.TemporaryDirectory() as folder:
            a, b = (Path(folder)/n for n in ("a.json", "b.json"))
            args = (
                "--cells", "64", "--mode", "rigid",
                "--dropout", "0", "--noise-sigma-m", "0",
                "--k-sigma", "0", "--step-m", ".15",
                "--heading-step-deg", "20",
                "--corner-step-m", ".18",
            )
            for path in (a, b):
                p = self.run_cli(*args, "--output", str(path))
                self.assertEqual(p.returncode, 0, p.stderr)
                self.assertIn("NOT a validated planner", p.stdout)
            self.assertEqual(a.read_bytes(), b.read_bytes())
            obj = json.loads(a.read_text(encoding="utf8"))
            self.assertIsNone(obj["recommendation"])
            self.assertTrue(obj["scenario"]["ground_truth_not_passed_to_evaluator"])
            self.assertEqual(
                obj["observations"]["observed_cells"],
                obj["observations"]["total_cells"],
            )
            self.assertEqual([r["name"] for r in obj["results"]],
                             ["direct", "north_detour"])
            direct, detour = obj["results"]
            self.assertEqual(direct["status"], "unsafe")
            self.assertEqual(detour["status"], "safe")
            self.assertLess(direct["distance_m"], detour["distance_m"])
            self.assertNotIn("samples", direct)
            self.assertNotIn("samples", detour)


    def test_resolution_can_change_geometric_classification(self):
        # The same real-parameter synthetic basin is sampled through two
        # heightmaps. Smoothing at coarse resolution can hide a hazard.
        with tempfile.TemporaryDirectory() as folder:
            outputs = []
            for cells in ("32", "64"):
                path = Path(folder) / f"c{cells}.json"
                proc = self.run_cli(
                    "--cells", cells, "--mode", "rigid",
                    "--dropout", "0", "--noise-sigma-m", "0",
                    "--k-sigma", "0", "--step-m", ".15",
                    "--heading-step-deg", "20",
                    "--corner-step-m", ".18",
                    "--output", str(path),
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                outputs.append(json.loads(path.read_text(encoding="utf8")))
            self.assertEqual(outputs[0]["results"][0]["status"], "safe")
            self.assertEqual(outputs[1]["results"][0]["status"], "unsafe")
            self.assertEqual(
                outputs[0]["scenario"]["basin"],
                outputs[1]["scenario"]["basin"],
            )
            self.assertEqual(
                outputs[0]["evaluation_settings"]["sampling"],
                outputs[1]["evaluation_settings"]["sampling"],
            )

    def test_no_observations_never_recommended(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"all_unknown.json"
            p = self.run_cli(
                "--cells", "32", "--mode", "both",
                "--dropout", "1", "--step-m", ".15",
                "--heading-step-deg", "20",
                "--corner-step-m", ".18",
                "--output", str(path),
            )
            self.assertEqual(p.returncode, 0, p.stderr)
            obj = json.loads(path.read_text(encoding="utf8"))
            self.assertIsNone(obj["recommendation"])
            self.assertEqual(len(obj["results"]), 4)
            self.assertTrue(all(r["status"] == "unknown" for r in obj["results"]))
            self.assertTrue(all(r["status_counts"]["unsafe"] == 0
                                for r in obj["results"]))

    def test_optional_poses_preserve_report_summary(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"poses.json"
            p = self.run_cli(
                "--cells", "32", "--mode", "rigid",
                "--dropout", "0", "--noise-sigma-m", "0",
                "--k-sigma", "0", "--step-m", ".2",
                "--heading-step-deg", "30",
                "--corner-step-m", ".2",
                "--include-poses", "--output", str(path),
            )
            self.assertEqual(p.returncode, 0, p.stderr)
            for result in json.loads(path.read_text(encoding="utf8"))["results"]:
                self.assertEqual(len(result["samples"]), result["sample_count"])
                self.assertEqual(sum(result["status_counts"].values()),
                                 result["sample_count"])

    def test_invalid_sampling_rejected_without_output(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"invalid.json"
            p = self.run_cli(
                "--step-m", "0", "--output", str(path),
            )
            self.assertNotEqual(p.returncode, 0)
            self.assertIn("sampling limits", p.stderr)
            self.assertFalse(path.exists())


if __name__ == "__main__":
    unittest.main()
