"""CLI integration tests for the ground-truth geometric screening experiment."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "screen_terrain.py"


class ScreeningCliTests(unittest.TestCase):
    def test_cli_writes_reproducible_json_for_both_modes(self):
        with tempfile.TemporaryDirectory() as folder:
            first = Path(folder) / "screen1.json"
            second = Path(folder) / "screen2.json"
            base = [
                sys.executable, str(SCRIPT),
                "--seed", "2026", "--count", "1",
                "--cells", "32", "--size-m", "8",
                "--first-basin", "--headings", "0,45,90",
                "--mode", "both",
            ]
            for output in (first, second):
                result = subprocess.run(
                    [*base, "--output", str(output)],
                    capture_output=True, text=True, check=True,
                    cwd=ROOT,
                )
                self.assertIn("GROUND-TRUTH ORACLE", result.stdout)
            self.assertEqual(first.read_bytes(), second.read_bytes())
            data = json.loads(first.read_text(encoding="utf-8"))
            self.assertEqual(
                data["purpose"], "GROUND_TRUTH_GEOMETRIC_ORACLE_BASELINE_ONLY"
            )
            self.assertEqual(len(data["assessments"]), 6)
            self.assertEqual(
                {item["mode"] for item in data["assessments"]},
                {"rigid", "suspended"},
            )
            self.assertTrue(all(
                item["status"] in ("safe", "unsafe", "unknown")
                for item in data["assessments"]
            ))

    def test_first_basin_requires_one_depression(self):
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder) / "never.json"
            result = subprocess.run(
                [sys.executable, str(SCRIPT), "--count", "0",
                 "--first-basin", "--output", str(output)],
                capture_output=True, text=True, cwd=ROOT,
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("--first-basin requires --count > 0", result.stderr)
            self.assertFalse(output.exists())


if __name__ == "__main__":
    unittest.main()
