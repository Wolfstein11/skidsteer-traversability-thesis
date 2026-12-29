"""Generate deterministic terrain from repository root or any working directory."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from traversability_core.terrain import main


if __name__ == "__main__":
    raise SystemExit(main())
