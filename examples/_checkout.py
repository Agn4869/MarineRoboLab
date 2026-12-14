"""Expose the sibling source packages for direct checkout examples."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "src" / "simulation"


def activate():
    paths = [ROOT / "src", SIM, ROOT / "src" / "rl"]
    sys.path[:0] = [str(path) for path in paths if str(path) not in sys.path]
