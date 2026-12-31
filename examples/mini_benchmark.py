"""Compatibility entry point for asv/path_following/benchmark_controllers.py."""
from pathlib import Path
from runpy import run_path

if __name__ == "__main__":
    run_path(str(Path(__file__).resolve().parent / "asv/path_following/benchmark_controllers.py"), run_name="__main__")
