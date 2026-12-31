"""Compatibility entry point for asv/path_following/compare_pid_gains.py."""
from pathlib import Path
from runpy import run_path

if __name__ == "__main__":
    run_path(str(Path(__file__).resolve().parent / "asv/path_following/compare_pid_gains.py"), run_name="__main__")
