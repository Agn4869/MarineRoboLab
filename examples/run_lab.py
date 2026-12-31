"""Source checkout launcher. Installed task plugins remain available."""
import os
import subprocess
import sys

from _checkout import ROOT, SIM, activate

activate()
import marinerobolab as lab
from marinerobolab.cli import main as cli

# Offline demos only. Keep scripts with network side effects out of this list.
DEMOS = {name: SIM / "examples" / (name + ".py") for name in (
    "bow_wing_auv_maneuvers", "depth_adrc_armsauv", "depth_control_comparison_armsauv",
    "s175_heading_control", "s175_path_following", "s175_stability_monitor",
    "s175_turning_circle", "s175_zigzag", "state_estimation_ekf_armsauv",
)}
DEMOS.update(
    bowwing_suite=SIM / "examples/faheem_bowwing_demo/run_demo.py",
    viewer=ROOT / "viewer/compare.py",
    mini_prediction=ROOT / "examples/mini_prediction.py",
    mini_smoothing=ROOT / "examples/mini_smoothing.py",
    course=ROOT / "examples/asv/path_following/compare_pid_gains.py",
    depth=ROOT / "examples/depth.py",
    pid_speed=ROOT / "examples/pid_speed.py",
)


def main(argv):
    if argv[:1] == ["list-demos"]:
        print("\n".join(sorted(DEMOS)))
    elif argv[:1] == ["demo"]:
        if len(argv) < 2 or argv[1] not in DEMOS:
            raise SystemExit("Choose an offline demo with list-demos")
        # Isolate legacy argparse, plotting state and module search paths.
        env = os.environ.copy()
        env["PYTHONPATH"] = os.pathsep.join(filter(None, [str(SIM), env.get("PYTHONPATH")]))
        return subprocess.call([sys.executable, str(DEMOS[argv[1]]), *argv[2:]], env=env)
    else:
        import armsauv_task
        from marinerobolab.tasks.asv import path_following
        installed = lab.list_tasks()
        for module in (armsauv_task, path_following):
            if module.TASK_ID not in installed:
                lab.register_task(module.TASK_ID, module.TASK)
        return cli(argv)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
