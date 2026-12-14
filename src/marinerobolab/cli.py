"""Route task-specific arguments without rewriting sys.argv."""
import argparse

from .registry import list_tasks, load_env_cfg, task


def main(argv=None):
    parser = argparse.ArgumentParser(prog="marinerobolab")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("list-envs", help="list installed task plugins")
    commands.add_parser("inspect", help="list environment terms").add_argument("task_id")
    for command in ("train", "play", "benchmark"):
        sub = commands.add_parser(command)
        sub.add_argument("task_id")
        sub.add_argument("options", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    if args.command == "list-envs":
        print("\n".join(list_tasks()) or "No tasks installed. Install a task plugin.")
        return
    try:
        if args.command == "inspect":
            spec = task(args.task_id)
            if spec.description:
                print(spec.description)
                print("commands", ", ".join(k for k in ("train", "play", "benchmark")
                                             if getattr(spec, k) is not None))
                if spec.env_cfg is None:
                    return
            cfg = load_env_cfg(args.task_id)
            for group in ("observations", "actions", "rewards", "terminations"):
                print(group, ", ".join(getattr(cfg, group)) or "(none)")
            return
        spec = task(args.task_id)
    except (LookupError, ValueError, TypeError, ImportError) as error:
        parser.error(str(error))
    run = getattr(spec, args.command)
    if run is None:
        parser.error(f"{args.task_id} does not support {args.command}")
    run(args.options)
