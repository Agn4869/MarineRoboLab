"""Route task-specific arguments without rewriting sys.argv."""
import argparse

from .registry import list_tasks, task


def main(argv=None):
    parser = argparse.ArgumentParser(prog="marinerobolab")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("list-envs", help="list installed task plugins")
    for command in ("train", "play"):
        sub = commands.add_parser(command)
        sub.add_argument("task_id")
        sub.add_argument("options", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    if args.command == "list-envs":
        print("\n".join(list_tasks()) or "No tasks installed. Install a task plugin.")
        return
    try:
        spec = task(args.task_id)
    except (LookupError, ValueError, TypeError, ImportError) as error:
        parser.error(str(error))
    run = getattr(spec, args.command)
    if run is None:
        parser.error(f"{args.task_id} does not support {args.command}")
    run(args.options)
