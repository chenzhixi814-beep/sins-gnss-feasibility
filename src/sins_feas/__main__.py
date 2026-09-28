"""Generate physical observations or generate and execute native navigation."""

from __future__ import annotations

import argparse

from .navigation import DEFAULT_JOBS, navigate_run
from .progress import Progress
from .run import generate_run


def positive_jobs(value: str) -> int:
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError("jobs must be positive")
    return number


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m sins_feas")
    commands = parser.add_subparsers(dest="command", required=True)
    for name, help_text in (("generate", "generate truth and physical observations"),
                            ("navigate", "generate observations and run native navigation")):
        command = commands.add_parser(name, help=help_text)
        command.add_argument("config", nargs="?", default="configs/simulation.yaml")
        command.add_argument("--output-root", default="runs")
        command.add_argument("--run-name")
        if name == "navigate":
            command.add_argument("--jobs", type=positive_jobs, default=DEFAULT_JOBS)
    args = parser.parse_args()
    if args.command == "generate":
        print(generate_run(args.config, args.output_root, run_name=args.run_name,
                           progress=Progress(True)))
    else:
        print(navigate_run(args.config, args.output_root, run_name=args.run_name,
                           jobs=args.jobs, progress=Progress(True)))


if __name__ == "__main__":
    main()
