"""Validate configuration, generate observations, or execute native navigation."""

from __future__ import annotations

import argparse
import sys

import yaml
from jsonschema import ValidationError

from .config import load_config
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
    validate = commands.add_parser("validate", help="check a configuration without running it")
    validate.add_argument("config", nargs="?", default="configs/simulation.yaml")
    for name, help_text in (("generate", "generate truth and physical observations"),
                            ("navigate", "generate observations and run native navigation")):
        command = commands.add_parser(name, help=help_text)
        command.add_argument("config", nargs="?", default="configs/simulation.yaml")
        command.add_argument("--output-root", default="runs")
        command.add_argument("--run-name")
        if name == "navigate":
            command.add_argument("--jobs", type=positive_jobs, default=DEFAULT_JOBS)
    args = parser.parse_args()
    if args.command == "validate":
        try:
            load_config(args.config)
        except (OSError, UnicodeError, yaml.YAMLError, ValueError, ValidationError) as error:
            if isinstance(error, ValidationError):
                location = ".".join(str(part) for part in error.absolute_path)
                reason = error.message if error.validator not in {"oneOf", "anyOf"} else (
                    "value does not match any allowed schema"
                )
                if location:
                    reason = f"{location}: {reason}"
            elif isinstance(error, yaml.YAMLError) and hasattr(error, "problem"):
                reason = str(error.problem)
            else:
                reason = str(error)
            print(f"{args.config}: {reason}", file=sys.stderr)
            raise SystemExit(1) from None
        print(f"Configuration validation passed: {args.config}")
    elif args.command == "generate":
        print(generate_run(args.config, args.output_root, run_name=args.run_name,
                           progress=Progress(True)))
    else:
        print(navigate_run(args.config, args.output_root, run_name=args.run_name,
                           jobs=args.jobs, progress=Progress(True)))


if __name__ == "__main__":
    main()
