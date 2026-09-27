"""Command-line entry point for physical data generation."""

from __future__ import annotations

import argparse

from .run import generate_run


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m sins_feas")
    commands = parser.add_subparsers(dest="command", required=True)
    generate = commands.add_parser("generate", help="generate truth and physical observations")
    generate.add_argument("config", nargs="?", default="configs/simulation.yaml")
    generate.add_argument("--output-root", default="runs")
    generate.add_argument("--instance", action="append", dest="instances")
    generate.add_argument("--experiment", choices=("zero", "typical", "monte_carlo"),
                          action="append", dest="experiments")
    generate.add_argument("--mc-runs", type=int)
    generate.add_argument("--run-name")
    args = parser.parse_args()
    if args.command == "generate":
        print(generate_run(args.config, args.output_root, instances=args.instances,
                           experiments=args.experiments, mc_runs=args.mc_runs,
                           run_name=args.run_name))


if __name__ == "__main__":
    main()
