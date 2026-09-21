from __future__ import annotations

import argparse
import json

from .config import load_config
from .pipeline import algorithm_hashes, build_driver, monte_carlo, run_once


def main() -> None:
    parser = argparse.ArgumentParser(description="SINS/GNSS automatic feasibility toolchain")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("build", help="build the Linux navigation-algorithm driver")
    for name in ("run", "zero"):
        command = sub.add_parser(name, help=f"execute a {name} experiment")
        command.add_argument("config"); command.add_argument("--seed", type=int)
    mc = sub.add_parser("monte-carlo", help="execute a deterministic seed series")
    mc.add_argument("config"); mc.add_argument("--runs", type=int)
    sub.add_parser("hash-algorithm", help="print current algorithm source hashes")
    args = parser.parse_args()
    if args.command == "build": print(build_driver()); return
    if args.command == "hash-algorithm": print(json.dumps(algorithm_hashes(), indent=2)); return
    cfg, _ = load_config(args.config)
    if args.command == "monte-carlo":
        path, result = monte_carlo(cfg, args.runs)
        print(f"{path}\npass_rate={result['pass_rate']:.2%}")
    else:
        path, result = run_once(cfg, args.seed)
        print(f"{path}\n{'PASS' if result['passed'] else 'FAIL'}")
        if args.command == "zero" and not result["passed"]: raise SystemExit(1)


if __name__ == "__main__":
    main()
