from __future__ import annotations

import argparse
import json
from pathlib import Path

import yaml

from .config import load_config
from .injection import verify_injection
from .pipeline import algorithm_hashes, build_driver, monte_carlo, run_once
from .study import _run_root, load_study_config, run_study
from .study_report import create_report
from .truth_inspection import generate_study_truths


def main() -> None:
    parser = argparse.ArgumentParser(description="SINS/GNSS automatic feasibility toolchain")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("build", help="build the Linux navigation-algorithm driver")
    for name in ("run", "zero"):
        command = sub.add_parser(name, help=f"execute a {name} experiment")
        command.add_argument("config")
        command.add_argument("--seed", type=int)
    mc = sub.add_parser("monte-carlo", help="execute a deterministic seed series")
    mc.add_argument("config")
    mc.add_argument("--runs", type=int)
    study = sub.add_parser("study", help="run the authoritative end-to-end study matrix")
    study.add_argument("config")
    study.add_argument("--runs", type=int, help="override Monte Carlo count for smoke testing")
    truth = sub.add_parser("truth", help="generate four complete truth trajectories for inspection")
    truth.add_argument("config")
    injection = sub.add_parser(
        "verify-injection", help="verify one continuous zero-error injection"
    )
    injection.add_argument("config")
    interface = sub.add_parser(
        "verify-navigation-interface",
        help="verify all alignment and navigation interface combinations",
    )
    interface.add_argument("config")
    fixed = sub.add_parser(
        "verify-fixed-continuous", help="run the deterministic long-duration fixed-error matrix"
    )
    fixed.add_argument("config")
    fixed.add_argument("--runs", type=int, help="override all-error Monte Carlo trial count")
    trajectory = sub.add_parser(
        "generate-trajectory", help="generate AVP and ideal IMU through the PSINS-compatible interface"
    )
    trajectory.add_argument("config")
    trajectory.add_argument("--output", help="explicit new output directory")
    sub.add_parser("analyze-monte-carlo").add_argument("condition_dir")
    sub.add_parser("validate-fixed-continuous").add_argument("run_dir")
    report = sub.add_parser(
        "report", help="rebuild a completed study report without rerunning trials"
    )
    report.add_argument("run_dir")
    for name in ("validate-study", "rebuild-study-docs", "verify-study-repro"):
        sub.add_parser(name).add_argument("run_dir")
    sub.add_parser("hash-algorithm", help="print current algorithm source hashes")
    args = parser.parse_args()
    if args.command == "build":
        print(build_driver())
        return
    if args.command == "hash-algorithm":
        print(json.dumps(algorithm_hashes(), indent=2))
        return
    if args.command == "verify-study-repro":
        from .study_repro import verify_study_repro

        print(verify_study_repro(Path(args.run_dir).resolve()))
        return
    if args.command in ("validate-study", "rebuild-study-docs"):
        from .study_rebuild import rebuild_study_docs
        from .study_validation import validate_study

        root = Path(args.run_dir).resolve()
        result = (
            validate_study(root) if args.command == "validate-study" else rebuild_study_docs(root)
        )
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if not result["passed"]:
            raise SystemExit(1)
        return
    if args.command == "report":
        root = Path(args.run_dir).resolve()
        cfg = yaml.safe_load((root / "study_config.yaml").read_text(encoding="utf-8"))
        matrix = json.loads((root / "simulation_matrix.json").read_text(encoding="utf-8"))
        if (root / "run_metadata.json").is_file():
            from .study_validation import validate_study

            result = validate_study(root, documents=False)
            if not result["passed"]:
                raise ValueError(f"report data validation failed: {result['errors']}")
        print(create_report(root, cfg, int(matrix["navigation"]["runs_per_switch"])))
        return
    if args.command == "verify-injection":
        print(verify_injection(args.config))
        return
    if args.command == "verify-navigation-interface":
        from .navigation_interface import verify_navigation_interface

        print(verify_navigation_interface(args.config))
        return
    if args.command == "verify-fixed-continuous":
        from .fixed_continuous import verify_fixed_continuous

        print(verify_fixed_continuous(args.config, args.runs))
        return
    if args.command == "generate-trajectory":
        from .trajectory_interface import generate_trajectory

        print(generate_trajectory(args.config, args.output))
        return
    if args.command == "analyze-monte-carlo":
        from .monte_carlo import analyze_monte_carlo

        print(json.dumps(analyze_monte_carlo(args.condition_dir), ensure_ascii=False, indent=2))
        return
    if args.command == "validate-fixed-continuous":
        from .fixed_continuous import validate_fixed_directory

        result = validate_fixed_directory(args.run_dir)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if not result["passed"]:
            raise SystemExit(1)
        return
    if args.command == "study":
        print(run_study(args.config, args.runs))
        return
    if args.command == "truth":
        cfg, _ = load_study_config(args.config)
        root = _run_root(cfg)
        root.mkdir(parents=True)
        generate_study_truths(cfg, root)
        print(root / "truth")
        return
    cfg, _ = load_config(args.config)
    if args.command == "monte-carlo":
        path, result = monte_carlo(cfg, args.runs)
        print(f"{path}\npass_rate={result['pass_rate']:.2%}")
    else:
        path, result = run_once(cfg, args.seed)
        print(f"{path}\n{'PASS' if result['passed'] else 'FAIL'}")
        if args.command == "zero" and not result["passed"]:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
