"""Independent representative reruns with fixed, non-negotiable tolerances."""
from __future__ import annotations

import json
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
import yaml

from .pipeline import PROJECT_ROOT, build_driver
from .study import _execute_run
from .study_contract import INPUT_FILES, conditions, trial_paths
from .study_model import complete_truth, generate_inputs
from .study_validation import digest


def verify_study_repro(root: Path) -> Path:
    cfg = yaml.safe_load((root / "study_config.yaml").read_text())
    meta = json.loads((root / "run_metadata.json").read_text())
    for relative, expected in meta["source_hashes"].items():
        if digest(PROJECT_ROOT / relative) != expected:
            raise ValueError(f"source changed since run: {relative}")
    if digest(PROJECT_ROOT / "uv.lock") != meta["lock_sha256"]:
        raise ValueError("dependency lock changed since run")
    destination = root.parent / ("repro_" + datetime.now(UTC).strftime("%Y%m%dT%H%M%S.%fZ"))
    destination.mkdir()
    cases = conditions(cfg, meta["effective_runs"])
    switches = cfg["ballistic"]["pure_sins_switches_s"]
    selected = [c for c in cases if c["path"].startswith("observability/") or c["path"] in (
        "navigation/zero_integrated", f"navigation/fixed_switch_{switches[0]:g}s",
        f"navigation/switch_{switches[0]:g}s")]
    driver = build_driver()
    truths = {}
    results = []
    for case in selected:
        maneuver = case["maneuver"]
        if maneuver not in truths:
            truths[maneuver] = complete_truth(cfg, maneuver)
        imu, truth, boundary = truths[maneuver]
        if case["phase"] == "transfer":
            imu, truth = imu[:boundary], truth[:boundary]
        generated = generate_inputs(imu, truth, cfg, case["seeds"][0], case["mode"], **case["options"])
        relative = trial_paths(case)[0]
        trial, _ = _execute_run(cfg, destination, relative, generated, driver,
                                case["phase"], case["switch_s"], maneuver)
        original = root / relative
        failures = []
        for name in INPUT_FILES:
            if digest(trial / "inputs" / name) != digest(original / "inputs" / name):
                failures.append({"path": f"inputs/{name}", "reason": "input bytes differ"})
        for name in ("outputs/navigation.tsv", "errors.tsv"):
            old = np.genfromtxt(original / name, names=True, delimiter="\t",
                                dtype=None, encoding="utf-8")
            new = np.genfromtxt(trial / name, names=True, delimiter="\t",
                                dtype=None, encoding="utf-8")
            if old.shape != new.shape or old.dtype.names != new.dtype.names:
                failures.append({"path": name, "reason": "table shape/header mismatch"})
                continue
            for field in old.dtype.names:
                numeric = old[field].dtype.kind in "fiu"
                equal = (np.isclose(old[field], new[field], rtol=1e-10, atol=1e-12)
                         if numeric else old[field] == new[field])
                if not np.all(equal):
                    failures.append({"path": name, "column": field,
                                     "mismatched_samples": int(np.count_nonzero(~equal))})
        for name in ("manifest.json", "phase_transitions.json"):
            if name == "phase_transitions.json" and case["phase"] != "continuous":
                continue
            old, new = [json.loads((p / name).read_text()) for p in (original, trial)]
            if name == "manifest.json":
                old, new = old["error_draws"], new["error_draws"]
            if old != new:
                failures.append({"path": name, "reason": "seed/draws/phases differ"})
        results.append({"trial": relative, "passed": not failures, "failures": failures})
    result = {"source_run": str(root), "rtol": 1e-10, "atol": 1e-12,
              "passed": all(r["passed"] for r in results), "trials": results}
    (destination / "reproducibility.json").write_text(json.dumps(result, indent=2))
    if not result["passed"]:
        raise ValueError(f"reproducibility failed; see {destination}/reproducibility.json")
    return destination
