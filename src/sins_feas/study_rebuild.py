"""Rebuild presentation artifacts without algorithms, sampling, or raw-data writes."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import yaml

from .observability import save_observability
from .study import _plot_algorithm_alignment, _plot_transfer_estimates
from .study_analysis import initialized_error_history, plot_complete_run, plot_nine_panel
from .study_contract import conditions, trial_paths
from .study_docs import write_run_readmes
from .study_report import create_report
from .study_validation import validate_study
from .truth_inspection import _notebook


def rebuild_study_docs(root: Path) -> dict:
    if not (root / "run_metadata.json").is_file():
        raise ValueError("legacy evidence is read-only; missing v2 metadata")
    checked = validate_study(root, documents=False)
    if not checked["passed"]:
        raise ValueError(f"cannot rebuild invalid evidence: {checked['errors']}")
    cfg = yaml.safe_load((root / "study_config.yaml").read_text())
    count = json.loads((root / "run_metadata.json").read_text())["effective_runs"]
    for maneuver in cfg["transfer_alignment"]["maneuvers"]:
        _notebook(root / "truth" / maneuver)
    for case in conditions(cfg, count):
        folder = root / case["path"]
        paths = [root / p for p in trial_paths(case)]
        if case["mode"] == "random":
            histories = [initialized_error_history(p, np.loadtxt(p / "errors.tsv", skiprows=1))
                         for p in paths]
            plot_nine_panel(histories, folder / "all_trials_9panel.png", case["path"])
            if case["phase"] == "transfer":
                _plot_transfer_estimates(paths, folder / "mounting_estimates.png", case["path"],
                                         cfg["transfer_alignment"]["mounting_arcmin"])
        elif case["path"].startswith("observability/"):
            data = json.loads((folder / "gramian.json").read_text())
            truth = np.loadtxt(folder / "inputs/truth_avp.tsv", skiprows=1)
            save_observability(root / "observability", case["maneuver"], truth, data)
            _plot_algorithm_alignment(folder, case["maneuver"])
        else:
            plot_complete_run(folder, case["path"])
    write_run_readmes(root, cfg, count)
    create_report(root, cfg, count)
    return validate_study(root)
