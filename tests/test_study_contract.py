from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest
import yaml
from PIL import Image

from sins_feas.study import _write_continuous_transitions, _write_matrix
from sins_feas.study_analysis import checkpoint_records, navigation_errors, write_summary
from sins_feas.study_contract import INPUT_FILES, VERSION, conditions, figure_paths, trial_paths
from sins_feas.study_docs import write_run_readmes
from sins_feas.study_report import create_report
from sins_feas.study_validation import evidence_hashes, validate_study
from sins_feas.truth_inspection import HEADERS


@pytest.fixture
def evidence(tmp_path):
    cfg = yaml.safe_load(Path("configs/study.yaml").read_text())
    cfg["sampling"]["imu_hz"] = 4
    cfg["transfer_alignment"]["duration_s"] = 1
    cfg["transfer_alignment"]["mounting_arcmin"] = [11, 22, 33]
    cfg["ballistic"].update(duration_s=1, pure_sins_switches_s=[0.75])
    cfg["errors"]["master"].update(fixed_delay_ms=42, random_delay_ms=[2, 7])
    root = tmp_path

    def dump(path, data):
        target = root / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(data))

    (root / "study_config.yaml").write_text(yaml.safe_dump(cfg))
    dump("run_metadata.json", {"schema_version": VERSION, "effective_runs": 2,
         "base_seed": cfg["study"]["base_seed"], "source_hashes": {}, "lock_sha256": "test",
         "git_commit": "test", "dirty": True, "python": "test", "platform": "test", "packages": "test", "overrides": {}})
    _write_matrix(root, cfg, 2, cfg["study"]["base_seed"])

    def numeric(path, header, size):
        data = np.zeros((size, len(header.split("\t"))))
        data[:, header.split("\t").index("time_s")] = np.arange(1, size + 1) / 4
        target = root / path
        target.parent.mkdir(parents=True, exist_ok=True)
        np.savetxt(target, data, delimiter="\t", header=header, comments="")

    for maneuver in cfg["transfer_alignment"]["maneuvers"]:
        for name, header in HEADERS.items():
            numeric(f"truth/{maneuver}/{name}", header, 8)
        dump(f"truth/{maneuver}/metadata.json", {})
        dump(f"truth/{maneuver}/inspect_truth.ipynb", {})
    for case in conditions(cfg, 2):
        histories = []
        for i, trial in enumerate(trial_paths(case)):
            size = 4 if case["phase"] == "transfer" else 8
            for name in INPUT_FILES:
                header = HEADERS.get(name, HEADERS.get(name.replace("input", "truth")))
                if name == "input_gnss.tsv":
                    header += ("\th_dop\tv_dop\tp_dop\tsatellites"
                               "\tposition_flag\tpulse_flag\tdata_flag")
                numeric(f"{trial}/inputs/{name}", header, size)
            folder = root / trial
            (folder / "outputs").mkdir()
            header = HEADERS["truth_avp.tsv"] + "\tphase\tcommand_code\n"
            lines = []
            for row in range(size):
                phase = ("alignment" if row < 4 else "alignment_end" if row == 4 else
                         "sins" if case["switch_s"] is not None and row >= 6 else "integrated")
                command = 3 if phase == "sins" else 4 if phase == "integrated" else 1
                lines.append("\t".join(["0"] * 9 + [str((row + 1) / 4), phase, str(command)]))
            (folder / "outputs/navigation.tsv").write_text(header + "\n".join(lines) + "\n")
            history = navigation_errors(folder / "outputs/navigation.tsv",
                                        folder / "inputs/truth_avp.tsv", folder / "errors.tsv")
            histories.append(history)
            options = case["options"]
            dump(f"{trial}/manifest.json", {"status": "completed", "seed": case["seeds"][i],
                 "phase": case["phase"], "switch_s": case["switch_s"], "condition": case,
                 "error_draws": {"seed": case["seeds"][i], "mode": case["mode"],
                                  "mounting_arcmin": [11, 22, 33], "master_delay_ms": (
                                      3 if options.get("random_delay") else
                                      42 if options.get("fixed_delay") else 0)}})
            (folder / "config_snapshot.yaml").write_text(yaml.safe_dump(cfg))
            (folder / "driver.conf").write_text("fixture")
            (folder / "run.log").write_text("fixture")
            dump(f"{trial}/state_diagnostics.json", {})
            if case["phase"] == "continuous":
                nav = np.genfromtxt(folder / "outputs/navigation.tsv", names=True,
                                    delimiter="\t", dtype=None, encoding="utf-8")
                _write_continuous_transitions(folder, nav, cfg, case["switch_s"])
        if case["mode"] == "random":
            write_summary(root / case["path"], checkpoint_records(histories, case["checkpoints"]))
        if case["path"].startswith("observability/"):
            dump(case["path"] + "/gramian.json", {"rank": 1, "condition_number": float("inf"),
                 "singular_values": [1, 0], "normalized_gramian": [[1]], "final_covariance_diagonal": [1]})
            dump(case["path"] + "/attitude_convergence.json", [
                {"component": c, "final_error_arcmin": 0} for c in ("pitch", "roll", "yaw")])
        for path in figure_paths(case):
            Image.new("RGB", (20, 20)).save(root / path)
    dump("capability_matrix.json", {
        "gyro_range": {"requirement_dps": 200, "observed_peak_dps": 1, "within_range": True},
        "accelerometer_range": {"requirement_g": 15, "observed_peak_g": 1, "within_range": True},
        "bandwidth": {"configured_sample_rate_hz": 4}})
    write_run_readmes(root, cfg, 2)
    create_report(root, cfg, 2)
    dump("evidence_hashes.json", evidence_hashes(root))
    return root


def test_complete_evidence_and_stable_report(evidence):
    result = validate_study(evidence)
    assert result["passed"], result
    report = evidence / "report/report.md"
    before = report.read_bytes()
    cfg = yaml.safe_load((evidence / "study_config.yaml").read_text())
    create_report(evidence, cfg, 2)
    assert report.read_bytes() == before
    single = (evidence / "transfer_alignment/fixed/README.md").read_text()
    random = (evidence / "transfer_alignment/random_delay/README.md").read_text()
    assert "summary.json" not in single
    assert "trial_*/manifest.json" in random
    assert "42" in single and "[11, 22, 33]" in single
    assert "1.75 s" in (evidence / "navigation/switch_0.75s/README.md").read_text()


@pytest.mark.parametrize("fault", ["condition", "image", "count", "failed", "seed", "link", "stats"])
def test_corruption_reports_specific_evidence(evidence, fault):
    manifest = evidence / "transfer_alignment/random_delay/trial_01/manifest.json"
    if fault in ("failed", "seed"):
        data = json.loads(manifest.read_text())
        data["status" if fault == "failed" else "seed"] = "failed" if fault == "failed" else 7
        manifest.write_text(json.dumps(data))
    elif fault == "condition":
        (evidence / "observability/uniform/manifest.json").unlink()
    elif fault == "image":
        (evidence / "observability/uniform/gramian.png").unlink()
    elif fault == "count":
        path = evidence / "run_metadata.json"
        data = json.loads(path.read_text())
        data["effective_runs"] = 3
        path.write_text(json.dumps(data))
    elif fault == "link":
        with (evidence / "README.md").open("a") as stream:
            stream.write("\n[broken](missing.png)\n")
    else:
        path = evidence / "transfer_alignment/random_delay/summary.json"
        data = json.loads(path.read_text())
        data[0]["abs_mean"] = 9
        path.write_text(json.dumps(data))
    result = validate_study(evidence)
    assert not result["passed"]
    assert all(item["path"] and item["reason"] for item in result["errors"])


def test_legacy_validation_is_read_only(tmp_path):
    assert not validate_study(tmp_path)["passed"]
    assert not list(tmp_path.iterdir())


def test_report_structure_and_figure_inventory_baseline(evidence):
    import re

    content = (evidence / "report/report.md").read_text()
    actual = {
        "headings": [line for line in content.splitlines()
                     if line.startswith(("## ", "### "))],
        "figures": re.findall(r"!\[[^\]]+\]\(([^)]+)\)", content),
    }
    baseline = json.loads(Path("tests/baselines/study_report_structure.json").read_text())
    assert actual == baseline


@pytest.mark.parametrize(("relative", "reason"), [
    ("observability/uniform/gramian.png", "cannot identify image"),
    ("navigation/README.md", "README differs"),
    ("report/report.md", "report structure/captions/numbers differ"),
])
def test_presentation_corruption_is_detected(evidence, relative, reason):
    path = evidence / relative
    if path.suffix == ".png":
        path.write_bytes(b"not a PNG")
    elif path.name == "README.md":
        path.write_text("# Incomplete\n\n| placeholder |\n")
    else:
        path.write_text(path.read_text().replace("表 1 比较量程要求", "删除了说明"))
    result = validate_study(evidence)
    assert any(item["path"] == relative and reason in item["reason"] for item in result["errors"])
