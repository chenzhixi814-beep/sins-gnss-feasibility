"""One continuous, zero-error transfer-alignment to navigation verification."""

from __future__ import annotations

import json
import subprocess
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from .navigation_notebook import write_navigation_notebook
from .pipeline import PROJECT_ROOT, algorithm_hashes, build_driver
from .study import _driver_configuration, load_study_config
from .study_model import GeneratedInputs, complete_truth, generate_inputs, save_inputs
from .truth_inspection import save_complete_truth

MANEUVER = "accel_decel_wing_rock"


def validate_inputs(directory: Path, generated: GeneratedInputs, hz: int) -> None:
    """Check the files the driver will read, including their complete truth mapping."""
    expected = {
        "truth_imu.tsv": generated.truth_imu,
        "truth_avp.tsv": generated.truth_avp,
        "truth_gnss.tsv": generated.truth_gnss,
        "truth_master.tsv": generated.truth_master,
        "input_imu.tsv": generated.input_imu,
        "input_gnss.tsv": generated.input_gnss,
        "input_master.tsv": generated.input_master,
    }
    count = len(generated.truth_avp)
    expected_time = np.arange(1, count + 1) / hz
    for name, reference in expected.items():
        path = directory / name
        actual = np.loadtxt(path, delimiter="\t", skiprows=1, ndmin=2)
        if actual.shape != reference.shape or len(actual) != count:
            raise ValueError(f"{path}: expected {reference.shape}, got {actual.shape}")
        if not np.all(np.isfinite(actual)):
            raise ValueError(f"{path}: non-finite value")
        time_column = 6 if actual.shape[1] in (7, 14) else 9
        if not np.allclose(actual[:, time_column], expected_time, rtol=0, atol=1e-10):
            raise ValueError(f"{path}: timestamps do not cover the full global timeline")
        if not np.allclose(actual, reference, rtol=0, atol=1e-10):
            raise ValueError(f"{path}: values differ from the generated full truth/input")
    if not np.array_equal(generated.input_master, generated.truth_avp):
        raise ValueError("zero-error master input must equal full AVP truth")
    if not np.array_equal(generated.input_gnss[:, :7], generated.truth_gnss):
        raise ValueError("zero-error GNSS input must equal full GNSS truth")


def phase_transitions(navigation: Path, count: int, hz: int) -> dict[str, Any]:
    data = np.genfromtxt(navigation, delimiter="\t", names=True, dtype=None,
                         encoding="utf-8")
    if len(data) != count:
        raise ValueError(f"navigation output has {len(data)} rows; expected {count}")
    if not np.allclose(data["time_s"], np.arange(1, count + 1) / hz,
                       rtol=0, atol=1e-10):
        raise ValueError("navigation output does not cover the complete global timeline")
    ended = np.flatnonzero(data["phase"] == "alignment_end")
    if len(ended) == 0:
        raise ValueError("driver did not return ALIGNMENT_END")
    end = int(ended[0])
    next_index = end + 1
    if next_index >= count:
        raise ValueError("input ended before integrated navigation could begin")
    if int(data["command_code"][end]) != 1:
        raise ValueError("alignment completion was not returned under alignment command")
    if int(data["command_code"][next_index]) != 4:
        raise ValueError("integrated command was not sent on the next sample")
    if data["phase"][next_index] != "integrated":
        raise ValueError("integrated navigation did not respond on the next sample")
    if np.any(data["command_code"][:next_index] != 1):
        raise ValueError("alignment command switched before ALIGNMENT_END")
    if np.any(data["command_code"][next_index:] != 4):
        raise ValueError("integrated command was not maintained")
    return {
        "alignment_end": {"sample": end + 1, "time_s": float(data["time_s"][end]),
                          "response": str(data["phase"][end]), "command_code": 1},
        "integrated_start": {"sample": next_index + 1,
                             "time_s": float(data["time_s"][next_index]),
                             "response": str(data["phase"][next_index]), "command_code": 4},
        "input_samples": count, "navigation_samples": len(data),
        "first_time_s": float(data["time_s"][0]),
        "last_time_s": float(data["time_s"][-1]),
    }


def verify_injection(config_path: str | Path) -> Path:
    cfg, _ = load_study_config(config_path)
    hz = int(cfg["sampling"]["imu_hz"])
    if hz != 200 or float(cfg["transfer_alignment"]["duration_s"]) != 120 \
            or float(cfg["ballistic"]["duration_s"]) != 350:
        raise ValueError("injection verification requires 200 Hz, 120 s alignment and 350 s navigation")
    root = PROJECT_ROOT / cfg["study"]["output_root"]
    run_dir = root / f"injection_{datetime.now(UTC).strftime('%Y%m%dT%H%M%S.%fZ')}"
    run_dir.mkdir(parents=True, exist_ok=False)
    (run_dir / "outputs").mkdir()
    (run_dir / "config_snapshot.yaml").write_text(
        yaml.safe_dump({key: value for key, value in cfg.items() if not key.startswith("_")},
                       allow_unicode=True, sort_keys=False), encoding="utf-8")
    before = algorithm_hashes()
    imu, truth, boundary = complete_truth(cfg, MANEUVER)
    count = 470 * hz
    if boundary != 120 * hz or len(truth) != count or len(imu) != count:
        raise ValueError("generated truth does not contain the expected 94,000 samples")
    truth_dir = run_dir / "truth" / MANEUVER
    save_complete_truth(truth_dir, cfg, MANEUVER, imu, truth, boundary)
    generated = generate_inputs(imu, truth, cfg, 0, "zero", use_inertial=False)
    input_dir = run_dir / "inputs"
    save_inputs(input_dir, generated, truth_dir)
    (run_dir / "input_metadata.json").write_text(
        json.dumps(generated.metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    validate_inputs(input_dir, generated, hz)
    driver_text = _driver_configuration(cfg, run_dir, generated, "transfer", None)
    driver_text += f"require_alignment_end=1\nexpected_samples={count}\n"
    (run_dir / "driver.conf").write_text(driver_text, encoding="utf-8")
    driver = build_driver()
    process = subprocess.run([str(driver), str(run_dir / "driver.conf")], text=True,
                             capture_output=True, check=False)
    (run_dir / "run.log").write_text(process.stdout + process.stderr, encoding="utf-8")
    if process.returncode:
        raise RuntimeError(f"navigation driver failed ({process.returncode}); see {run_dir / 'run.log'}")
    transitions = phase_transitions(run_dir / "outputs" / "navigation.tsv", count, hz)
    (run_dir / "phase_transitions.json").write_text(
        json.dumps(transitions, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    write_navigation_notebook(run_dir)
    after = algorithm_hashes()
    manifest = {"created_utc": datetime.now(UTC).isoformat(), "maneuver": MANEUVER,
                "algorithm_hashes_before": before, "algorithm_hashes_after": after,
                "algorithm_unchanged": before == after, "verification": transitions}
    (run_dir / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    if before != after:
        raise RuntimeError("algorithm sources changed during injection verification")
    return run_dir
