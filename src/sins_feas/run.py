"""Write reproducible, immutable-by-name generation runs."""

from __future__ import annotations

import csv
import math
import uuid
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np

from .config import SCHEMA_PATH, load_config
from .generation import (
    MODEL_VERSION,
    SEED_VERSION,
    TARGET_UNIT,
    TrialFailure,
    derive_seed,
    generate_trajectories,
    generate_trial,
    source_applies,
)
from .observation_plots import (
    PLOT_LABELS,
    observation_series,
    render_observation_browser,
    render_observation_plot,
)
from .progress import Progress
from .run_artifacts import (
    _sha,
    _write_index,
    _write_json,
    check_generation_integrity,
    plot_artifact,
    trial_specs,
)
from .trajectory import expand_segments
from .truth_plots import render_truth_browser, render_truth_plot


def _segment_table(path: Path, trajectory: dict[str, Any], imu_hz: int) -> int:
    """Write the source-segment to expanded-row and global-sample mapping."""
    fields = ("stage_id", "stage_name", "source_segment", "source_type", "expanded_row",
              "expanded_type", "first_sample", "last_sample", "start_s", "end_s",
              "initial_speed_mps")
    prefix: list[dict[str, Any]] = []
    speed = math.dist(trajectory["initial"]["velocity_enu_mps"], [0, 0, 0])
    sample = 0
    expanded = 0
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for stage_id, stage in enumerate(trajectory["stages"], start=1):
            for source_index, segment in enumerate(stage["segments"], start=1):
                previous = expanded
                prefix.append(segment)
                rows = expand_segments(prefix, speed)
                for row in rows[previous:]:
                    expanded += 1
                    count = round(row.duration * imu_hz)
                    first = sample + 1 if count else ""
                    writer.writerow({"stage_id": stage_id, "stage_name": stage["id"],
                                     "source_segment": source_index,
                                     "source_type": segment["type"],
                                     "expanded_row": expanded, "expanded_type": row.kind,
                                     "first_sample": first,
                                     "last_sample": sample + count if count else "",
                                     "start_s": sample / imu_hz,
                                     "end_s": (sample + count) / imu_hz,
                                     "initial_speed_mps": row.initial_speed})
                    sample += count
    return sample


def _attempt_seeds(config: dict[str, Any], instance_id: str, experiment: str,
                   number: int) -> dict[str, int]:
    if experiment != "monte_carlo":
        return {}
    result = {}
    instance = config["instances"][instance_id]
    for source_id, source in sorted(instance["errors"].items()):
        if not source_applies(instance, source):
            continue
        for model in sorted(source["models"], key=lambda item: item["id"]):
            for component in range(len(source["typical"])):
                axis = source["axis"]
                result[f"{source_id}/{model['id']}/{axis}/{component}/"
                       f"{number if axis == 't' else 'all'}"] = derive_seed(
                           config["simulation"]["base_seed"], instance_id, source_id,
                           model["id"], component, axis, number if axis == "t" else None)
    return result


def trial_directory(root: Path, instance: str, experiment: str, number: int) -> Path:
    """Single path contract for generated and navigation trial artifacts."""
    directory = root / "cases" / instance / experiment
    return directory / f"{number:04d}" if experiment == "monte_carlo" else directory


def generate_run(config_path: str | Path, output_root: str | Path = "runs", *,
                 run_name: str | None = None, progress: Progress | None = None) -> Path:
    """Generate all YAML-enabled experiments in a new directory, retaining failures."""
    path = Path(config_path)
    config = load_config(path)
    selected_instances = list(config["instances"])
    progress = progress or Progress()
    progress.stage("Trajectory generation", len(config["trajectories"]))
    truths = generate_trajectories(config)
    for _ in truths:
        progress.advance()
    root = Path(output_root) / config["simulation"]["id"]
    root.mkdir(parents=True, exist_ok=True)
    name = run_name or (datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ") + "_" +
                        uuid.uuid4().hex[:8])
    if Path(name).name != name or name in {".", ".."}:
        raise ValueError("run_name must be a directory name")
    directory = root / name
    directory.mkdir(exist_ok=False)
    source_files = [Path(__file__), Path(__file__).with_name("generation.py"),
                    Path(__file__).with_name("trajectory.py"),
                    Path(__file__).with_name("slave_imu.py"),
                    Path(__file__).with_name("geodesy.py"),
                    Path(__file__).with_name("config.py"),
                    Path(__file__).with_name("truth_plots.py"),
                    Path(__file__).with_name("observation_plots.py"),
                    Path(__file__).with_name("browser_ui.py"),
                    Path(__file__).with_name("run_artifacts.py"),
                    Path(__file__).with_name("progress.py")]
    metadata = {"artifact_version": "simulation-artifacts-v3", "command": "generate",
                "status": "running", "simulation": config["simulation"]["id"],
                "config_sha256": _sha(path), "schema_sha256": _sha(SCHEMA_PATH),
                "source_sha256": {item.name: _sha(item) for item in source_files},
                "seed_version": SEED_VERSION, "model_version": MODEL_VERSION,
                "rng": f"numpy.PCG64/{np.__version__}",
                "base_seed": config["simulation"]["base_seed"],
                "units": {"imu": "RFU rad and m/s increments; time s",
                          "master": "pitch/roll/yaw rad, ENU m/s, BLH rad/rad/m; send time s",
                          "gnss": "ENU m/s, BLH rad/rad/m; send time s",
                          "error_targets": TARGET_UNIT},
                "conclusion_scope": "generated truth and physical observations only; no navigation health or engineering accuracy claim",
                "selection": {"instances": selected_instances,
                              "experiments": ("zero", "typical", "monte_carlo")},
                "trajectories": {}, "trials": [], "cases": {}}
    (directory / "config.yaml").write_bytes(path.read_bytes())
    _write_json(directory / "config.normalized.json", config)
    metadata["normalized_config_sha256"] = _sha(directory / "config.normalized.json")
    progress.stage("Trajectory artifacts and plots", len(truths) * 4)
    for name, truth in truths.items():
        trajectory_dir = directory / "trajectories" / name
        trajectory_dir.mkdir(parents=True)
        file = f"trajectories/{name}/truth.npz"
        segment_file = f"trajectories/{name}/segments.csv"
        summary_file = f"trajectories/{name}/summary.json"
        np.savez_compressed(directory / file, imu=truth.imu, avp=truth.avp,
                            stage_id=truth.stage_id, segment_id=truth.segment_id)
        mapped_samples = _segment_table(directory / segment_file,
                                        config["trajectories"][name], truth.imu_hz)
        if mapped_samples != len(truth.imu):
            raise ValueError(f"trajectory {name}: segment table count mismatch")
        _write_json(directory / summary_file, {"trajectory": name, "imu_hz": truth.imu_hz,
                                               "imu_samples": len(truth.imu),
                                               "truth_samples": len(truth.avp),
                                               "stage_names": truth.stage_names,
                                               "final_time_s": float(truth.avp[-1, 9]),
                                               "columns": {"imu": "dtheta_RFU_rad[3], dv_RFU_mps[3], time_s",
                                                           "avp": "pitch_roll_yaw_rad[3], velocity_ENU_mps[3], lat_lon_rad[2], alt_m, time_s"}})
        metadata["trajectories"][name] = {"file": file, "sha256": _sha(directory / file),
                                          "segments": segment_file,
                                          "segments_sha256": _sha(directory / segment_file),
                                          "summary": summary_file,
                                          "summary_sha256": _sha(directory / summary_file),
                                          "imu_samples": len(truth.imu),
                                          "truth_samples": len(truth.avp),
                                          "stage_names": truth.stage_names,
                                          "final_time_s": float(truth.avp[-1, 9]),
                                          "plots": {}}
        progress.advance()
        for kind in ("avp_overview", "imu_overview"):
            plot_file = f"trajectories/{name}/plots/{kind}.png"
            metadata["trajectories"][name]["plots"][kind] = plot_artifact(
                directory, plot_file, render_truth_plot,
                directory / file, directory / segment_file, kind)
            progress.advance()
        browser_file = f"trajectories/{name}/interactive.html"
        metadata["trajectories"][name]["interactive"] = plot_artifact(
            directory, browser_file, render_truth_browser,
            name, directory / file, directory / segment_file)
        progress.advance()
    specs = trial_specs(config)
    progress.stage("Observation trials", len(specs))
    _write_json(directory / "manifest.json", metadata)
    for instance_id, experiment, number in specs:
        instance = config["instances"][instance_id]
        trial_dir = trial_directory(directory, instance_id, experiment, number)
        trial_dir.mkdir(parents=True)
        relative = trial_dir.relative_to(directory).as_posix()
        record_file = f"{relative}/record.json"
        record: dict[str, Any] = {"instance": instance_id, "experiment": experiment,
                                  "number": number,
                                  "trajectory": instance["trajectory"],
                                  "seeds": _attempt_seeds(config, instance_id,
                                                          experiment, number),
                                  "unconsumed_targets": [],
                                  "units": TARGET_UNIT}
        try:
            trial = generate_trial(config, truths, instance_id, experiment, number)
            file = f"{relative}/observations.npz"
            error_file = f"{relative}/errors.npz"
            np.savez_compressed(directory / file, imu=trial.imu, master=trial.master,
                                master_valid=trial.master_valid,
                                master_read_time=trial.master_read_time,
                                gnss=trial.gnss, gnss_valid=trial.gnss_valid)
            errors = {f"error_{key.replace('.', '_')}": value
                      for key, value in trial.target_values.items()}
            errors.update({f"source_{key}": value
                           for key, value in trial.source_values.items()})
            errors["flexure_rate_arcmin_s"] = trial.flexure_rate
            np.savez_compressed(directory / error_file, **errors)
            record.update(status="complete", file=file, sha256=_sha(directory / file),
                          error_file=error_file,
                          error_sha256=_sha(directory / error_file),
                          imu_samples=len(trial.imu),
                          master_planned=int(np.isfinite(trial.master_read_time).sum()),
                          master_valid=int(trial.master_valid.sum()),
                          gnss_valid=int(trial.gnss_valid.sum()),
                          n_models=trial.n_models, n_sources=trial.n_sources,
                          n_targets=trial.n_targets)
        except (ValueError, FloatingPointError, OverflowError) as exc:
            record.update(status="failed", error=f"{type(exc).__name__}: {exc}")
            if isinstance(exc, TrialFailure):
                record.update(n_models=exc.n_models, n_sources=exc.n_sources,
                              n_targets=exc.n_targets)
        _write_json(directory / record_file, record)
        metadata["trials"].append({"manifest": record_file, "status": record["status"],
                                   "sha256": _sha(directory / record_file),
                                   "instance": instance_id, "experiment": experiment,
                                   "number": number, "file": record.get("file"),
                                   "error_file": record.get("error_file"),
                                   "error": record.get("error")})
        _write_json(directory / "manifest.json", metadata)
        progress.advance()
    progress.stage("Observation plots", len(selected_instances) * (len(PLOT_LABELS) + 1))
    for instance_id in selected_instances:
        trajectory_id = config["instances"][instance_id]["trajectory"]
        trajectory = metadata["trajectories"][trajectory_id]
        saved = [(item["experiment"], item["number"], directory / item["file"])
                 for item in metadata["trials"]
                 if item["instance"] == instance_id and item["status"] == "complete"]
        case: dict[str, Any] = {"trajectory": trajectory_id, "plots": {},
                                "status": "complete" if saved else "no_data"}
        if not saved:
            case["reason"] = "no successful observation trials"
            case["interactive"] = {"status": "no_data", "file": None, "sha256": None,
                                   "reason": case["reason"]}
        metadata["cases"][instance_id] = case
        if not saved:
            for _ in range(len(PLOT_LABELS) + 1):
                progress.advance()
            continue
        with np.load(directory / trajectory["file"]) as truth_arrays:
            origin = truth_arrays["avp"][0, 6:9]
        series = [(f"{experiment} #{number:04d}", observation_series(file, origin))
                  for experiment, number, file in saved]
        for kind in PLOT_LABELS:
            plot_file = f"cases/{instance_id}/plots/input/{kind}.png"
            case["plots"][kind] = plot_artifact(
                directory, plot_file, render_observation_plot,
                kind, series, directory / trajectory["segments"], trajectory["final_time_s"])
            if case["plots"][kind]["status"] == "failed":
                case["status"] = "failed"
            progress.advance()
        browser_file = f"cases/{instance_id}/interactive.html"
        case["interactive"] = plot_artifact(
            directory, browser_file, render_observation_browser,
            instance_id, series, directory / trajectory["segments"],
            trajectory["final_time_s"])
        if case["interactive"]["status"] == "failed":
            case["status"] = "failed"
        progress.advance()
        _write_json(directory / "manifest.json", metadata)
    plot_failures = any(item["interactive"]["status"] == "failed"
                        for item in metadata["trajectories"].values()) or any(
                            plot["status"] == "failed"
                        for item in metadata["trajectories"].values()
                        for plot in item["plots"].values()) or any(
                            case["status"] == "failed" for case in metadata["cases"].values())
    metadata["status"] = "complete_with_failures" if plot_failures or any(
        item["status"] == "failed" for item in metadata["trials"]) else "complete"
    metadata["integrity"] = check_generation_integrity(directory, metadata, config, len(truths))
    _write_index(directory / "index.md", metadata, config)
    metadata["index"] = {"file": "index.md", "sha256": _sha(directory / "index.md")}
    _write_json(directory / "manifest.json", metadata)
    return directory
