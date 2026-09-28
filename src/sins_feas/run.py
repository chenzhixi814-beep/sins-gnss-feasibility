"""Write reproducible, immutable-by-name generation runs."""

from __future__ import annotations

import csv
import hashlib
import json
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
)
from .observation_plots import (
    PLOT_LABELS,
    observation_series,
    render_observation_browser,
    render_observation_plot,
)
from .progress import Progress
from .trajectory import expand_segments
from .truth_plots import render_truth_browser, render_truth_plot


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _write_json(path: Path, data: dict[str, Any]) -> None:
    def safe(value: Any) -> Any:
        if isinstance(value, float) and not math.isfinite(value):
            return repr(value)
        if isinstance(value, dict):
            return {key: safe(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [safe(item) for item in value]
        return value

    path.write_text(json.dumps(safe(data), ensure_ascii=False, indent=2, sort_keys=True,
                               allow_nan=False) + "\n", encoding="utf-8")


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


def _write_index(path: Path, metadata: dict[str, Any], config: dict[str, Any]) -> None:
    lines = [f"# {config['simulation']['id']} — 运行结果", "",
             f"状态：{metadata['status']}；完整性：{metadata['integrity']['passed']}", "",
             "## 轨迹", "",
             "| ID | IMU 样本 | 末时刻 s | 阶段 | 数据 | 段边界 | 交互页 | AVP 图 | IMU 图 |",
             "| --- | ---: | ---: | --- | --- | --- | --- | --- | --- | --- |"]
    for name, info in metadata["trajectories"].items():
        plots = info["plots"]
        avp_link = (f"[avp_overview.png]({plots['avp_overview']['file']})"
                    if plots["avp_overview"]["status"] == "complete" else "生成失败")
        imu_link = (f"[imu_overview.png]({plots['imu_overview']['file']})"
                    if plots["imu_overview"]["status"] == "complete" else "生成失败")
        browser = info["interactive"]
        browser_link = (f"[交互式真值查看器]({browser['file']})"
                        if browser["status"] == "complete" else "生成失败")
        lines.append(f"| {name} | {info['imu_samples']} | {info['final_time_s']:.6f} | "
                     f"{', '.join(info['stage_names'])} | [truth.npz]({info['file']}) | "
                     f"[segments.csv]({info['segments']}) | {browser_link} | "
                     f"{avp_link} | {imu_link} |")
    lines += ["", "## 阶段边界", "", "| 轨迹 | 阶段 | 首拍 | 末拍 | 起点 s | 终点 s |",
              "| --- | --- | ---: | ---: | ---: | ---: |"]
    for name, info in metadata["trajectories"].items():
        with (path.parent / info["segments"]).open(encoding="utf-8", newline="") as stream:
            stages: dict[str, dict[str, str]] = {}
            for row in csv.DictReader(stream):
                stage = stages.setdefault(row["stage_name"], row.copy())
                if row["last_sample"]:
                    stage["last_sample"] = row["last_sample"]
                stage["end_s"] = row["end_s"]
            for stage_name, stage in stages.items():
                lines.append(f"| {name} | {stage_name} | {stage['first_sample']} | "
                             f"{stage['last_sample']} | {stage['start_s']} | {stage['end_s']} |")
    lines += ["", "## 工况与误差源", ""]
    for name in metadata["selection"]["instances"]:
        instance = config["instances"][name]
        lines += [f"### {name} → {instance['trajectory']}", "",
                  "| 源 | target | unit | axis | activation |",
                  "| --- | --- | --- | --- | --- |"]
        for source_name, source in instance["errors"].items():
            if source["enabled"]:
                activation = json.dumps(source["activation"], ensure_ascii=False,
                                        separators=(",", ":"))
                lines.append(f"| {source_name} | {source['target']} | {source['unit']} | "
                             f"{source['axis']} | {activation} |")
        lines.append("")
    lines += ["## 试次", "", "| 工况 | 实验 | 编号 | 状态 | 原因 | 记录 | 观测 | 误差 |",
              "| --- | --- | ---: | --- | --- | --- | --- | --- |"]
    for item in metadata["trials"]:
        reason = (item.get("error") or "—").replace("|", "\\|")
        observation = f"[observations.npz]({item['file']})" if item["file"] else "—"
        errors = f"[errors.npz]({item['error_file']})" if item["error_file"] else "—"
        lines.append(f"| {item['instance']} | {item['experiment']} | {item['number']} | "
                     f"{item['status']} | {reason} | [record.json]({item['manifest']}) | "
                     f"{observation} | {errors} |")
    if metadata.get("command") == "navigate":
        lines += ["", "## 导航原始记录（不评定健康或精度）", "",
                  "| 工况 | 实验 | 编号 | 执行状态 | 记录 | 日志 | 结果 |",
                  "| --- | --- | ---: | --- | --- | --- | --- |"]
        for item in metadata["trials"]:
            nav = item["navigation"]
            record = f"[记录]({nav['record']})" if "record" in nav else "—"
            log = f"[日志]({nav['log']})" if "log" in nav else "—"
            files = " / ".join(f"[{name}]({info['file']})"
                               for name, info in nav.get("files", {}).items()) or "—"
            lines.append(f"| {item['instance']} | {item['experiment']} | {item['number']} | "
                         f"{nav['status']} | {record} | {log} | {files} |")
    lines += ["", "## 工况输入与导航误差图", ""]
    for case_id, case in metadata["cases"].items():
        lines += [f"### {case_id}", ""]
        if case["status"] == "no_data":
            lines += ["无可绘制数据：该工况没有成功的观测试次。", ""]
            for kind, plot in case.get("output_plots", {}).items():
                if plot["status"] == "complete":
                    lines.append(f"- [输出：{kind}.png]({plot['file']})")
            lines.append("")
            continue
        browser = case["interactive"]
        if browser["status"] == "complete":
            lines += [f"[交互式曲线查看器]({browser['file']})：悬停读数、缩放、平移和切换变量。", ""]
        else:
            lines += [f"交互式曲线查看器生成失败：{browser['error']}", ""]
        lines += ["| 分类 | 变量 | 图片 | 状态或失败原因 |",
                  "| --- | --- | --- | --- |"]
        for kind, plot in case["plots"].items():
            link = f"[{kind}.png]({plot['file']})" if plot["status"] == "complete" else "—"
            reason = (plot.get("error") or plot["status"]).replace("|", "\\|")
            lines.append(f"| input | {kind} | {link} | {reason} |")
        for kind, plot in case.get("output_plots", {}).items():
            link = f"[{kind}.png]({plot['file']})" if plot["status"] == "complete" else "—"
            reason = (plot.get("error") or plot["status"]).replace("|", "\\|")
            lines.append(f"| output | {kind} | {link} | {reason} |")
        lines.append("")
    if metadata["integrity"]["errors"]:
        lines += ["", "## 完整性错误", ""]
        lines.extend(f"- {error}" for error in metadata["integrity"]["errors"])
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _attempt_seeds(config: dict[str, Any], instance_id: str, experiment: str,
                   number: int) -> dict[str, int]:
    if experiment != "monte_carlo":
        return {}
    result = {}
    instance = config["instances"][instance_id]
    for source_id, source in sorted(instance["errors"].items()):
        if not source["enabled"]:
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
    selected_experiments = ("zero", "typical", "monte_carlo")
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
                              "experiments": selected_experiments},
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
            output = directory / plot_file
            temporary = output.with_name(f".{kind}.tmp")
            try:
                render_truth_plot(directory / file, directory / segment_file, kind, temporary)
                temporary.replace(output)
                metadata["trajectories"][name]["plots"][kind] = {
                    "status": "complete", "file": plot_file, "sha256": _sha(output)}
            except Exception as exc:  # noqa: BLE001 - a plot failure must retain saved truth
                temporary.unlink(missing_ok=True)
                output.unlink(missing_ok=True)
                metadata["trajectories"][name]["plots"][kind] = {
                    "status": "failed", "file": None, "sha256": None,
                    "error": f"{type(exc).__name__}: {exc}"}
            progress.advance()
        browser_file = f"trajectories/{name}/interactive.html"
        output = directory / browser_file
        temporary = output.with_name(".interactive.tmp")
        try:
            render_truth_browser(name, directory / file, directory / segment_file, temporary)
            temporary.replace(output)
            metadata["trajectories"][name]["interactive"] = {
                "status": "complete", "file": browser_file, "sha256": _sha(output)}
        except Exception as exc:  # noqa: BLE001 - retain truth and PNGs
            temporary.unlink(missing_ok=True)
            output.unlink(missing_ok=True)
            metadata["trajectories"][name]["interactive"] = {
                "status": "failed", "file": None, "sha256": None,
                "error": f"{type(exc).__name__}: {exc}"}
        progress.advance()
    progress.stage("Observation trials", sum(setting["runs"] if experiment == "monte_carlo" else 1
                                      for instance in config["instances"].values()
                                      for experiment, setting in instance["experiments"].items()
                                      if setting["enabled"]))
    _write_json(directory / "manifest.json", metadata)
    for instance_id in selected_instances:
        instance = config["instances"][instance_id]
        for experiment in selected_experiments:
            setting = instance["experiments"][experiment]
            if not setting["enabled"]:
                continue
            count = 1
            if experiment == "monte_carlo":
                count = setting["runs"]
            for number in range(1, count + 1):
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
            output = directory / plot_file
            temporary = output.with_name(f".{kind}.tmp")
            try:
                render_observation_plot(kind, series, directory / trajectory["segments"],
                                        trajectory["final_time_s"], temporary)
                temporary.replace(output)
                case["plots"][kind] = {"status": "complete", "file": plot_file,
                                       "sha256": _sha(output)}
            except Exception as exc:  # noqa: BLE001 - retain observations and other plots
                temporary.unlink(missing_ok=True)
                output.unlink(missing_ok=True)
                case["status"] = "failed"
                case["plots"][kind] = {"status": "failed", "file": None, "sha256": None,
                                       "error": f"{type(exc).__name__}: {exc}"}
            progress.advance()
        browser_file = f"cases/{instance_id}/interactive.html"
        output = directory / browser_file
        temporary = output.with_name(".interactive.tmp")
        try:
            render_observation_browser(instance_id, series,
                                       directory / trajectory["segments"],
                                       trajectory["final_time_s"], temporary)
            temporary.replace(output)
            case["interactive"] = {"status": "complete", "file": browser_file,
                                   "sha256": _sha(output)}
        except Exception as exc:  # noqa: BLE001 - retain saved trials and PNGs
            temporary.unlink(missing_ok=True)
            output.unlink(missing_ok=True)
            case["status"] = "failed"
            case["interactive"] = {"status": "failed", "file": None, "sha256": None,
                                   "error": f"{type(exc).__name__}: {exc}"}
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
    integrity_errors = []
    for name, item in metadata["trajectories"].items():
        file = directory / item["file"]
        if _sha(file) != item["sha256"]:
            integrity_errors.append(f"truth {name}: hash mismatch")
        if _sha(directory / item["segments"]) != item["segments_sha256"]:
            integrity_errors.append(f"truth {name}: segment table hash mismatch")
        if _sha(directory / item["summary"]) != item["summary_sha256"]:
            integrity_errors.append(f"truth {name}: summary hash mismatch")
        for kind, plot in item["plots"].items():
            if plot["status"] == "failed":
                integrity_errors.append(f"truth {name}: {kind}: {plot['error']}")
            elif not (directory / plot["file"]).is_file() or (
                    _sha(directory / plot["file"]) != plot["sha256"]):
                integrity_errors.append(f"truth {name}: {kind}: missing or hash mismatch")
        browser = item["interactive"]
        if browser["status"] == "failed":
            integrity_errors.append(f"truth {name}: interactive: {browser['error']}")
        elif not (directory / browser["file"]).is_file() or (
                _sha(directory / browser["file"]) != browser["sha256"]):
            integrity_errors.append(f"truth {name}: interactive: missing or hash mismatch")
        with np.load(file) as arrays:
            if (len(arrays["imu"]) != item["imu_samples"] or
                    len(arrays["avp"]) != item["truth_samples"] or
                    not np.all(np.diff(arrays["avp"][:, 9]) > 0)):
                integrity_errors.append(f"truth {name}: sample/time mismatch")
    for item in metadata["trials"]:
        if _sha(directory / item["manifest"]) != item["sha256"]:
            integrity_errors.append(f"{item['manifest']}: record hash mismatch")
        record = json.loads((directory / item["manifest"]).read_text(encoding="utf-8"))
        if record["status"] == "complete":
            file = directory / record["file"]
            if _sha(file) != record["sha256"]:
                integrity_errors.append(f"{item['manifest']}: hash mismatch")
            if _sha(directory / record["error_file"]) != record["error_sha256"]:
                integrity_errors.append(f"{item['manifest']}: error hash mismatch")
            with np.load(file) as arrays:
                if (len(arrays["imu"]) != record["imu_samples"] or
                        int(arrays["master_valid"].sum()) != record["master_valid"] or
                        int(arrays["gnss_valid"].sum()) != record["gnss_valid"]):
                    integrity_errors.append(f"{item['manifest']}: count mismatch")
        elif "error" not in record:
            integrity_errors.append(f"{item['manifest']}: missing failure reason")
    for case_id, case in metadata["cases"].items():
        for kind, plot in case["plots"].items():
            if plot["status"] == "failed":
                integrity_errors.append(f"case {case_id}: {kind}: {plot['error']}")
            elif not (directory / plot["file"]).is_file() or (
                    _sha(directory / plot["file"]) != plot["sha256"]):
                integrity_errors.append(f"case {case_id}: {kind}: missing or hash mismatch")
        browser = case["interactive"]
        if browser["status"] == "failed":
            integrity_errors.append(f"case {case_id}: interactive: {browser['error']}")
        elif browser["status"] == "complete" and (
                not (directory / browser["file"]).is_file() or
                _sha(directory / browser["file"]) != browser["sha256"]):
            integrity_errors.append(f"case {case_id}: interactive: missing or hash mismatch")
    expected = {(instance_id, experiment, number)
                for instance_id, instance in config["instances"].items()
                for experiment, setting in instance["experiments"].items()
                if setting["enabled"]
                for number in range(1, (setting["runs"] if experiment == "monte_carlo" else 1) + 1)}
    recorded = [(item["instance"], item["experiment"], item["number"])
                for item in metadata["trials"]]
    if set(recorded) != expected or len(recorded) != len(expected):
        integrity_errors.append("YAML trial matrix coverage mismatch")
    metadata["integrity"] = {"passed": not integrity_errors, "errors": integrity_errors,
                             "trials_expected": len(expected),
                             "trials_recorded": len(metadata["trials"]),
                             "truth_files": len(truths)}
    _write_index(directory / "index.md", metadata, config)
    metadata["index"] = {"file": "index.md", "sha256": _sha(directory / "index.md")}
    _write_json(directory / "manifest.json", metadata)
    return directory
