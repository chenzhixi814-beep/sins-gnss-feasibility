"""Shared run artifacts, trial ordering, index, and integrity checks."""

from __future__ import annotations

import csv
import hashlib
import json
import math
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np

from .generation import source_applies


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


def trial_specs(config: dict[str, Any]) -> list[tuple[str, str, int]]:
    """Enumerate enabled trials in the established zero, typical, MC order."""
    return [(instance_id, experiment, number)
            for instance_id, instance in config["instances"].items()
            for experiment in ("zero", "typical", "monte_carlo")
            if instance["experiments"][experiment]["enabled"]
            for number in range(1, (instance["experiments"][experiment]["runs"]
                                    if experiment == "monte_carlo" else 1) + 1)]


def plot_artifact(root: Path, relative: str, render: Callable[..., None],
                  *args: Any) -> dict[str, Any]:
    """Render atomically and retain the existing complete/failed status contract."""
    output = root / relative
    temporary = output.with_name(f".{output.stem}.tmp")
    try:
        render(*args, temporary)
        temporary.replace(output)
        return {"status": "complete", "file": relative, "sha256": _sha(output)}
    except Exception as exc:  # noqa: BLE001 - retain other saved evidence
        temporary.unlink(missing_ok=True)
        output.unlink(missing_ok=True)
        return {"status": "failed", "file": None, "sha256": None,
                "error": f"{type(exc).__name__}: {exc}"}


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
            if source_applies(instance, source):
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


def check_generation_integrity(directory: Path, metadata: dict[str, Any],
                               config: dict[str, Any], truth_count: int) -> dict[str, Any]:
    """Verify generated files, recorded failures, and YAML trial coverage."""
    integrity_errors: list[str] = []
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
    expected = set(trial_specs(config))
    recorded = [(item["instance"], item["experiment"], item["number"])
                for item in metadata["trials"]]
    if set(recorded) != expected or len(recorded) != len(expected):
        integrity_errors.append("YAML trial matrix coverage mismatch")
    return {"passed": not integrity_errors, "errors": integrity_errors,
            "trials_expected": len(expected),
            "trials_recorded": len(metadata["trials"]),
            "truth_files": truth_count}
