"""Deterministic documentation rendered from the same inventory as execution."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from .study_contract import INPUT_FILES, RUN_FILES, conditions, figure_paths


def write_run_readmes(root: Path, cfg: dict[str, Any], count: int) -> None:
    cases = conditions(cfg, count)
    alignment = float(cfg["transfer_alignment"]["duration_s"])
    end = alignment + float(cfg["ballistic"]["duration_s"])
    parameters = "\n".join(f"| {key} | `{json.dumps(cfg[key], ensure_ascii=False, sort_keys=True)}` |"
                           for key in ("sampling", "transfer_alignment", "errors", "capability"))
    common = ("\n\n| 配置与误差项 | 实际设置 |\n| --- | --- |\n" + parameters
              + "\n\n姿态 [pitch, roll, yaw]；速度 ENU m/s；位置 rad, rad, m；"
              "IMU 为每采样增量。验收通过只表示证据完整一致，不表示工程精度达标。\n")

    def write(relative, text):
        (root / relative / "README.md").write_text(text + common, encoding="utf-8")

    write("", f"# 仿真证据包\n\n对准 0–{alignment:g} s；完整轨迹 0–{end:g} s。"
          "\n\n| 目录 | 用途 |\n| --- | --- |\n| truth | 四机动真值 |\n"
          "| observability | 算法级对准与 Gramian |\n| transfer_alignment | 对准误差诊断 |\n"
          "| navigation | 连续导航 |\n| report | 学术报告 |")
    write("truth", "# 四机动真值\n\n| 机动 | 时间 |\n| --- | --- |\n" + "\n".join(
        f"| {m} | 0–{end:g} s，对准至 {alignment:g} s |"
        for m in cfg["transfer_alignment"]["maneuvers"]))
    for m in cfg["transfer_alignment"]["maneuvers"]:
        write(f"truth/{m}", f"# {m}\n\n完整时间 0–{end:g} s；对准至 {alignment:g} s。\n"
              "\n| 文件 | 用途 |\n| --- | --- |\n| truth_*.tsv | 理想传感器与 AVP |\n"
              "| metadata.json | 字段、单位、采样与边界 |\n"
              "| inspect_truth.ipynb | omg_x/y/z (°/s)、acc_x/y/z (m/s²) 真值检查 |\n"
              "| stages/transfer/ | 对准段真值，inputs/ 通过相对链接引用 |")
    for group in ("observability", "transfer_alignment", "navigation"):
        write(group, f"# {group}\n\n| 同级工况 | 模式 | 次数 | 误差开关 |\n| --- | --- | ---: | --- |\n"
              + "\n".join(f"| {c['path'].split('/')[-1]} | {c['mode']} | {c['count']} | "
                          f"`{json.dumps(c['options'])}` |" for c in cases
                          if c["path"].startswith(group + "/")))
    for c in cases:
        random = c["mode"] == "random"
        files = (["trial_*/" + name for name in RUN_FILES]
                 + ["summary.json", "summary.csv"] if random else RUN_FILES.copy())
        files += [("trial_*/" if random else "") + "inputs/" + n for n in INPUT_FILES]
        if c["phase"] == "continuous":
            files.append(("trial_*/" if random else "") + "phase_transitions.json")
        files += [Path(p).name for p in figure_paths(c)]
        switch = c["switch_s"]
        write(c["path"], f"# {c['path']}\n\n| 项目 | 说明 |\n| --- | --- |\n"
              f"| 目的 | 检查 {c['phase']} 的误差与收敛 |\n"
              f"| 真值 | {c['maneuver']}；0–{end if c['phase'] == 'continuous' else alignment:g} s |\n"
              f"| 误差模型 | {c['mode']}；`{json.dumps(c['options'])}`；安装角来自下表 |\n"
              f"| 随机性 | {c['count']} 次；种子 {c['seeds']}；实际抽样见 manifest.json |\n"
              f"| 切换全局时间 | {alignment + switch if switch is not None else '无'} s |\n"
              f"| 检查点 | {c['checkpoints']} s，绝对误差跨试次统计 |\n"
              f"| 主要文件 | {'、'.join('`' + n + '`' for n in files)} |\n"
              "| 判读限制 | smoke 不支持概率结论；有效阶段大误差不裁剪 |")
