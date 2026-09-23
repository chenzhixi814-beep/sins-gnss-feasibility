"""Render the completed study matrix as a Markdown narrative.

Figures remain with their source runs and are linked relative to report.md. Raw
statistics remain in each condition's summary.json/summary.csv files.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any


def _cell(value: Any) -> str:
    return str(value).replace("|", r"\|").replace("\n", " ")


def _fmt(value: float) -> str:
    number = float(value)
    return f"{number:.4g}" if math.isfinite(number) else "不可计算"


def _summary_table(path: Path) -> str:
    records = json.loads(path.read_text(encoding="utf-8"))
    lines = [
        "| 全局时间 (s) | 分量 | 绝对值均值 | 标准差 | 中位数 | 最大值 | P95 | P99 |",
        "| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for record in records:
        cells = [
            _fmt(record["time_s"]), _cell(record["component"]),
            *(_fmt(record[key]) for key in (
                "abs_mean", "abs_std", "abs_median", "abs_max", "abs_p95", "abs_p99"
            )),
        ]
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def _summary_comment(path: Path, count: int | None = None) -> str:
    records = json.loads(path.read_text(encoding="utf-8"))
    if not records:
        return "本工况无可报告的检查点记录，应核查统计输入。"
    times = sorted({float(row["time_s"]) for row in records})
    last = times[-1]
    final = [row for row in records if float(row["time_s"]) == last]
    groups = (("姿态", "att_", "′"), ("速度", "vel_", "m/s"),
              ("位置", "pos_", "m"))
    findings = []
    for label, prefix, unit in groups:
        candidates = [row for row in final if row["component"].startswith(prefix)]
        if candidates:
            largest = max(candidates, key=lambda row: float(row["abs_mean"]))
            findings.append(
                f"{label}以 `{largest['component']}` 的跨试次绝对误差均值最大"
                f"（{_fmt(largest['abs_mean'])} {unit}，P95={_fmt(largest['abs_p95'])} {unit}）"
            )
    text = f"表中最后一个检查点为全局 {last:g} s；" + "；".join(findings) + "。"
    if len(times) > 1:
        text += "不同时刻的数值见表内各检查点，不能用末端值替代完整误差历程。"
    if count is not None and count < 20:
        text += f"本工况仅有 {count} 次试验，P95/P99 仅为样本分位数，不宜用于可靠性推断。"
    return text


def _figure_comment(source: Path, study_root: Path, summaries: dict[str, Path],
                    alignment_s: float) -> str:
    relative = source.relative_to(study_root)
    parts = relative.parts
    if parts[0] == "observability":
        if source.name.startswith("attitude_"):
            return ("该图来自真实传递对准算法。试验仅施加配置安装误差，未加入器件、"
                    "主惯导、时延、挠曲或 GNSS 误差；姿态误差曲线用于比较机动收敛过程。")
        return ("该图展示生成真值对应机动的可观测度诊断量。应结合表 2 的秩与条件数"
                "比较不同机动；数值可观测度不直接代表导航误差或工程精度。")
    if source.name == "all_trials_9panel.png":
        key = source.parent.relative_to(study_root).as_posix()
        base = ("该图按姿态、速度和位置分量展示同一工况的各次误差历程。"
                "曲线包含有符号误差，表中的统计量则基于绝对值；两者口径不同。")
        if key.startswith("navigation/switch_"):
            switch = float(source.parent.name.removeprefix("switch_").removesuffix("s"))
            base += (f"纯惯导请求切换时刻为全局 {alignment_s + switch:g} s；"
                     "应结合阶段事件核对实际切换时刻及切换后的误差变化。")
        if key in summaries:
            base += " " + _summary_comment(summaries[key])
        return base
    if source.name == "mounting_estimates.png":
        return ("该图来自同工况各 trial_*/outputs/navigation.tsv 的 state_12/13/14，"
                "换算为角分后展示三轴安装角估计，虚线为配置安装角。"
                "此图用于比较随机试次的估计历程；对应工况的姿态、速度与位置"
                "误差统计见检查点表，安装角状态估计不能替代姿态误差判定。")
    case = source.parent.name
    phase = "传递对准" if parts[0] == "transfer_alignment" else "导航"
    return (f"该图汇集 `{case}` {phase}案例的输入、算法输出及误差，"
            "用于核对时间轴、阶段边界和分量量纲。该案例不在随机工况统计表内；"
            "图中的瞬时尖峰需结合原始输入和阶段日志逐项核查。")


def _figures(study_root: Path) -> list[tuple[str, Path]]:
    if (study_root / "run_metadata.json").exists():
        from .study_contract import figure_paths
        matrix = json.loads((study_root / "simulation_matrix.json").read_text())
        figures = [(case["path"] + ": " + Path(name).stem, study_root / name)
                   for case in matrix["conditions"] for name in figure_paths(case)]
        for _, source in figures:
            if not source.is_file():
                raise ValueError(f"required report figure missing: {source}")
        return figures
    groups = (
        ("observability/*/gramian.png", "可观测度"),
        ("observability/*/attitude_*.png", "算法级传递对准"),
        ("transfer_alignment/*/all_trials_9panel.png", "传递对准试次"),
        ("navigation/switch_*s/all_trials_9panel.png", "导航切换试次"),
        ("**/all_inputs_outputs_errors.png", "输入、输出与误差"),
    )
    figures = []
    for pattern, label in groups:
        for source in sorted(study_root.glob(pattern)):
            figures.append((f"{label}：{source.parent.name}", source))
    return figures


def create_report(study_root: Path, cfg: dict[str, Any], count: int) -> Path:
    """Build only report.md; do not start simulations or a PDF renderer."""
    matrix = json.loads((study_root / "simulation_matrix.json").read_text(encoding="utf-8"))
    switches = matrix["navigation"]["monte_carlo_switches_s"]
    alignment_s = float(matrix["physical_navigation_start_s"])
    end_s = float(matrix["navigation_end_global_s"])
    conditions = matrix["transfer_alignment"]["monte_carlo_conditions"]
    if "conditions" in matrix:
        summary_paths = [study_root / c["path"] / "summary.json" for c in matrix["conditions"]
                         if c["mode"] == "random"]
        for c in matrix["conditions"]:
            from .study_contract import trial_paths
            for trial in trial_paths(c):
                manifest = json.loads((study_root / trial / "manifest.json").read_text())
                if manifest["status"] != "completed":
                    raise ValueError(f"incomplete trial: {trial}")
    else:
        summary_paths = sorted(study_root.glob("transfer_alignment/*/summary.json"))
        summary_paths += sorted(study_root.glob("navigation/switch_*s/summary.json"))
    summaries = {path.parent.relative_to(study_root).as_posix(): path
                 for path in summary_paths}
    if len(summary_paths) != len(conditions) + len(switches):
        raise ValueError("study report cannot be generated from an incomplete summary matrix")
    for switch in switches:
        manifests = sorted((study_root / "navigation" / f"switch_{switch:g}s").glob(
            "trial_*/manifest.json"))
        if len(manifests) != count or any(
            json.loads(path.read_text(encoding="utf-8")).get("status") != "completed"
            for path in manifests
        ):
            raise ValueError(f"switch {switch:g} s does not have {count} completed trials")
    capability = json.loads((study_root / "capability_matrix.json").read_text(encoding="utf-8"))
    observability = []
    for source in sorted((study_root / "observability").glob("*/gramian.json")):
        data = json.loads(source.read_text(encoding="utf-8"))
        observability.append(
            f"| {_cell(source.parent.name)} | {data['rank']} | {_fmt(data['condition_number'])} | "
            f"{_fmt(data['singular_values'][0])} | {_fmt(data['singular_values'][-1])} |"
        )
    algorithm_alignment = {
        source.parent.name: json.loads(source.read_text(encoding="utf-8"))
        for source in sorted((study_root / "observability").glob("*/attitude_convergence.json"))
    }
    report = study_root / "report"
    report.mkdir(parents=True, exist_ok=True)
    lines = [
        f"# {_cell(cfg['study']['title'])}",
        "",
        "## 摘要",
        "",
        (f"本次运行包含 {len(matrix['observability']['maneuvers'])} 类可观测度机动、"
        f"{len(conditions)} 类传递对准随机诊断工况，以及 {len(switches)} 类纯惯导切换工况。"
        "导航试次在同一个算法实例内连续执行对准、组合导航及可选纯惯导。"
        f"每个随机工况运行 {count} 次，基础种子为 {cfg['study']['base_seed']}。"
        "本报告给出仿真数值，不作工程达标判定。"),
        "",
        "**关键词：** 惯性导航；组合导航；传递对准；误差统计；仿真论证。",
        "",
        "## 1 引言",
        "",
        ("本研究围绕给定器件指标与轨迹，检查传递对准、组合导航和不同切换时刻的纯惯导"
         "误差表现。论证问题是各检查点的姿态、速度、位置误差达到何种数量级，"
         "以及误差在切换后的演化。下文依次说明仿真设置、数据口径、统计结果与限制。"),
        "",
        "## 2 仿真设计与评价方法",
        "",
        "### 2.1 场景与数据口径",
        "",
        ("- 姿态为 `[pitch, roll, yaw]`；速度为 ENU；位置为 `[lat(rad), lon(rad), alt(m)]`。"
         "IMU 输入为每采样角增量与速度增量。"),
        (f"- IMU 采样率为 {cfg['sampling']['imu_hz']} Hz；GNSS 更新率为 "
         f"{cfg['sampling']['gnss_hz']} Hz；主惯导更新率为 {cfg['sampling']['master_hz']} Hz。"),
        (f"- 物理导航段从全局 {alignment_s:g} s 开始，轨迹结束于 {end_s:g} s。"
         "算法对准完成时刻以各试次的 `phase_transitions.json` 为准。"),
        "- `pure_sins_switches_s` 相对物理导航段起点计时："
        + "、".join(f"{switch:g} s → 全局 {alignment_s + switch:g} s"
                    for switch in switches) + "。",
        "- 同一随机试次的不同切换工况共用完整传感器输入；单段对准工况仅用于诊断。",
        "",
        "### 2.2 误差模型与器件能力",
        "",
        ("零误差模式保留配置的安装角。固定误差模式使用三轴 `+1σ` 常值误差和配置时延；"
         "随机导航试次包含器件误差、主惯导误差与时延、动态挠曲和 GNSS 误差。"
        "比例因数稳定性、非线性与非对称性尚未定义精度注入模型。"),
        "",
        "**表 1 器件能力要求与轨迹覆盖检查。**",
        "",
        "| 项目 | 配置要求 | 轨迹峰值或实际采样率 | 检查结果 |",
        "| --- | ---: | ---: | --- |",
        ("| 陀螺量程 (°/s) | "
        f"{_fmt(capability['gyro_range']['requirement_dps'])} | "
        f"{_fmt(capability['gyro_range']['observed_peak_dps'])} | "
        f"{'范围内' if capability['gyro_range']['within_range'] else '超范围'} |"),
        ("| 加速度计量程 (g) | "
        f"{_fmt(capability['accelerometer_range']['requirement_g'])} | "
        f"{_fmt(capability['accelerometer_range']['observed_peak_g'])} | "
        f"{'范围内' if capability['accelerometer_range']['within_range'] else '超范围'} |"),
        (f"| IMU 采样率 (Hz) | {cfg['sampling']['imu_hz']} | "
         f"{capability['bandwidth']['configured_sample_rate_hz']} | 配置一致 |"),
        "",
        ("表 1 比较量程要求与本次轨迹峰值，并核对 IMU 采样率。量程检查只说明"
         "该轨迹是否覆盖设备限制，不表示算法误差满足精度指标。"),
        "",
        "### 2.3 统计口径",
        "",
        ("误差按姿态角分量（角分）、ENU 速度分量（m/s）和位置局部分量（m）"
         "分别统计。表中均值、标准差、中位数、最大值、P95 与 P99 均对"
         "各试次在指定检查点的误差绝对值计算。曲线保留有符号值。"),
        "",
        "## 3 结果与分析",
        "",
        "### 3.1 可观测度诊断",
        "",
        ("下表是围绕生成真值构造的归一化线性可观测 Gramian 的数值诊断，"
         "不直接等同于导航精度。完整数据见 `../observability/`。"),
        "",
        "**表 2 不同机动的可观测度数值诊断。**",
        "",
        "| 机动 | 数值秩 | 条件数 | 最大奇异值 | 最小奇异值 |",
        "| --- | ---: | ---: | ---: | ---: |",
        *observability,
        "",
        ("表 2 中秩反映所用线性诊断矩阵在给定阈值下的独立方向数；条件数越大，"
         "求解对扰动越敏感。最小奇异值为零时应结合所用数值秩判据解读，"
        "不能直接推断导航精度或某状态绝对不可观。"),
        "",
        "### 3.2 算法级传递对准收敛",
        "",
        (f"四条机动均送入真实传递对准算法，只施加 "
         f"`{cfg.get('transfer_alignment', {}).get('mounting_arcmin', '见运行配置')} arcmin` 安装误差。"
         "表 3 为对准阶段最后有效样本的有符号姿态误差；收敛速度应结合后续图中的完整曲线判断。"),
        "",
        "**表 3 四机动算法级传递对准末端姿态误差。**",
        "",
        "| 机动 | Pitch (arcmin) | Roll (arcmin) | Yaw (arcmin) |",
        "| --- | ---: | ---: | ---: |",
        *("| " + _cell(maneuver) + " | " + " | ".join(
            _fmt(item["final_error_arcmin"]) for item in algorithm_alignment[maneuver]
        ) + " |" for maneuver in sorted(algorithm_alignment)),
        "",
        ("上述数值反映末端误差，不能单独证明可观测度；应以姿态估计与真值叠加图、"
         "姿态误差收敛图共同比较四种机动。"),
        "",
        "### 3.3 检查点误差统计",
        "",
        "以下数据对每个误差分量的**绝对值**跨试次统计。P95/P99 是本次样本的经验分位数。"
        f"对准检查点为全局 {alignment_s:g} s；导航检查点为全局 "
        + "、".join(f"{alignment_s + switch:g}" for switch in switches)
        + f" s 及末端 {end_s:g} s。各工况原始统计见对应目录下的 `summary.json`/`summary.csv`。",
        "",
    ]
    for index, source in enumerate(summary_paths, start=4):
        condition = source.parent.relative_to(study_root).as_posix()
        lines.extend((f"#### `{condition}`", "", f"随机试次数：{count}。", "",
                      f"**表 {index} `{condition}` 检查点绝对误差统计。**", "",
                      _summary_table(source), "", _summary_comment(source, count), ""))
    lines.extend((
        "### 3.4 误差历程与输入输出图", "",
    ))
    for index, (caption, source) in enumerate(_figures(study_root), start=1):
        relative = "../" + source.relative_to(study_root).as_posix()
        lines.extend((f"**图 {index} {_cell(caption)}。**", "",
                      f"![图 {index} {_cell(caption)}]({relative})", "",
                      (f"数据来源：`../{source.parent.relative_to(study_root).as_posix()}/` "
                      "中的 truth、inputs、outputs、errors.tsv 或 gramian.json。"
                      "坐标和单位见各子图；未初始化误差样本按 phase 排除，有效大误差保留。"), "",
                      _figure_comment(source, study_root, summaries, alignment_s), ""))
    lines.extend((
        "## 4 讨论与局限", "",
        ("每个试次保存配置快照、种子、输入、导航输出、误差、状态诊断与源码哈希。"
         "导航试次保存阶段事件；矩阵定义见 `../simulation_matrix.json`。"),
        "",
        ("动态挠曲使用指定二阶 Markov 模型，尚未由结构实测数据校准。"
         "遇到极端值或异常试次时，应检查对应日志、状态和协方差；"
         "不能单凭本报告推断原因或宣称工程达标。"),
        "",
        "两次试验规模的 smoke 仅验证运行和统计流程，不支持可靠的尾部分位数或达标概率结论。"
        if count == 2 else "随机统计的精度仍取决于试次数和误差模型的适用性。",
        "",
        "## 5 结论", "",
        ("本次仿真给出了四机动算法级传递对准收敛结果，以及各工况在指定检查点的"
         "姿态、速度和位置误差统计。具体数值以表 3 及后续各表为准；"
         "在扩大样本规模并核查异常曲线之前，不据此宣称工程精度或可靠性达标。"),
        "",
    ))
    path = report / "report.md"
    path.write_text("\n".join(lines).rstrip() + "\n", encoding="utf-8")
    return path
