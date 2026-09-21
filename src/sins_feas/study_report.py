from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path
from typing import Any


def _escape(value: Any) -> str:
    text = str(value)
    for old, new in (("\\", r"\textbackslash{}"), ("_", r"\_"), ("%", r"\%"),
                     ("&", r"\&"), ("#", r"\#")):
        text = text.replace(old, new)
    return text


def _fmt(value: float) -> str:
    return f"{value:.4g}"


def _summary_table(path: Path, title: str) -> str:
    records = json.loads(path.read_text(encoding="utf-8"))
    rows = []
    for record in records:
        rows.append(" & ".join([
            _fmt(record["time_s"]), _escape(record["component"]), _fmt(record["abs_mean"]),
            _fmt(record["abs_std"]), _fmt(record["abs_median"]), _fmt(record["abs_max"]),
            _fmt(record["abs_p95"]), _fmt(record["abs_p99"]),
        ]) + r" \\")
    return rf"""
\clearpage
\begin{{landscape}}
\subsection{{{_escape(title)}}}
\small
\begin{{longtable}}{{rlrrrrrr}}
\toprule
$t$/s & 分量 & 均值 & 标准差 & 中位数 & 最大值 & P95 & P99 \\
\midrule
{chr(10).join(rows)}
\bottomrule
\end{{longtable}}
\end{{landscape}}
"""


def create_report(study_root: Path, cfg: dict[str, Any], count: int) -> Path:
    report = study_root / "report"
    assets = report / "assets"
    assets.mkdir(parents=True, exist_ok=True)
    figures: list[tuple[str, str]] = []
    for source in sorted(study_root.glob("observability/*.png")):
        destination = assets / f"observability_{source.name}"
        shutil.copy2(source, destination)
        figures.append((destination.name, f"可观测度：{source.stem}"))
    for source in sorted(study_root.glob("transfer_alignment/*/all_20_trials_9panel.png")):
        destination = assets / f"ta_{source.parent.name}.png"
        shutil.copy2(source, destination)
        figures.append((destination.name, f"传递对准蒙特卡洛：{source.parent.name}"))
    for source in sorted(study_root.glob("navigation/switch_*s/all_20_trials_9panel.png")):
        destination = assets / f"nav_{source.parent.name}.png"
        shutil.copy2(source, destination)
        figures.append((destination.name, f"组合/纯惯导切换：{source.parent.name}"))
    for source in sorted(study_root.glob("**/all_inputs_outputs_errors.png")):
        relative = source.relative_to(study_root).as_posix().replace("/", "_")
        destination = assets / relative
        shutil.copy2(source, destination)
        figures.append((destination.name, f"全输入输出与误差：{source.parent.name}"))

    observability_rows = []
    for source in sorted((study_root / "observability").glob("*.json")):
        result = json.loads(source.read_text(encoding="utf-8"))
        observability_rows.append(
            f"{_escape(source.stem)} & {result['rank']} & {_fmt(result['condition_number'])} & "
            f"{_fmt(result['singular_values'][0])} & {_fmt(result['singular_values'][-1])} \\\\"
        )
    capability = json.loads((study_root / "capability_matrix.json").read_text(encoding="utf-8"))
    summary_sections = []
    combined_records: dict[str, Any] = {}
    summary_paths = sorted(study_root.glob("transfer_alignment/*/summary.json"))
    summary_paths += sorted(study_root.glob("navigation/switch_*s/summary.json"))
    for source in summary_paths:
        key = source.parent.relative_to(study_root).as_posix()
        records = json.loads(source.read_text(encoding="utf-8"))
        combined_records[key] = records
        summary_sections.append(_summary_table(source, key))
    (report / "summary.json").write_text(
        json.dumps(combined_records, ensure_ascii=False, indent=2), encoding="utf-8")
    with (report / "summary.csv").open("w", encoding="utf-8") as output:
        output.write("condition,time_s,component,abs_mean,abs_std,abs_median,abs_max,abs_p95,abs_p99\n")
        for condition, records in combined_records.items():
            for record in records:
                output.write(condition + "," + ",".join(str(record[key]) for key in (
                    "time_s", "component", "abs_mean", "abs_std", "abs_median", "abs_max",
                    "abs_p95", "abs_p99")) + "\n")

    figure_text = []
    for name, caption in figures:
        figure_text.append(rf"""
\begin{{figure}}[H]
\centering
\includegraphics[width=0.98\textwidth,height=0.82\textheight,keepaspectratio]{{assets/{_escape(name)}}}
\caption{{{_escape(caption)}}}
\end{{figure}}
""")
    tex = rf"""\documentclass[UTF8,a4paper,11pt]{{ctexart}}
\usepackage[margin=20mm]{{geometry}}
\usepackage{{graphicx,booktabs,longtable,siunitx,xcolor,hyperref,float,fancyhdr,pdflscape}}
\hypersetup{{colorlinks=true,linkcolor=blue!50!black,urlcolor=blue!50!black}}
\sisetup{{round-mode=figures,round-precision=4}}
\setlength{{\emergencystretch}}{{4em}}
\setlength{{\headheight}}{{14pt}}
\pagestyle{{fancy}}\fancyhf{{}}\fancyhead[L]{{SINS/GNSS端到端仿真}}\fancyhead[R]{{可复现研究报告}}
\fancyfoot[C]{{\thepage}}
\title{{{_escape(cfg['study']['title'])}}}
\author{{自动仿真工具链}}\date{{\today}}
\begin{{document}}
\maketitle
\begin{{abstract}}
本报告由唯一研究配置自动生成，覆盖4类可观测度机动、传递对准零误差/固定误差/5类蒙特卡洛工况，以及组合导航全程组合、固定误差切换和4类切纯惯导蒙特卡洛工况。蒙特卡洛每工况实际执行 {count} 次；基础种子为 {cfg['study']['base_seed']}，第$i$次使用基础种子加零基序号。本文只呈现实际数值，不进行PASS/FAIL判定。
\end{{abstract}}
\tableofcontents
\section{{坐标、单位与接口}}
姿态为[pitch, roll, yaw]，速度为ENU，位置为[lat(rad), lon(rad), alt(m)]。IMU为每采样周期角增量(rad)与速度增量(m/s)。真值拆分为\texttt{{truth\_avp}}、\texttt{{truth\_imu}}、\texttt{{truth\_gnss}}、\texttt{{truth\_master}}；实际输入拆分为IMU、GNSS与主惯导。GNSS输入明确包含三类DOP、卫星数、定位标识、脉冲标识和数据标识。

\section{{误差能力矩阵}}
精度复现注入主惯导常值误差、子惯导零偏与随机游走、GNSS一阶Gauss--Markov位置误差和速度白噪声、二阶Markov挠曲以及主惯导延迟。量程与带宽单独验证。比例因数稳定性、非线性和非对称性的误差模型尚未定义，因此未注入。
\par\medskip\noindent
\resizebox{{\textwidth}}{{!}}{{\begin{{tabular}}{{lrrl}}\toprule
项目 & 要求 & 轨迹峰值/配置 & 结论 \\\midrule
陀螺量程(dps) & {capability['gyro_range']['requirement_dps']} & {_fmt(capability['gyro_range']['observed_peak_dps'])} & {'范围内' if capability['gyro_range']['within_range'] else '超范围'} \\
加计量程(g) & {capability['accelerometer_range']['requirement_g']} & {_fmt(capability['accelerometer_range']['observed_peak_g'])} & {'范围内' if capability['accelerometer_range']['within_range'] else '超范围'} \\
采样/带宽(Hz) & 200 & {capability['bandwidth']['configured_sample_rate_hz']} & 配置一致 \\
\bottomrule\end{{tabular}}}}\par

\section{{可观测度分析}}
采用15维误差状态、速度三轴和航向量测构造离散可观测Gramian，并按状态代表尺度归一化。下表报告数值秩、条件数及首末奇异值；JSON中保留完整Gramian、奇异值和协方差对角线。
\par\medskip\noindent
\begin{{tabular}}{{lrrrr}}\toprule
机动 & 秩 & 条件数 & 最大奇异值 & 最小奇异值 \\\midrule
{chr(10).join(observability_rows)}
\bottomrule\end{{tabular}}\par

\section{{误差模式定义}}
零误差模式仅保留配置的安装角；固定误差模式不调用随机数，主惯导与惯性器件常值误差取三轴$+1\sigma$、主惯导延迟35 ms，随机游走、GNSS随机误差和动态挠曲为零。随机模式按配置抽样。弹道初始速度按配置设为90 m/s；组合导航只继承同种子传递对准工况5的末态误差。

\section{{GNSS标志行为}}
健康基线为DOP=1、8星、三类标志有效，更新频率10 Hz。配置支持失锁、丢脉冲、丢数据和DOP超限时间窗。C++量测有效性要求三类DOP均低于阈值、星数达标、定位/脉冲/数据标识均有效且时钟正常。

\section{{实际统计结果}}
所有统计均对误差绝对值计算，包含均值、标准差、中位数、最大值、P95和P99。传递对准统计120秒；组合/纯惯导统计切换时刻和350秒末端。
{''.join(summary_sections)}

\section{{复现信息与限制}}
每个试验目录保存全部真值/输入、导航输出、误差、15维状态诊断、配置快照、日志、种子和算法哈希。\texttt{{simulation\_matrix.json}}记录实际矩阵。限制包括：可观测Gramian是围绕生成真值构造的线性化诊断；动态挠曲为指定二阶Markov模型而非结构实测模型；比例因数能力项未进入精度注入；当前C++算法的数值行为按原样报告。部分动态挠曲蒙特卡洛样本发生极端数值发散，造成均值和高分位数远高于中位数。此结果保留在原始试验和汇总中，但不得据此宣称导航精度满足工程要求；需要结合单次日志、状态及协方差作进一步算法诊断。

\clearpage
\section{{曲线图}}
{''.join(figure_text)}
\end{{document}}
"""
    tex_path = report / "report.tex"
    tex_path.write_text(tex, encoding="utf-8")
    process = subprocess.run(
        ["latexmk", "-g", "-xelatex", "-interaction=nonstopmode", "-halt-on-error", "report.tex"],
        cwd=report, text=True, capture_output=True, check=False)
    (report / "latexmk.log").write_text(process.stdout + process.stderr, encoding="utf-8")
    if process.returncode:
        raise RuntimeError(f"LaTeX report compilation failed; see {report / 'latexmk.log'}")
    return report / "report.pdf"
