# SINS/GNSS 自动论证工具链

该项目把导航算法包装为配置驱动、可复现、可批量运行的 Linux 工具链。当前参与构建的算法源码全部位于 `cpp/`，可直接手动调整；`demo_windows/legacy/` 仅作为历史归档，不参与配置、构建、运行或测试。历史 Windows 数据不会被写入。

```bash
uv sync
uv run sins-feas build
uv run sins-feas study configs/study.yaml
uv run sins-feas study configs/study.yaml --runs 2  # 快速烟雾测试
uv run sins-feas verify-injection configs/study.yaml  # 完整真值零误差接入检查
```

`study` 是唯一权威端到端入口。它按基础种子 `20251119` 展开可观测度、传递对准和组合导航矩阵，并在 `runs/study_<UTC>/` 保存真值与实际输入、统一导航输出、误差、15维状态诊断、统计 JSON/CSV、高分辨率 PNG、日志、配置快照、算法哈希和 XeLaTeX 报告。

`verify-injection` 只运行“加减速＋摇翼”分支：在一个算法实例中连续送入 200 Hz、470 s 的零误差输入，保留安装角，并在算法返回 `ALIGNMENT_END` 后的下一采样切换到组合导航。每次新建 `runs/injection_<UTC>/`，保存完整真值、真值检查 notebook、输入、`outputs/navigation.tsv`、`outputs/inspect_navigation.ipynb`、日志及 `phase_transitions.json`。输出 notebook 对比导航与真值的完整轨迹、切换附近轨迹和误差。该检查不生成研究矩阵或统计报告。

每次运行的共同真值集中放在 `runs/study_<UTC>/truth/transfer_alignment/` 和
`runs/study_<UTC>/truth/navigation/`，各试验的 `inputs/truth_*.tsv` 是指向它们的相对符号链接；
实际误差输入仍单独保存在各试验目录。本次运行专用的 `truth/inspect_truth.ipynb` 与真值
数据放在一起，可逐列查看两段轨迹、理想 IMU、GNSS 与主惯导真值；新项目按各自阶段另行制作。
Notebook 只读取产物，不修改数据，也不自动给出正确性结论。

轨迹段兼容 PSINS `trjsegment` 的 `uniform`、`accelerate`、`deaccelerate`、`headup`、`headdown`、`turnleft`、`turnright`、`rollleft`、`rollright`、`static`、`coturnleft`、`coturnright`、`8turn`、`sturn`、`climb`、`descent` 和 `user`。姿态为 `[pitch, roll, yaw]`，速度为 ENU，位置为 `[lat(rad), lon(rad), alt(m)]`；IMU 文件明确存储角增量和速度增量。
