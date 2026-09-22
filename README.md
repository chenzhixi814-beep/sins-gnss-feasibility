# SINS/GNSS 自动论证工具链

该项目把导航算法包装为配置驱动、可复现、可批量运行的 Linux 工具链。当前参与构建的算法源码全部位于 `cpp/`，可直接手动调整；`demo_windows/legacy/` 仅作为历史归档，不参与配置、构建、运行或测试。历史 Windows 数据不会被写入。

```bash
uv sync
uv run sins-feas build
uv run sins-feas study configs/study.yaml
uv run sins-feas study configs/study.yaml --runs 2  # 快速烟雾测试
uv run sins-feas verify-injection configs/study.yaml  # 完整真值零误差接入检查
uv run sins-feas report runs/study_20260921T123709.002314Z  # 用实际运行目录替换示例
```

`study` 是当前研究矩阵的端到端入口。导航试次使用一条 0–470 s 真值和一个算法实例，收到传递对准完成响应后继续组合导航，必要时切纯惯导。切换配置相对于 120 s 的物理导航段起点计时；例如导航后 100 s 对应全局 220 s。单段传递对准工况单独保留为诊断案例，不用于重新初始化导航。在 `runs/study_<UTC>/` 保存真值与实际输入、完整导航输出、阶段记录、误差、15维状态诊断、统计 JSON/CSV、PNG、日志、配置快照、算法哈希和 `report/report.md`。报告中的图表链接指向同一运行目录下的 PNG。

`verify-injection` 只运行“加减速＋摇翼”分支：在一个算法实例中连续送入 200 Hz、470 s 的零误差输入，保留安装角，并在算法返回 `ALIGNMENT_END` 后的下一采样切换到组合导航。每次新建 `runs/injection_<UTC>/`，保存完整真值、真值检查 notebook、输入、`outputs/navigation.tsv`、`outputs/inspect_navigation.ipynb`、日志及 `phase_transitions.json`。输出 notebook 对比导航与真值的完整轨迹、切换附近轨迹和误差。该检查不生成研究矩阵或统计报告。

每次运行的完整共同真值保存在 `runs/study_<UTC>/truth/<机动名>/`，各连续导航试验的 `inputs/truth_*.tsv` 以相对符号链接引用同一真值；单段传递对准诊断数据位于其 `stages/transfer/` 子目录。实际误差输入单独保存在各试验目录。每条真值旁的 `inspect_truth.ipynb` 可逐列检查时间、姿态、速度、位置和理想传感器数据。
Notebook 只读取产物，不修改数据，也不自动给出正确性结论。

轨迹段兼容 PSINS `trjsegment` 的 `uniform`、`accelerate`、`deaccelerate`、`headup`、`headdown`、`turnleft`、`turnright`、`rollleft`、`rollright`、`static`、`coturnleft`、`coturnright`、`8turn`、`sturn`、`climb`、`descent` 和 `user`。姿态为 `[pitch, roll, yaw]`，速度为 ENU，位置为 `[lat(rad), lon(rad), alt(m)]`；IMU 文件明确存储角增量和速度增量。
