# SINS/GNSS 自动论证工具链

该项目把导航算法包装为配置驱动、可复现、可批量运行的 Linux 工具链。当前参与构建的算法源码全部位于 `cpp/`，可直接手动调整；`demo_windows/legacy/` 仅作为历史归档，不参与配置、构建、运行或测试。历史 Windows 数据不会被写入。

```bash
uv sync
uv run sins-feas build
uv run sins-feas run configs/demo_490s.yaml
uv run sins-feas zero configs/zero_error.yaml
uv run sins-feas monte-carlo configs/monte_carlo.yaml   # 默认 100 次
```

快速检查可用 `--runs 2`。每次试验在 `runs/<name>/` 下保存解析后的配置、四类输入、统一导航输出、错误数据、统计 JSON、PNG、HTML、PDF、日志和当前 `cpp/` 算法源码的运行前后哈希清单。

轨迹段兼容 PSINS `trjsegment` 的 `uniform`、`accelerate`、`deaccelerate`、`headup`、`headdown`、`turnleft`、`turnright`、`rollleft`、`rollright`、`static`、`coturnleft`、`coturnright`、`8turn`、`sturn`、`climb`、`descent` 和 `user`。姿态为 `[pitch, roll, yaw]`，速度为 ENU，位置为 `[lat(rad), lon(rad), alt(m)]`；IMU 文件明确存储角增量和速度增量。
