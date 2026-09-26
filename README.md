# SINS/GNSS 配置契约与通用核心

当前处于接口设计阶段，运行支持待实现。新配置尚无端到端执行入口。
旧 CLI、仿真工作流、导航文件驱动和历史运行结果已移除。

项目保留：

- 唯一配置契约：[完整示例](configs/simulation.yaml)、[接口规范](docs/通用仿真配置接口规范.md)、[JSON Schema](schemas/simulation.schema.json)。
- Python PSINS 轨迹数学与公式核验：[核心说明](docs/PSINS轨迹发生器接口规范.md)。
- C++17 导航静态库 `sins_navigation`，公开 [原生头文件](cpp/navi_algorithm.h)。
- 构建、依赖管理、静态契约测试和核心回归测试。

使用项目本地 `.venv`、Python 3.12 和 uv：

```bash
make sync
make lint test build
```

`make build` 通过 CMake 生成 `build/libsins_navigation.a`（Windows 为对应静态库）。
运行依赖仅 NumPy；PyYAML、jsonschema、pytest、Ruff 用于开发验证。
测试不生成运行目录。MATLAB 对照测试只读使用 `demo_windows/` 的已有参考数据，
缺失时明确跳过。`demo_windows/` 整体只读，不参与构建。

静态契约通过仅证明所覆盖的设计约束；公式核验不证明导航算法健康或工程精度。
研究任务应遵循 [通用论证操作规范](docs/通用论证操作规范.md)。更多说明见 [文档导航](docs/README.md)。
