# SINS/GNSS 配置契约与通用核心

当前提供配置驱动的 PSINS 理想轨迹、误差序列和物理观测生成；导航算法接入仍待实现。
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
运行依赖为 NumPy、PyYAML 和 jsonschema；pytest、Ruff 用于开发验证。
测试不生成运行目录。MATLAB 对照测试只读使用 `demo_windows/` 的已有参考数据，
缺失时明确跳过。`demo_windows/` 整体只读，不参与构建。

静态契约通过仅证明所覆盖的设计约束；公式核验不证明导航算法健康或工程精度。
生成完整示例（默认执行所有已启用实验，两个 MC 实例各 10 次）：

```bash
uv run python -m sins_feas generate
```

可用 `--instance combined`、`--experiment monte_carlo`、`--mc-runs 2` 筛选；每次在
`runs/` 下建立新目录，保存 NPZ 数据与 JSON 清单。输出为物理 RFU 增量、ENU 速度和
BLH 位置；C++ 轴序、GNSS 编码及导航模式由后续适配器处理。
研究任务应遵循 [通用论证操作规范](docs/通用论证操作规范.md)。更多说明见 [文档导航](docs/README.md)。
