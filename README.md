# SINS/GNSS 物理数据生成与导航接口

项目已实现配置驱动的 PSINS 连续轨迹真值、误差过程与受扰 IMU、主惯导、GNSS
物理观测生成。Python 核心包含参考公式和回归验证；C++17 导航静态库
`sins_navigation` 通过薄共享包装库接入 YAML 驱动的导航执行、模式切换和原始记录。
`generate` 仅生成数据；`navigate` 先生成再导航。算法健康及工程精度评定后置。

## 开始使用

在仓库根目录使用项目本地 Python 3.12 `.venv` 和 uv：

```bash
make sync
make lint test build
```

`make build` 使用 CMake 构建静态库 `sins_navigation` 和薄共享包装库。测试不生成研究运行目录；
MATLAB 对照测试只读引用 `tests/fixtures/reference/` 中的导出数据，缺失时明确跳过。

默认配置生成全部轨迹和所有实例中已启用的实验：

```bash
uv run python -m sins_feas generate configs/simulation.yaml
uv run python -m sins_feas navigate configs/simulation.yaml --jobs 4
```

运行生成分支示例配置：

```bash
uv run python -m sins_feas generate configs/generation_branches.yaml
```

查看输出与并发选项（全部实例和实验开关只取 YAML）：

```bash
uv run python -m sins_feas navigate --help
```

默认配置见[完整示例](configs/simulation.yaml)；[生成分支配置](configs/generation_branches.yaml)
覆盖代表性轨迹、误差 target、随机模型和作用范围。Monte Carlo 次数只取各实例
YAML 中的 `experiments.monte_carlo.runs`；默认示例的 `combined` 和
`transfer` 各运行 10 次。每次在 `runs/<simulation.id>/<run_id>/`
创建新目录，`index.md` 是人工入口，`manifest.json` 记录状态和文件哈希。
轨迹与实例各有离线交互页和 PNG，完整精度数据保存在 NPZ。
zero、typical 目录直接保存文件，仅 MC 保留编号目录。
配置路径、输出目录、运行名及并发选项详见[生成运行操作手册](docs/生成运行操作手册.md)。

## 规范与边界

- [通用仿真配置接口规范](docs/通用仿真配置接口规范.md)与
  [JSON Schema](schemas/simulation.schema.json)：唯一配置契约、单位和验证职责。
- [PSINS 轨迹发生器接口规范](docs/PSINS轨迹发生器接口规范.md)：轨迹段、数组和参考公式。
- [C++ 原生头文件](cpp/navi_algorithm.h)：导航算法接口，本轮保持原生算法不变。
- [NPZ 数据格式协议](docs/NPZ数据格式协议.md)：全部五类 NPZ 的字段、dtype、形状、单位和读取示例。
- [通用论证操作规范](docs/通用论证操作规范.md)：真值、接口、算法健康和工程精度的分层证据要求。

当前生成观测使用 RFU IMU 增量、ENU 速度和 BLH 位置；包装层仅转换增量为速率，
原样传递配置中的初始化格式枚举，由原生算法解释，不覆盖配置或另行重排观测。静态契约和公式核验不能证明导航算法健康或工程精度。
