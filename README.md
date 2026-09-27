# SINS/GNSS 物理数据生成与导航接口

项目已实现配置驱动的 PSINS 连续轨迹真值、误差过程与受扰 IMU、主惯导、GNSS
物理观测生成。Python 核心包含参考公式和回归验证；C++17 导航静态库
`sins_navigation` 已可构建，但生成数据尚未接入导航执行、模式切换与精度评定。
配置中的导航初始化和控制字段用于保持 v2 契约，不代表生成时执行导航。

## 开始使用

在仓库根目录使用项目本地 Python 3.12 `.venv` 和 uv：

```bash
make sync
make lint test build
```

`make build` 使用 CMake 构建 `sins_navigation`。测试不生成研究运行目录；
MATLAB 对照测试只读引用 `demo_windows/` 中已有数据，缺失时明确跳过。

默认配置生成全部轨迹和所有实例中已启用的实验：

```bash
uv run python -m sins_feas generate
```

运行生成分支示例配置：

```bash
uv run python -m sins_feas generate configs/generation_branches.yaml
```

查看筛选与输出选项：

```bash
uv run python -m sins_feas generate --help
```

默认配置见[完整示例](configs/simulation.yaml)；[生成分支配置](configs/generation_branches.yaml)
覆盖代表性轨迹、误差 target、随机模型和作用范围。Monte Carlo 次数只取各实例
YAML 中的 `experiments.monte_carlo.runs`；默认示例的 `combined` 和
`transfer` 各运行 10 次。每次在 `runs/<simulation.id>/<run_id>/`
创建新目录，`index.md` 是人工入口，`manifest.json` 记录状态和文件哈希。
轨迹与实例各有离线交互页和 PNG，完整精度数据保存在 NPZ。
配置路径、筛选、输出目录、运行名及产物字段详见[生成运行操作手册](docs/生成运行操作手册.md)。

## 规范与边界

- [通用仿真配置接口规范](docs/通用仿真配置接口规范.md)与
  [JSON Schema](schemas/simulation.schema.json)：唯一配置契约、单位和验证职责。
- [PSINS 轨迹发生器接口规范](docs/PSINS轨迹发生器接口规范.md)：轨迹段、数组和参考公式。
- [C++ 原生头文件](cpp/navi_algorithm.h)：待接入的导航算法接口。
- [通用论证操作规范](docs/通用论证操作规范.md)：真值、接口、算法健康和工程精度的分层证据要求。

当前生成观测使用 RFU IMU 增量、ENU 速度和 BLH 位置；C++ 轴序与 GNSS 编码由后续
适配器处理。静态契约和公式核验不能证明导航算法健康或工程精度。
