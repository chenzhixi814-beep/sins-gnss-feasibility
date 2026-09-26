# PSINS 轨迹数学核心

本模块提供内存中的理想轨迹数学，不读取配置文件、不注入误差、不写运行产物。
[新配置契约](通用仿真配置接口规范.md) 的阶段编排、跨字段校验和执行适配尚未实现。

## 函数与单位

[src/sins_feas/trajectory.py](../src/sins_feas/trajectory.py) 提供：

- `expand_segments(segments, initial_speed)`：将运动段展开为 `Segment` 列表；
  `wat` 为 `[duration, initial_speed, wx, wy, wz, ax, ay, az]`，单位为 s、m/s、rad/s、m/s²。
- `simulate_trajectory(initial, segments, imu_hz)`：返回 `(imu, truth, segment_ids)`。
- `attitude_matrix(att)`：PSINS 3-1-2 姿态矩阵，从机体系到 ENU；输入 rad。
- `normalize_attitude(attitude)`：按 `iatt2c.m` 将 pitch 归一到 ±π/2，roll/yaw 到 ±π。
- `earth(position, velocity)`：椭球曲率、地球/运输角速度和重力计算；位置为 rad、rad、m，速度为 ENU m/s。

`initial` 显式提供 `attitude_deg`（pitch、roll、yaw）、`velocity_enu_mps`、
`latitude_deg`、`longitude_deg`、`altitude_m`。`imu_hz` 为正整数 Hz。
调用者负责提供有效、有限、维度正确的输入和至少一个有效采样点；核心不承担完整配置校验。

## 运动段

- `uniform`：`duration_s`。
- `accelerate` / `deaccelerate`：`duration_s`, `acceleration_mps2`。
- `headup` / `headdown` / `turnleft` / `turnright` / `rollleft` / `rollright`：`duration_s`, `rate_dps`。
- `static`：`duration_s`, `deceleration_mps2`。
- `coturnleft` / `coturnright`：`duration_s`, `rate_dps`, `transition_s`。
- `8turn` / `sturn`：`rate_dps`, `transition_s`；持续时间由 PSINS 规则展开。
- `climb` / `descent`：`duration_s`, `rate_dps`, `uniform_s`。
- `user`：`duration_s`, 三轴 `rate_dps`, 三轴 `acceleration_mps2`。

字段含义和符号对应 `trjsegment.m`。角速度和加速度定义在轨迹系。
段首速度跨段传递，复合段展开后按每行 `round(duration * imu_hz)` 采样。

## 数组与公式

| 返回值 | 形状 | 列与单位 |
| --- | --- | --- |
| imu | N×7 | 三轴角增量 rad、三轴速度增量 m/s、时间 s |
| truth | N×10 | pitch/roll/yaw rad、VE/VN/VU m/s、lat/lon rad、alt m、时间 s |
| segment_ids | N | 从 1 开始的展开段编号 |

时间从 `1/imu_hz` 开始，跨段连续，不包含 t=0 行。初态由调用者保存。
新契约需要的 t=0 真值及阶段适配不由此核心自动生成。

实现保留 `trjsegment.m`、`trjsimu.m`、`a2mat.m`、`earth.m`、`iatt2c.m` 的数学：
匀速段阻尼、中点椭球更新、姿态更新、圆锥/划船逆补偿和姿态归一化。
不得通过修改这些公式或暗加误差去贴合导航输出。

## 核验

[truth_certification.py](../src/sins_feas/truth_certification.py) 中
`reference_simulate(initial, segments, imu_hz)` 使用单独的积分公式翻译；
`certify_trajectory(initial, segments, imu_hz, tolerance=2e-12)` 返回通过状态、
样本数、IMU/AVP 最大绝对差和段编号一致性。参考翻译共享地球、姿态及运动段数学，
不能将该比较视为完全独立的物理真值证明。

`make test` 覆盖运动段、样本维数、连续时间轴、角度归一化与公式比较。
[MATLAB 测试夹具](../tests/fixtures/matlab_trajectory.json) 描述 200 Hz、212001 拍案例。
测试只读加载 `demo_windows/project-PSINS/demos/reference/` 中的
`reference_truth_avp.csv` 和 `reference_imu.csv`，任一缺失均明确跳过。
AVP 和 IMU 逐元素绝对容差分别为 `1e-10` 和 `1e-12`。
核验只用于保留核心的回归，不产生导航仿真或工程精度结论。
