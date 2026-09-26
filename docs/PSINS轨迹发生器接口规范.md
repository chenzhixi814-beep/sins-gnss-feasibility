# PSINS 轨迹发生器接口规范

## 1. 唯一入口

所有新论证任务通过版本化 YAML 调用统一轨迹发生器：

```bash
uv run sins-feas generate-trajectory configs/trajectory.yaml
```

需要固定输出位置时：

```bash
uv run sins-feas generate-trajectory configs/trajectory.yaml --output runs/manual_reference
```

`--output` 目标必须是尚不存在的目录，禁止覆盖历史证据。当前接口版本为
`psins-trajectory-v1`。

`configs/trajectory.yaml` 是包含 `8turn` 的 MATLAB 一致性认证案例；
`configs/fixed_continuous_trajectory.yaml` 是既有 300 秒固定误差论证的任务轨迹。
两者使用同一接口和同一发生器；不应为了更换工况而修改发生器公式。

## 2. 与 MATLAB/PSINS 的一一映射

| YAML | MATLAB/PSINS | 单位 |
| --- | --- | --- |
| `sampling.imu_hz` | `ts = 1/imu_hz` | Hz / s |
| `trajectory.initial.attitude_deg` | `avp0(1:3)` | deg，顺序 `[pitch,roll,yaw]` |
| `trajectory.initial.velocity_enu_mps` | `avp0(4:6)` | m/s，顺序 `[VE,VN,VU]` |
| `latitude_deg, longitude_deg, altitude_m` | `avp0(7:9)` | deg, deg, m |
| `trajectory.segments[]` | 逐条 `trjsegment(...)` | 见下文 |
| Python `simulate_trajectory()` | MATLAB `trjsimu(...)` | 双精度 |

Python 实现逐公式复现 `trjsegment.m`、`trjsimu.m`、`a2mat.m`、`earth.m` 和
`iatt2c.m`。包括段首速度、匀速段阻尼、中点椭球更新、姿态更新、圆锥/划船逆补偿和
连续角输出归一化。不允许为某个任务另写固定地球半径、自定义位置积分或自定义 IMU
反演代替该接口。

## 3. 配置结构

```yaml
version: psins-trajectory-v1
output:
  name: psins_trajectory
  root: runs
sampling:
  imu_hz: 200
trajectory:
  initial:
    attitude_deg: [0, 0, 0]
    velocity_enu_mps: [0, 0, 0]
    latitude_deg: 30
    longitude_deg: 120
    altitude_m: 9000
  segments:
    - {type: uniform, duration_s: 0.005}
    - {type: accelerate, duration_s: 10, acceleration_mps2: 97.803267714}
    - {type: 8turn, rate_dps: 1, transition_s: 10}
```

根配置仅允许 `version`、`output`、`sampling` 和 `trajectory`；初始状态必须完整给出。
未支持的段类型、非有限数值、维度错误和无有效采样点的段会直接拒绝，不进行默认补值。

## 4. `trjsegment` 配置

- `uniform`：`duration_s`。
- `accelerate` / `deaccelerate`：`duration_s`, `acceleration_mps2`。
- `headup` / `headdown` / `turnleft` / `turnright` / `rollleft` / `rollright`：
  `duration_s`, `rate_dps`。
- `static`：`duration_s`, `deceleration_mps2`。
- `coturnleft` / `coturnright`：`duration_s`, `rate_dps`, `transition_s`。
- `8turn` / `sturn`：`rate_dps`, `transition_s`；持续时间由 PSINS 规则展开。
- `climb` / `descent`：`duration_s`, `rate_dps`, `uniform_s`。
- `user`：`duration_s`, 三轴 `rate_dps`, 三轴 `acceleration_mps2`。

字段含义和符号与 `trjsegment.m` 一致。`rate_dps` 是轨迹系角速度，不是欧拉角目标值；
`acceleration_mps2` 是轨迹系加速度。复合段展开后的每一个 `wat` 行都会写入运行产物。

## 5. 固定输出

每次生成新目录，包含：

- `trajectory_config.yaml`：本次实际配置快照。
- `expanded_wat.tsv`：展开后的 PSINS `wat` 行及段类型。
- `truth_avp.tsv`：`[pitch,roll,yaw,VE,VN,VU,lat,lon,alt,time]`。
- `truth_imu.tsv`：三轴角增量、三轴速度增量和时间。
- `segment_ids.tsv`：每拍对应的展开段编号。
- `metadata.json`：版本、参考实现、样本数、时间范围和文件 SHA-256。

IMU 文件保存每拍增量，不是 rad/s 和 m/s² 速率。姿态和经纬度为 rad，速度为
m/s，高度为 m。

## 6. MATLAB 一致性验收

参考 MATLAB 必须只调用原生 `trjsegment` 和 `trjsimu`，并导出 `trj.avp` 与
`trj.imu`。对比时要求行数、时间轴和列顺序完全一致，然后逐元素比较。当前
`configs/trajectory.yaml` 对应的 Windows MATLAB 参考共 212001 拍；实测 AVP 和 IMU
的最大差分别为 `5.1e-11` 和 `7.3e-16`，属于双精度舍入范围。
