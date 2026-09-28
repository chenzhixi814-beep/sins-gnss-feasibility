# NPZ 数据格式协议

本文是 `simulation-artifacts-v3` 实际写入数组的协议。修改或新增 NPZ 字段时必须同步更新
本文和回归测试。所有文件均为 `numpy.savez_compressed` 压缩归档，不含 object 数组；
以 `np.load(path, allow_pickle=False)` 读取。本文 dtype 是 NumPy dtype 名称，
`bool` 即 `np.bool_`；标量形状为 `()`，不等于 `(1,)`。

## 位置、关联与时间

每次运行新建 `<output-root>/<simulation.id>/<run_id>/`，旧运行目录不迁移、不覆盖。
`generate` 保存前三类 NPZ；`navigate` 内部执行相同生成流程，再保存后两类。

| 文件 | 相对运行根目录的位置 |
| --- | --- |
| truth.npz | `trajectories/<trajectory_id>/truth.npz` |
| observations.npz、errors.npz | `cases/<instance_id>/zero/`、`cases/<instance_id>/typical/` 或 `cases/<instance_id>/monte_carlo/<编号>/` |
| alignment.npz、navigation.npz | 与该试次 observations.npz 同目录 |

MC 编号从 `0001` 开始，至少四位；zero、typical 的内部试次号为 1，路径不含编号。
实例通过配置的 `trajectory` 关联共享真值；原始配置和规范化配置在运行根目录。
`record.json`、`navigation_record.json` 和 `manifest.json` 提供路径、计数、哈希和失败记录。
生成失败时两个试次生成 NPZ 可以缺失；导航进程异常时两个导航 NPZ 可以缺失或仅有部分，
必须结合导航记录、退出码与日志读取，不能把“文件存在”当作试次执行完成。
成功写出的每类文件均含本文规定的全部固定键；只有 `source_*` 键随启用源变化。

设 IMU 频率为 `H` Hz，周期 `dt=1/H`，总共 `N` 拍，全局时间从 0 开始且跨阶段连续。

| 数据 | 行数 | 第 k 行（Python 从 0 起）对应时间 |
| --- | ---: | --- |
| 真值 imu、物理观测、逐拍导航 | N | `(k+1)/H`，不含 t=0 |
| 真值 avp、stage_id、segment_id | N+1 | `k/H`，含 t=0 |
| 所有误差时序 | N+1 | `k/H`，含 t=0 |

导航 `sample_index` 从 **1** 开始，等于观测行号加 1，也等于相应真值 AVP 的行号。
`navigation.time_s` 直接复制物理 `imu[:,6]`；不使用原生算法计数重建时间。
误差文件不重复保存时间，应读取关联 `truth.avp[:,9]`。

全局 AVP 顺序为 `[pitch, roll, yaw, VE, VN, VU, lat, lon, alt]`：
前三列单位 rad；速度为东、北、天（ENU），m/s；纬度、经度为 rad，高度 m。
IMU 轴为右、前、上（RFU），各行保存采样区间增量。

## truth.npz

用途：一条轨迹的共享理想运动数据。数组无缺失值。

| 键 | dtype | 形状 | 列或元素含义 |
| --- | --- | --- | --- |
| imu | float64 | (N,7) | 0–2：RFU 角增量 rad；3–5：RFU 速度增量 m/s；6：末端全局时间 s |
| avp | float64 | (N+1,10) | 0–8：上述 AVP；9：全局时间 s；第 0 行为显式初值 |
| stage_id | int64 | (N+1,) | 第 0 项为 0，其后为配置 stages 的一基编号 |
| segment_id | int64 | (N+1,) | 第 0 项为 0，其后为展开运动段的一基编号 |

阶段和展开段对应 `segments.csv`；零时长段不占采样行。真值 IMU 第 k 行对应真值
AVP 第 k+1 行的时刻，不能直接与 AVP 第 k 行拼接。

## observations.npz

用途：一次实验的物理传感器输入。每个数组首维均为 N，不含 t=0。

| 键 | dtype | 形状 | 列或元素含义 |
| --- | --- | --- | --- |
| imu | float64 | (N,7) | 与真值 imu 相同列序和单位，包含安装、挠曲、加性误差；每拍有效 |
| master | float64 | (N,10) | 0–8：AVP；9：计划发送时间 s |
| gnss | float64 | (N,7) | 0–2：VE,VN,VU，m/s；3–5：lat,lon,alt，rad,rad,m；6：发送时间 s |
| master_valid | bool | (N,) | 此拍有有效主惯导观测，可提交给算法 |
| gnss_valid | bool | (N,) | 此拍有有效 GNSS 观测，可提交给算法 |
| master_read_time | float64 | (N,) | 主惯导计划发送时的延迟读取时间 s，非计划拍为 NaN |

主惯导计划拍为 `H/Freq_master_update` 的整数倍；GNSS 计划拍为
`H/Freq_meaupdate` 的整数倍。非发送拍的 master、gnss 全行为 NaN，掩码为 false。
主惯导读取时刻 = 发送时刻 − 本拍延迟；AVP 是该读取时刻的插值，并在发送拍施加速度误差。
延迟读取越过轨迹起点时：master 的 0–8 列为 NaN，9 列仍保存计划发送时刻，
master_read_time 保留负值，master_valid 为 false。不得把发送时间误认为 AVP 真值时间，
也不得在导航层重复施加延迟或误差。当前 GNSS 无独立丢包模型，有计划发送则有效。

这里描述的是 **NPZ 的固定物理格式**。包装层把 IMU 前六列除以配置周期，得到 rad/s
角速度和 m/s² 比力，不重排分量；GNSS 按原列复制速度和位置。YAML 中的
`Imu_Data_Mode`、`Gps_Data_Mode` 原样映射到原生枚举，由算法解释。
例如 YAML 选择 `ecef` 不意味着 NPZ 已转换为 ECEF；包装层不增加格式匹配检查，
不覆盖配置，也不自动转换格式。GNSS 有效拍外触发设置 Pulse/Data/LCT；内触发设置
LCT，由原生代码产生 Pulse/Data。DOP 三项固定占位 1.0、卫星数 8，均记录在导航记录中。
主惯导只有 AVP 观测，原生结构额外的 omgxyz_master、accxyz_master 保持零初值。

## errors.npz

用途：可追溯误差源及 target 汇总，全部在含 t=0 的 N+1 全局网格上。

| 键 | dtype | 形状 | 含义 |
| --- | --- | --- | --- |
| source_\<源ID\> | float64 | (N+1,D) | 对应启用源经 activation 掩码后的误差；D 由 target 决定 |
| error_\<target下划线名\> | float64 | (N+1,D) | 同 target 的所有源之和；将 target 的点替换为下划线 |
| flexure_rate_arcmin_s | float64 | (N+1,3) | 挠曲旋转矢量三分量变化率，arcmin/s |

例如 `imu.gyro_additive` → `error_imu_gyro_additive`；源 `gyro_repeatability` →
`source_gyro_repeatability`（源 ID 原样保留）。所有八个 `error_*` 键总是存在，
未激活或无源时为零；禁用源没有 `source_*` 键，启用源在 zero 实验仍有全零数组。
`t` 型源随时间变化，`n` 型源单次取值在时间网格广播后再施加 activation，
因此不能把 `n` 型源数组误认为 MC 试次轴。没有 NaN/−1 缺失编码。

| target | D | 各列顺序/含义 | 单位 |
| --- | ---: | --- | --- |
| imu.gyro_additive | 3 | R,F,U 陀螺加性误差 | deg/h |
| imu.accel_additive | 3 | R,F,U 加速度计加性误差 | m/s² |
| imu.mounting | 3 | RFU 基准三轴安装旋转矢量分量（不是欧拉角） | arcmin |
| imu.flexure | 3 | RFU 基准三轴挠曲旋转矢量分量（不是欧拉角） | arcmin |
| master.delay | 1 | 主惯导读取延迟 | s |
| master.velocity | 3 | E,N,U 速度误差 | m/s |
| gnss.velocity | 3 | E,N,U 速度误差 | m/s |
| gnss.position | 3 | E,N,U 位置扰动，转换后注入 BLH | m |

误差源单位与观测存储单位不同：例如 gyro_additive 的 deg/h 在生成 IMU 时转为 rad 增量。
挠曲变化率由模型给出并受相同 activation 掩码控制，不是对已掩码挠曲数组跨边界做差分。

## alignment.npz

用途：记录实际装订初值、一次原生初始化返回值和首次对准完成事件，不是额外时间序列。

| 键 | dtype | 形状 | 含义 |
| --- | --- | --- | --- |
| initial_avp | float64 | (9,) | 调用前按 initial_input 解析的 AVP，角度已从 deg 转 rad |
| origin_blha | float64 | (4,) | lat rad、lon rad、alt m、azimuth rad |
| initialization_return | int64 | () | 原生 initial_navigation 返回值：1 成功、0 失败 |
| alignment_end_seen | bool | () | 是否实际收到首次 ALIGNMENT_END |
| alignment_end_sample | int64 | () | 事件的一基全局样本编号；无事件为 −1 |
| alignment_end_time_s | float64 | () | 事件样本的全局时间 s；无事件为 NaN |
| alignment_attitude_rad | float64 | (3,) | 事件后内部 Att 的 pitch、roll、yaw；无事件全 NaN |
| alignment_avp | float64 | (9,) | 事件后内部 AVP 快照；无事件全 NaN |

若事件样本号为 s，则 alignment_avp 等于 navigation.state_avp[s−1]，事件时间等于
navigation.time_s[s−1]，该拍 phase_response 为 2。首次事件拍仍发对准命令；下一拍
才发 after_alignment。初值仅装订一次；原生代码在运行中对输入结构的修改持续保留。
没有对准完成事件时不从真值或最后状态补造结果。

## navigation.npz

用途：每次原生 main_navigation 调用一行，N 行对应全部物理 IMU 样本。

| 键 | dtype | 形状 | 含义/单位 |
| --- | --- | --- | --- |
| sample_index | int64 | (N,) | 一基全局样本号，1…N |
| time_s | float64 | (N,) | 全局时间 s |
| phase_command | int64 | (N,) | 本拍调用前实际发出的原生命令 |
| phase_response | int64 | (N,) | main_navigation 实际返回枚举 |
| error_code | int64 | (N,) | 调用后 INTERNAL.NaviKfMat.Error_Code，含提前返回拍 |
| state_avp | float64 | (N,9) | 调用后内部 SINSdata.Att、Venu、Lat/Lon/Alt 快照，AVP 列序 |
| output_avp | float64 | (N,9) | 实际刷新的 NAVI_OUTPUT.Att.ENUtoRFU_312、Avp_n.Vel/Pos，AVP 列序 |
| output_written | bool | (N,) | 此拍原生 navigation_output 是否被调用 |
| imu_sent | bool | (N,) | 本拍设置 IMU.Data_flg 并提交 IMU；当前全 true |
| master_sent | bool | (N,) | 本拍提交有效主惯导数据；等于 master_valid |
| gnss_sent | bool | (N,) | 本拍提交有效 GNSS 数据；等于 gnss_valid |
| counter_sins | int64 | (N,) | 调用后 SINSdata.Num_SINS，原生惯导更新计数 |
| counter_kalman | int64 | (N,) | 调用后 NaviKfMat.Kalman_total_Cnt，原生累计滤波计数 |
| counter_gnss_pulse | int64 | (N,) | 调用后 NaviKfMat.Pulse_Cnt，原生脉冲计数 |
| counter_gnss_data | int64 | (N,) | 调用后 NaviKfMat.Data_Cnt，原生 GNSS 数据计数 |
| gyro_bias_rad_s | float64 | (N,3) | SINSdata.Inseb 的 RFU 三轴补偿量，rad/s |
| accel_bias_mps2 | float64 | (N,3) | SINSdata.Insdb 的 RFU 三轴补偿量，m/s² |

output_written 由当前原生 main_navigation 的输出分支确定：SINS_ING、INAV_ING，
以及启用 `lat_is_available_in_alignment` 时的 ALIGNMENT_END；未刷新行的 output_avp
全为 NaN，不沿用上次输出。state_avp 即使尚未对准也保留原生状态（包括零值）。
原生计算产生的 NaN/Inf 原样保存；不能单凭数值有限判定有效或精度合格。
输入 sent/valid 仅说明提交，不表示算法已消费、滤波更新成功或结果精度合格。
计数原样拓宽为 int64，不修正、不强制单调、不用它们替代全局样本编号；原生可能重置计数。

### 命令、回令与故障码

| 命令值 | 原生枚举 | YAML 模式 |
| ---: | --- | --- |
| 0 | STANDBY_ZER | 本执行器不发送 |
| 1 | ALIGNMENT_ONE | 起始对准 |
| 2 | PRESINS_TWO | presins |
| 3 | SINS_THR | sins |
| 4 | INAV_FOU | integrated |

| 回令值 | 原生枚举 | 含义 |
| ---: | --- | --- |
| 0 | STAERROR | 状态错误或输入/初始化条件不满足 |
| 1 | ALIGNMENT_ING | 对准进行中 |
| 2 | ALIGNMENT_END | 对准完成 |
| 3 | PRESINS_ING | 射前导航 |
| 5 | SINS_ING | 惯性导航 |
| 6 | INAV_ING | 组合导航 |
| 7 | WAITTING_MASTER | 等待主惯导 |
| 8 | PRECISION_KEEPING | 原生精度保持状态名，非本项目精度评定 |

| error_code 值（十六进制） | 原生枚举 | 原生含义 |
| --- | --- | --- |
| FF | INI_FAILURE | 初始化失败 |
| 00 | INIT_FINISHED | 初始化完成 |
| 01 | ALIGNMENT_PROCESSING | 初始对准 |
| 02 | PRE_LAUNCH_PROCESSING | 射前导航 |
| 03 | SINS_PROCESSING | 惯性导航 |
| 04 | SINS_GNSS_PROCESSING | 组合导航 |
| 05 | SINS_GNSS_CONVERGENT | 原生组合收敛标志 |
| 06 | SINS_GNSS_DIVERGENT | 原生组合发散标志 |
| 07 | MATRIX_SINGULAR | 矩阵不可逆 |
| 08 | GPS_SHORT_TERM_LOSS | 短时无效 |
| 09 | GPS_LONG_TERM_LOSS | 长时无效 |
| 0A | SINS_GPS_RESET | 重新组合 |
| 0B | PULSE_CYCLE_UNDER_FRE | 外频标脉冲频率过低 |
| 0C | DATA_CYCLE_UNDER_FRE | 外频标数据频率过低 |
| 0D | PULSE_DATA_CYCLE_UNDER_FRE | 外频标脉冲与数据频率均过低 |
| 0E | PULSE_CYCLE_OVER_FRE | 外频标脉冲频率过高 |
| 0F | DATA_CYCLE_OVER_FRE | 外频标数据频率过高 |
| 10 | PULSE_DATA_CYCLE_OVER_FRE | 外频标脉冲与数据频率均过高 |
| 11 | LCT_CYCLE_UNDER_FRE | 内频标定位标志频率过低 |
| 12 | LCT_CYCLE_OVER_FRE | 内频标定位标志频率过高 |
| 13 | SINS_RESET | 惯导重置 |

这些是原生枚举的名称与值；不是本工具自动得出的健康或精度结论。

### 控制与记录

开关时间必须在配置 IMU 网格上。全局开关用 `at_s*H`，相对开关用首次对准结束样本号
加 `at_s*H` 解析；不使用预计对准时长。`navigation_record.json` 保留 YAML 控制、
每项 resolved_sample 及状态：executed、before_alignment、conflict、out_of_range、
alignment_not_completed、already_elapsed。尚未解析的相对样本号为 −1。
对准完成前到期的开关标 before_alignment；完成后同拍多个开关全部标 conflict。
与自动 after_alignment 同拍时自动切换执行，手动开关
标 conflict；相对零偏移在事件被发现时已过调用前时机，标 already_elapsed。
开关越界或对准未完成只留证，不补发、重排或改模式；“执行完成”仅表示处理了全部样本。

导航记录还包括全部 14 项初始化参数、实际原生枚举值、初值、调用数、字段 dtype/shape、
AVP 列说明、观测/结果/源码/共享库哈希、进程退出码和日志哈希。进程异常中止时不能确认
调用完成数量，相应计数为 JSON null，不伪造为 0 或 N。日志保存原生及 Python stdout/stderr。

## 读取示例

先将 `run_dir` 设为实际运行目录 Path 或字符串，`trajectory_id`、`instance_id` 设为该运行
中已成功执行 zero 导航试次的 ID。以下示例覆盖全部五类文件（MC 改用编号目录）。

```python
from pathlib import Path
import numpy as np

run_dir = Path(run_dir)
trial_dir = run_dir / "cases" / instance_id / "zero"
with np.load(run_dir / "trajectories" / trajectory_id / "truth.npz",
             allow_pickle=False) as truth:
    truth_avp = truth["avp"]
    error_time = truth_avp[:, 9]
    assert len(truth["imu"]) + 1 == len(truth_avp)
with np.load(trial_dir / "observations.npz", allow_pickle=False) as obs:
    valid_master = obs["master"][obs["master_valid"]]
    valid_gnss = obs["gnss"][obs["gnss_valid"]]
    delayed_read_time = obs["master_read_time"][obs["master_valid"]]
    observation_time = obs["imu"][:, 6]
with np.load(trial_dir / "errors.npz", allow_pickle=False) as errors:
    gyro_error_deg_h = errors["error_imu_gyro_additive"]
    assert len(gyro_error_deg_h) == len(error_time)
with np.load(trial_dir / "alignment.npz", allow_pickle=False) as alignment:
    event_sample = int(alignment["alignment_end_sample"])
    event_seen = bool(alignment["alignment_end_seen"])
with np.load(trial_dir / "navigation.npz", allow_pickle=False) as nav:
    np.testing.assert_array_equal(nav["time_s"], observation_time)
    refreshed = nav["output_written"]
    output_avp = nav["output_avp"][refreshed]
    output_time = nav["time_s"][refreshed]
    state_velocity_enu = nav["state_avp"][:, 3:6]
    if event_seen:
        assert nav["phase_response"][event_sample - 1] == 2
        alignment_state = nav["state_avp"][event_sample - 1]
```
