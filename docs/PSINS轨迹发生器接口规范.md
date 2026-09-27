# PSINS 轨迹 YAML 指南

本指南面向编写 `simulation-config-v2` 配置的使用者和 AI agent，说明如何在
`trajectories.<id>` 下定义初始状态、阶段和 PSINS 运动段。字段和取值范围以
[JSON Schema](../schemas/simulation.schema.json) 为准；严格 YAML 原文规则及整体配置入口见
[通用仿真配置接口规范](通用仿真配置接口规范.md)。本指南示例是轨迹对象片段，可复制到完整配置
的 `trajectories` 下。

## 轨迹结构与状态约定

最小可用轨迹包含非空说明、正整数采样频率、完整初值和至少一个阶段；阶段必须至少有一个运动段。
下面是完整且可复制的 `trajectories` 内容：

```yaml
trajectories:
  straight:
    description: 从静止开始的 10 秒匀速轨迹
    sampling:
      imu_hz: 200
    initial:
      attitude_deg: [0, 0, 0]
      velocity_enu_mps: [0, 0, 0]
      latitude_deg: 30
      longitude_deg: 120
      altitude_m: 9000
    stages:
      - id: cruise
        segments:
          - type: uniform
            duration_s: 10
```

字段含义和数组顺序如下：

| 字段 | 顺序 / 单位 | 说明 |
| --- | --- | --- |
| `description` | 非空字符串 | 说明轨迹用途或工况 |
| `sampling.imu_hz` | 正整数 Hz | 采样频率，`dt = 1 / imu_hz` |
| `initial.attitude_deg` | `[pitch, roll, yaw]`，deg | PSINS 姿态顺序；不是 `[roll, pitch, yaw]` |
| `initial.velocity_enu_mps` | `[VE, VN, VU]`，m/s | 东、北、天速度分量 |
| `initial.latitude_deg` | deg，严格位于 -90 与 90 之间 | 大地纬度；两极不接受 |
| `initial.longitude_deg` | deg，范围 [-180, 180] | 经度 |
| `initial.altitude_m` | m | 椭球高 |
| `stages[].id` | 小写 ID | 同一轨迹内唯一，匹配 `^[a-z][a-z0-9_]*$` |
| `stages[].segments` | 有序运动段数组 | 各段按数组顺序连续执行 |

`initial` 是全局 `t=0` 状态。当前生成器把全部阶段中的 `segments` 按 YAML 数组顺序展平，连续调用
一次轨迹发生器；阶段边界不重置姿态、速度、位置或时间。阶段 ID 只用于标记样本所属阶段，名称
（即使叫 `alignment`）也不会开始、结束或触发对准。

输出真值包含显式的 `t=0` 初值，之后每拍对应 `dt, 2dt, ...`；理想 IMU 增量对应传播后的各拍，
时间列从 `dt` 开始。采样按运动段展开后的每一行计算 `round(行时长 × imu_hz)`，Python 半整数按
偶数舍入。复合段可能展开成多行，且其中某行可能舍入为零拍；配置语义检查要求每个 YAML 运动段
累计后至少增加一个样本。阶段起止样本由展开后行的样本数累计得到，不能只用配置时长乘频率估计。

## 运动段

下列片段均是可复制到 `stages[].segments` 的单个数组元素。一个配置可以按需要排列和组合不同类型。
所有段时长 `duration_s`、转弯滚转过渡 `transition_s`、角速度幅值 `rate_dps` 和加/减速度幅值
均须大于 0；`uniform_s` 允许为 0，但必须显式填写。Schema 不允许段对象带有表中未列出的额外字段。

### 直线和速度变化

#### `uniform`：匀速

```yaml
- type: uniform
  duration_s: 10
```

`duration_s` 是时长（秒）。匀速段保持该段开始时的速度方向和速度大小；PSINS 数学核心中的匀速阻尼
用于贴合该段参考速度。

#### `accelerate`：加速

```yaml
- type: accelerate
  duration_s: 5
  acceleration_mps2: 1.2
```

`acceleration_mps2` 是正的纵向加速度幅值（m/s²）；该段沿轨迹前向增加速度。

#### `deaccelerate`：减速

```yaml
- type: deaccelerate
  duration_s: 5
  acceleration_mps2: 1.2
```

字段名按当前 Schema 拼作 `deaccelerate`。`acceleration_mps2` 仍写正幅值，类型决定沿纵向减速。

#### `static`：制动后静止

```yaml
- type: static
  duration_s: 10
  deceleration_mps2: 2
```

`deceleration_mps2` 是正的制动加速度幅值（m/s²）。实现先按当前速度和制动量展开减速，再补足静止段；
展开总时长为 `max(duration_s, 制动时间)`。因此 `duration_s` 代表期望的总时长下限，若制动时间更长，
实际展开时长也更长。它依赖段首速度；若段首已静止，展开为静止时长。

### 单轴姿态机动

以下六类均要求 `duration_s`（秒）和正的 `rate_dps`（deg/s）。`rate_dps` 写幅值，方向由 `type` 决定。
角速度定义于轨迹系，不是姿态角目标值。

#### `headup`：抬头

```yaml
- type: headup
  duration_s: 3
  rate_dps: 2
```

俯仰角速度沿正向；按当前速度加入对应的向上向心加速度项。

#### `headdown`：低头

```yaml
- type: headdown
  duration_s: 3
  rate_dps: 2
```

俯仰角速度与 `headup` 反向。

#### `turnleft`：左转

```yaml
- type: turnleft
  duration_s: 8
  rate_dps: 1
```

偏航角速度沿左转方向，同时按当前速度加入转弯向心加速度项。

#### `turnright`：右转

```yaml
- type: turnright
  duration_s: 8
  rate_dps: 1
```

偏航角速度与 `turnleft` 反向。

#### `rollleft`：左滚

```yaml
- type: rollleft
  duration_s: 2
  rate_dps: 5
```

沿轨迹系横滚轴施加左滚角速度，不额外指定平移加速度。

#### `rollright`：右滚

```yaml
- type: rollright
  duration_s: 2
  rate_dps: 5
```

横滚角速度与 `rollleft` 反向。

### 复合转弯和爬升

#### `coturnleft` / `coturnright`：协调转弯

```yaml
- type: coturnleft
  duration_s: 20
  rate_dps: 1
  transition_s: 3
```

```yaml
- type: coturnright
  duration_s: 20
  rate_dps: 1
  transition_s: 3
```

`duration_s` 是主体偏航转弯时长；`transition_s` 是进入和退出转弯时各自的滚转过渡时长。左转依次
左滚、左转、右滚回正；右转依次右滚、右转、左滚回正。总时长为
`duration_s + 2 × transition_s`。两项时长和转弯速率均须为正。

#### `8turn`：双向 8 字转弯

```yaml
- type: 8turn
  rate_dps: 1
  transition_s: 3
```

由左、右各一次 360° 协调转弯组成，不接受 `duration_s`。总时长为
`720 / rate_dps + 4 × transition_s` 秒。

#### `sturn`：S 转弯

```yaml
- type: sturn
  rate_dps: 1
  transition_s: 3
```

按 PSINS 原生顺序展开为六次协调转弯，转角依次为右 90°、左 180°、右 90°、左 90°、右 180°、左 90°；
不接受 `duration_s`。总偏航转角绝对值为 720°，总时长为
`720 / rate_dps + 12 × transition_s` 秒。

#### `climb`：爬升

```yaml
- type: climb
  duration_s: 4
  rate_dps: 2
  uniform_s: 6
```

先抬头 `duration_s` 秒，再保持 `uniform_s` 秒，最后低头 `duration_s` 秒。`uniform_s` 必须出现，
即使不需要中间平飞也写 `uniform_s: 0`。总时长是 `2 × duration_s + uniform_s`。

#### `descent`：下降

```yaml
- type: descent
  duration_s: 4
  rate_dps: 2
  uniform_s: 6
```

先低头，再保持，最后抬头；三段时长和 `climb` 相同。`uniform_s` 同样必须显式填写且可为 0。

### 自定义运动

#### `user`：自定义角速度和加速度

```yaml
- type: user
  duration_s: 2
  rate_dps: [0.5, -0.2, 1.0]
  acceleration_mps2: [0.1, 0.0, -0.05]
```

`rate_dps` 是轨迹系三轴角速度向量，单位 deg/s；`acceleration_mps2` 是同一轨迹系三轴加速度向量，
单位 m/s²。两者都必须恰有三个数，分量允许为正、负或零；数组按 PSINS 轨迹轴顺序 `[x, y, z]`，
不可将标量幅值写成三轴向量。

## 数学核心和输出

配置加载和语义检查由配置层负责；轨迹生成阶段按阶段、运动段顺序提取运动段，将唯一的 `initial`、
展平后的段列表和 `sampling.imu_hz` 传给数学核心。核心函数本身不读取 YAML。当前理想轨迹输出的
主要数组为：

| 数组 | 形状 | 列 / 内容 |
| --- | --- | --- |
| IMU 增量 | `N × 7` | 三轴角增量 rad、三轴速度增量 m/s、时间 s；时间为 `dt` 到 `N × dt` |
| 数学核心 `truth` | `N × 10` | 传播后的 `[pitch, roll, yaw]` rad、`[VE, VN, VU]` m/s、`[lat, lon]` rad、alt m、时间 s |
| 配置生成器 AVP 真值 | `(N+1) × 10` | 在核心 `truth` 前添加 `t=0` 初值；字段顺序同上 |
| 段编号 | 核心为 `N`；配置生成器含初值为 `N+1` | 展开段编号从 1 起；生成器用 0 标记 t=0 初值 |

数学实现保留 PSINS `trjsegment.m`、`trjsimu.m`、`a2mat.m`、`earth.m` 和 `iatt2c.m` 的核心公式，
包括匀速阻尼、中点椭球更新、姿态更新、圆锥/划船逆补偿和姿态归一化。公式核验和 MATLAB 参考比较
用于核心回归；它们不能单独证明完整配置接口正确、导航算法健康或工程精度合格。详细核验边界见
[通用论证操作规范](通用论证操作规范.md)及
[`truth_certification.py`](../src/sins_feas/truth_certification.py)。
