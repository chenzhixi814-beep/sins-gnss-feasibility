# PSINS Trajectory YAML Guide

This guide explains how to define an initial state, stages, and PSINS motion segments under
`trajectories.<id>` in a `simulation-config-v2` configuration. The
[JSON Schema](../schemas/simulation.schema.json) defines fields and bounds. See the
[simulation configuration specification](simulation_configuration_spec.md) for strict YAML source
rules and the full configuration entry point. The examples here are trajectory fragments that can
be copied into a complete configuration under `trajectories`.

## Trajectory structure and state conventions

A minimal trajectory needs a nonempty description, positive integer sample rate, complete initial
state, and at least one stage. Every stage needs at least one motion segment. This is a complete
copyable `trajectories` value:

```yaml
trajectories:
  straight:
    description: Ten seconds of uniform motion from rest
    sampling:
      imu_hz: 200
    initial:
      attitude_deg: [0, 0, 0]
      speed_mps: 0
      latitude_deg: 30
      longitude_deg: 120
      altitude_m: 9000
    stages:
      - id: cruise
        segments:
          - type: uniform
            duration_s: 10
```

| Field | Order / unit | Meaning |
| --- | --- | --- |
| `description` | Nonempty string | Purpose or scenario of the trajectory |
| `sampling.imu_hz` | Positive integer Hz | Sample rate; `dt = 1 / imu_hz` |
| `initial.attitude_deg` | `[pitch, roll, yaw]`, deg | PSINS attitude order, not `[roll, pitch, yaw]` |
| `initial.speed_mps` | Nonnegative scalar, m/s | Initial speed along body forward |
| `initial.latitude_deg` | deg, strictly between -90 and 90 | Geodetic latitude; poles are invalid |
| `initial.longitude_deg` | deg, within [-180, 180] | Longitude |
| `initial.altitude_m` | m | Ellipsoidal height |
| `stages[].id` | Lowercase ID | Unique within one trajectory; matches `^[a-z][a-z0-9_]*$` |
| `stages[].segments` | Ordered array | Segments execute consecutively in array order |

`initial` is the global `t=0` state. The generator flattens `segments` from every stage in YAML
order and calls one continuous trajectory generator. Stage boundaries do not reset attitude,
velocity, position, or time. A stage ID labels sample membership; even a stage named `alignment`
does not start, finish, or trigger algorithm alignment.

Write the initial speed magnitude as `speed_mps: 90`.
The loader projects that speed along the initial body forward direction using pitch and yaw;
for `[pitch, roll, yaw] = [0, 0, 100]` degrees, it resolves to approximately
`[-88.63, -15.63, 0]` m/s ENU. A nonzero pitch also produces an up component. The core
receives the resolved ENU vector.

Truth explicitly includes the `t=0` initial state. Later rows correspond to `dt, 2dt, ...`;
ideal IMU increments correspond to propagated samples and start at `dt`. The count for each
expanded motion row is `round(row duration × imu_hz)`, using Python ties-to-even rounding. A
compound segment can expand into several rows, some of which may round to zero samples. Semantic
validation requires each YAML motion segment to add at least one sample in total. Stage start and
end samples come from cumulative expanded-row counts, not simply configured durations times rate.

## Motion segments

Each fragment below is one element of `stages[].segments`. Types may be ordered and combined as
needed. Durations (`duration_s`), turn/roll transitions (`transition_s`), scalar rate magnitudes
(`rate_dps`), and acceleration/deceleration magnitudes must be positive. `uniform_s` may be zero
but must be written explicitly. Segment objects cannot contain fields beyond their Schema type.

### Straight motion and speed changes

#### `uniform`: constant speed

```yaml
- type: uniform
  duration_s: 10
```

`duration_s` is in seconds. The segment retains its starting speed magnitude and direction;
the PSINS core applies uniform-motion damping toward this reference velocity.

#### `accelerate`: acceleration

```yaml
- type: accelerate
  duration_s: 5
  acceleration_mps2: 1.2
```

`acceleration_mps2` is a positive longitudinal acceleration magnitude in m/s². Speed increases
along the trajectory's forward direction.

#### `deaccelerate`: deceleration

```yaml
- type: deaccelerate
  duration_s: 5
  acceleration_mps2: 1.2
```

The Schema spells this type `deaccelerate`. The magnitude stays positive; the type selects
longitudinal deceleration.

#### `static`: brake, then remain stationary

```yaml
- type: static
  duration_s: 10
  deceleration_mps2: 2
```

`deceleration_mps2` is a positive braking magnitude. Expansion first brakes from the current
speed, then fills the remaining duration with stationary motion. Total expanded duration is
`max(duration_s, braking time)`: `duration_s` is a lower bound, not a forced cap. If the segment
starts at rest, it expands to stationary motion for the specified duration.

### Single-axis attitude maneuvers

The six types below require `duration_s` in seconds and a positive `rate_dps` magnitude in deg/s.
The type selects direction. Angular rate is expressed in the trajectory frame, not as a target
Euler angle.

#### `headup`: pitch up

```yaml
- type: headup
  duration_s: 3
  rate_dps: 2
```

Pitch rate is positive; a corresponding upward centripetal acceleration term depends on speed.

#### `headdown`: pitch down

```yaml
- type: headdown
  duration_s: 3
  rate_dps: 2
```

Pitch rate has the opposite direction from `headup`.

#### `turnleft`: turn left

```yaml
- type: turnleft
  duration_s: 8
  rate_dps: 1
```

Yaw rate turns left, with a speed-dependent centripetal acceleration term.

#### `turnright`: turn right

```yaml
- type: turnright
  duration_s: 8
  rate_dps: 1
```

Yaw rate has the opposite direction from `turnleft`.

#### `rollleft`: roll left

```yaml
- type: rollleft
  duration_s: 2
  rate_dps: 5
```

Applies left-roll angular rate about the trajectory roll axis without an additional translational
acceleration specification.

#### `rollright`: roll right

```yaml
- type: rollright
  duration_s: 2
  rate_dps: 5
```

Roll rate has the opposite direction from `rollleft`.

### Compound turns and climb/descent

#### `coturnleft` / `coturnright`: coordinated turn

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

`duration_s` is the main yaw-turn duration. `transition_s` is each entry and exit roll transition.
A left turn expands as roll left, turn left, roll right to level; a right turn mirrors this.
Total duration is `duration_s + 2 × transition_s`. Both durations and turn rate must be positive.

#### `8turn`: figure-eight turn

```yaml
- type: 8turn
  rate_dps: 1
  transition_s: 3
```

This comprises one 360° coordinated turn in each direction. It does not accept `duration_s`.
Total duration is `720 / rate_dps + 4 × transition_s` seconds.

#### `sturn`: S-turn

```yaml
- type: sturn
  rate_dps: 1
  transition_s: 3
```

PSINS expands six coordinated turns in this order: right 90°, left 180°, right 90°, left 90°,
right 180°, left 90°. It does not accept `duration_s`. Total absolute yaw angle is 720°; total
duration is `720 / rate_dps + 12 × transition_s` seconds.

#### `climb`

```yaml
- type: climb
  duration_s: 4
  rate_dps: 2
  uniform_s: 6
```

Pitch up for `duration_s`, hold for `uniform_s`, then pitch down for `duration_s`.
`uniform_s` is required even for no middle hold (`uniform_s: 0`). Total duration is
`2 × duration_s + uniform_s`.

#### `descent`

```yaml
- type: descent
  duration_s: 4
  rate_dps: 2
  uniform_s: 6
```

Pitch down, hold, then pitch up, with the same durations as `climb`. `uniform_s` is explicit and
may be zero.

### Custom motion

#### `user`: custom angular rate and acceleration

```yaml
- type: user
  duration_s: 2
  rate_dps: [0.5, -0.2, 1.0]
  acceleration_mps2: [0.1, 0.0, -0.05]
```

`rate_dps` is a three-axis angular-rate vector in the trajectory frame (deg/s).
`acceleration_mps2` is a three-axis acceleration vector in the same frame (m/s²). Each must have
exactly three signed components in PSINS trajectory-axis order `[x, y, z]`. Do not substitute a
scalar magnitude for either vector.

## Mathematical core and outputs

The configuration layer loads and checks YAML. Generation extracts segments in stage order and
passes the single `initial`, flattened segment list, and `sampling.imu_hz` to the mathematical
core; the core does not load YAML. Main ideal trajectory arrays are:

| Array | Shape | Columns / contents |
| --- | --- | --- |
| IMU increments | `N × 7` | Three RFU angular increments in rad, three velocity increments in m/s, time in s; times `dt` through `N × dt` |
| Core `truth` | `N × 10` | Propagated `[pitch, roll, yaw]` rad, `[VE, VN, VU]` m/s, `[lat, lon]` rad, altitude m, time s |
| Configuration-generator AVP truth | `(N+1) × 10` | Prepends the `t=0` initial state to core `truth`; same column order |
| Segment ID | Core `N`; generator `N+1` including initial | Expanded segment IDs start at 1; the generator marks `t=0` with 0 |

The core preserves formulas from PSINS `trjsegment.m`, `trjsimu.m`, `a2mat.m`, `earth.m`, and
`iatt2c.m`, including uniform-motion damping, midpoint ellipsoid updates, attitude updates,
inverse coning/sculling compensation, and attitude normalization. Formula checks and MATLAB
reference comparisons support core regression, but cannot alone establish complete configuration
interface correctness, navigation algorithm health, or engineering accuracy. See the
[feasibility evidence guidelines](feasibility_evidence_guidelines.md) and
[`truth_certification.py`](../src/sins_feas/truth_certification.py) for the verification boundary.
