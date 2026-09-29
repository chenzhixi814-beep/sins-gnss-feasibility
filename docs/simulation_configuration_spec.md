# Simulation Configuration Interface Specification

## 1. Status, scope, and validation boundary

The configuration version is `simulation-config-v2`. The project provides configuration-driven
PSINS trajectory truth, error sequences, and physical observations. `navigate` connects native
navigation execution and raw records; health and accuracy assessment remains deferred. The
[complete example](../configs/simulation.yaml),
[JSON Schema Draft 2020-12](../schemas/simulation.schema.json), and
[slave IMU mounting/flexure transform](../src/sins_feas/slave_imu.py) accompany this contract.
Legacy CLI and study workflows are removed. Physical generation starts with
`python -m sins_feas generate`. The existing PSINS `trjsegment`/`trjsimu` interface is the only
trajectory backend; mathematical formulas do not branch. The project retains the configuration
contract, PSINS core, slave IMU transform, and native navigation static library.

Schema validates fields, required values, enums, bounds, vector lengths, and local conditions.
**Schema acceptance alone does not establish executability or physical plausibility.** The
production loader checks raw YAML strictly before Schema and generation cross-field semantics.
The navigation executor resolves switches from actual responses and records each outcome.
Run `uv run python -m sins_feas validate configs/simulation.yaml` to check strict YAML, Schema,
and cross-field semantics before execution. The optional path defaults to `configs/simulation.yaml`.
The command reports the first error and creates no run directory or C++ build. It does not
generate data, navigate, or perform runtime physical checks.
Interface acceptance does not establish truth correctness, algorithm health, or engineering
accuracy. Evaluate future evidence in the separate layers of the
[feasibility evidence guidelines](feasibility_evidence_guidelines.md).

A configuration is one self-contained UTF-8 YAML document. Duplicate keys, unknown fields,
anchors/aliases, merge keys, custom tags, file includes, template inheritance, and script
expressions are forbidden. Numbers must be finite; booleans are lowercase `true`/`false`; strings
do not substitute for numbers. Units follow field suffixes or fixed `unit` declarations, with no
automatic guessing or mixing. Object key order has no meaning; array order does. All IDs match
`^[a-z][a-z0-9_]*$`.

## 2. Top-level and trajectory fields

Unless explicitly optional, every listed field is required. There are no implicit numeric
defaults.

| Path | Type / constraint | Meaning |
| --- | --- | --- |
| `version` | Fixed string | `simulation-config-v2` |
| `simulation.id` | ID | Configuration name |
| `simulation.description` | Nonempty string | Purpose, assumptions, and study scope |
| `simulation.base_seed` | Integer 0…9007199254740991 | Root random seed within unambiguous JSON integer precision |
| `trajectories` | Nonempty ID-to-object mapping | Each key is a unique trajectory ID |
| `instances` | ID-to-object mapping, may be empty | Each key is a unique navigation instance ID; `{}` generates truth only |
| `trajectories.<id>.description` | Nonempty string | Trajectory purpose |
| `.sampling.imu_hz` | Positive integer Hz, ≤4294967295 | `dt=1/imu_hz` |
| `.initial.attitude_deg` | Three numbers, deg | `[pitch, roll, yaw]`, PSINS order |
| `.initial.speed_mps` | Nonnegative number, m/s | Initial speed magnitude along body forward |
| `.initial.latitude_deg` | Number in (-90,90) deg | Poles excluded |
| `.initial.longitude_deg` | Number in [-180,180] deg | Longitude |
| `.initial.altitude_m` | Number, m | Ellipsoidal height |
| `.stages` | Nonempty array | Named groups of continuous motion |
| `.stages[].id` | Unique ID within trajectory | Does not reference algorithm mode or response |
| `.stages[].segments` | Nonempty array | PSINS segments expanded in strict order |

The initial state is at **t=0**. The first output sample is normally the state propagated to
`dt`; it cannot replace the initial state. Stages and segments concatenate in array order into
one continuous generator call. Stage boundaries do not reset AVP, velocity, or time. A stage named
`alignment` does not trigger or end algorithm alignment. Global time starts at t=0; instances
sharing a trajectory use the same undisturbed truth without modifying it.

The loader resolves `speed_mps` into ENU velocity along the initial body
forward axis using pitch and yaw: `VE = -speed cos(pitch) sin(yaw)`,
`VN = speed cos(pitch) cos(yaw)`, `VU = speed sin(pitch)` (angles in radians). Roll does not change
the forward axis. The normalized configuration records the resolved `velocity_enu_mps`; the
source YAML snapshot retains `speed_mps`. The same rule applies to an explicit
`initial_input.avp.value`. The mathematical core still receives an explicit ENU velocity vector.

Segment fields retain the meanings in the [PSINS trajectory guide](psins_trajectory_guide.md).
`uniform_s` must be explicit, including zero; no legacy loader default applies.

| `type` | Other required fields | Parameter meaning |
| --- | --- | --- |
| `uniform` | `duration_s` | Uniform motion, seconds |
| `accelerate`, `deaccelerate` | `duration_s`, `acceleration_mps2` | Positive acceleration magnitude; type sets direction |
| `headup`, `headdown`, `turnleft`, `turnright`, `rollleft`, `rollright` | `duration_s`, `rate_dps` | Positive angular-rate magnitude in deg/s; type sets direction |
| `static` | `duration_s`, `deceleration_mps2` | Brake, then remain stationary; total duration at least braking time |
| `coturnleft`, `coturnright` | `duration_s`, `rate_dps`, `transition_s` | Turn with entry/exit roll, duration+2×transition |
| `8turn` | `rate_dps`, `transition_s` | Two 360° coordinated turns, 720/rate+4×transition |
| `sturn` | `rate_dps`, `transition_s` | Six native coordinated turns, 720/rate+12×transition |
| `climb`, `descent` | `duration_s`, `rate_dps`, `uniform_s` | Pitch duration on each side of uniform interval; total 2×duration+uniform |
| `user` | `duration_s`, `rate_dps`, `acceleration_mps2` | Signed three-vectors of trajectory-frame rate and acceleration |

All durations, transitions, and scalar rates/acceleration/deceleration magnitudes are >0;
`uniform_s` is ≥0. Angular rate is not a target Euler angle. Compound segments follow native
PSINS expansion, with `round(duration*imu_hz)` samples per expanded row (Python ties to even).
Do not adjust row durations. Internal zero-duration rows are allowed, but each user segment must
contribute at least one sample. Stage boundaries derive from cumulative expanded sample counts,
not only configured `duration_s`.

## 3. Navigation instances and complete initialization mapping

An instance contains exactly `trajectory`, `init_params`, `initial_input`, `control`, `errors`,
and `experiments`. `trajectory` references an existing ID in `trajectories`.

`init_params` maps one-to-one to `_INITPARAMS` in
[cpp/navi_algorithm.h](../cpp/navi_algorithm.h), retaining native spelling and case.
**All 14 fields are required.**

| Field (also C++ member) | Configuration type / unit | Meaning / additional rule |
| --- | --- | --- |
| `Freq_IMU` | Positive integer Hz | Equals referenced trajectory sample rate |
| `Freq_timeupdate` | Positive integer Hz | Filter time update; divides Freq_IMU |
| `Freq_meaupdate` | Positive integer Hz | GNSS update; divides Freq_IMU |
| `Freq_master_update` | Positive integer Hz | Master update; divides Freq_IMU |
| `Duration_CA` | Nonnegative integer s | Coarse alignment duration |
| `Duration_FA` | Nonnegative integer s | Fine alignment duration |
| `Duration_TA` | Nonnegative integer s | Transfer alignment duration |
| `level_arm_reciver` | Fixed `[0,0,0]` m | Required native field; receiver lever arm is not simulated |
| `level_arm_master` | Fixed `[0,0,0]` m | Required native field; master lever arm is not simulated |
| `AlignMode` | String | Initial alignment mode below |
| `Imu_Data_Mode` | String | IMU axis order interpreted by native algorithm |
| `Fix_mode` | String | Integrated-navigation correction mode |
| `Gps_Data_Mode` | String | GNSS encoding interpreted by native algorithm |
| `Pulse_Data_Trigger_Mode` | String | Update trigger mode |

Integer maximum is 4294967295, and duration×Freq_IMU must fit. CA/FA/TA durations used by the
selected mode must be >0; others may be zero. Setting zero cannot pretend to skip alignment.
Coarse mode uses CA; coarse-fine and external-yaw modes use CA and FA; external-fine uses FA;
transfer uses TA; all-external does not depend on these durations. Actual algorithm response is
the only completion evidence.

| Field | YAML → C++ enum (value) |
| --- | --- |
| `AlignMode` | `all_external`→ALLEXT_ONE(1); `yaw_external`→PSIEXT_TWO(2); `coarse`→CROASE_THR(3); `coarse_fine`→CRSFIN_FOU(4); `external_fine`→FINE_FIV(5); `transfer`→TRANSFER_SIX(6) |
| `Imu_Data_Mode` | `fur`→FUR_ONR(1); `rfu`→RFU_TWO(2); `frd`→FRD_THR(3); `ubr`→UBR_FOU(4); `dfr`→DFR_FIV(5) |
| `Fix_mode` | `vp`→VP_ONE(1); `avp`→AVP_TWO(2); `avped`→AVPED_THR(3); `adaptive`→AVP_Adaptive_FOU(4) |
| `Gps_Data_Mode` | `enu`→ENU_ONE(1); `ecef`→ECEF_TWO(2); `pxyz_venu`→PXYZ_VENU(3); `blh_vxyz`→BLH_VXYZ(4) |
| `Pulse_Data_Trigger_Mode` | `external`→EXTERNEL_ONE(1); `internal`→INTERNEL_TWO(2) |

IMU enums mean forward-up-right, right-forward-up, forward-right-down, up-back-right, and
down-forward-right. The wrapper never reorders NPZ components. It passes configured enums to the
native algorithm without overriding a mismatch or adding a format check. GNSS mode `enu` still
uses BLH position (rad,rad,m) and ENU velocity (m/s); `ecef` uses ECEF position/velocity (m,m/s);
`pxyz_venu` combines ECEF position and ENU velocity; `blh_vxyz` combines BLH position and ECEF
velocity. GNSS supplies no attitude. Both lever-arm fields are passed to native initialization
and must be zero; neither configuration nor input generation computes lever-arm effects. Trigger
mode changes interface triggering, not configured observation frequency. Responses and counters
are recorded each sample. These enums describe native interpretation, not NPZ conversion.

On a valid GNSS sample the wrapper sets `Gnss.LCT_flg=1`, `Gnss.SatsNum=8`, and
`Gnss.H_dop=Gnss.V_dop=Gnss.P_dop=1`. These meet native validity checks (at least five
satellites, every DOP below six) and are not new configurable error sources. GNSS is scheduled on
the IMU grid at `Freq_meaupdate`. `external` supplies `Pulse_flg=1` and `Data_flg=1` on send
samples and zero otherwise. `internal` supplies `LCT_flg=1` on send samples; native code produces
Pulse/Data flags. Both modes set `LCT_flg=0` off schedule. An invalid observation (for example,
missing past truth) never fabricates a valid location or data flag.

For slave IMU mounting/flexure, `generate_markov2(sigma, tau, dt, n, seed=...)` returns flexure
angle and differenced angular rate. `transfer_slave_imu(...)` composes `q_mount ⊗ q_flex`, rotates
with its conjugate, and adds `flexure_rate*dt` to angular increments in that order. Source
`activation` masks both flexure angle and rate. The transform does not infer activation scope or
modify caller arrays. A one-sample trajectory uses its first sample time as dt, which must be
positive. The generator outputs physical RFU increments, ENU velocity, and BLH position; the
wrapper copies that order without additional axis or encoding conversion.

### 3.1 Initial inputs

`initial_input.avp` selects the nominal algorithm initial state, not an error source:

- `{source: trajectory_initial}` uses the referenced trajectory's undisturbed t=0 AVP.
- `{source: explicit, value: {...}}` supplies all five fields of trajectory `initial` in `value`.

`initial_input.origin` also has two forms:

- `{source: trajectory_initial, azimuth_deg: 0}` references trajectory t=0 position and explicitly gives azimuth.
- `{source: explicit, latitude_deg: 30, longitude_deg: 120, altitude_m: 9000, azimuth_deg: 0}` supplies all values.

Converted AVP angles enter `NAVI_INPUT.Avp0[0:9]` in radians. The origin becomes
`Origin_Gsys_BLHA=[lat_rad,lon_rad,alt_m,azimuth_rad]`. The current contract has no initial AVP
error source.

### 3.2 Execution control

| Field | Type | Meaning |
| --- | --- | --- |
| `control.after_alignment` | `sins/integrated/presins` | Mode beginning on the sample after alignment completion |
| `control.switches` | Array, may be empty | Later switches; actual sample and reason for nonexecution are recorded |
| `.switches[].time_basis` | `global/alignment_end` | Global t=0 / actual ALIGNMENT_END response sample |
| `.switches[].at_s` | Nonnegative seconds | Time or offset on the selected basis |
| `.switches[].mode` | Same as after_alignment | Target mode |

`sins`→SINS_THR(3), `integrated`→INAV_FOU(4), and `presins`→PRESINS_TWO(2). Each trial initializes
once and begins in ALIGNMENT_ONE(1). The sample returning ALIGNMENT_END(2) is still alignment;
`after_alignment` starts on the next sample. Later switches apply **before the call** at the
specified timestamp. Switch times must be on the IMU grid; implicit rounding is forbidden. Global
sample numbers resolve at runtime without reordering YAML. Multiple later switches due on the
same sample are all recorded as `conflict` and skipped. If one coincides with the automatic
switch, the automatic switch runs and manual switch is skipped. A global switch due before
alignment ends is `before_alignment`; one outside the trajectory is `out_of_range`. Relative time
uses the actual alignment-end sample. No event means `alignment_not_completed`; relative offset
zero becomes `already_elapsed` because the pre-call opportunity has passed. Do not replay a
switch, return to alignment, or reinitialize. These outcomes do not automatically judge health or
accuracy. Raw record completeness and processing all samples constitute execution completion.
See the [NPZ data format](npz_data_format.md) for output fields and time relationships.

## 4. Error sources: configuration, values, and injection points

**Physical generation and the thin navigation wrapper are implemented.** The steps below define
this version's injection model, not the only possible physical model. Configuration describes
errors; Section 5 generates model values; Section 4.1 converts values into algorithm input; and
Section 4.2 defines delay and observation validity.

For a repeatability-plus-drift example, copy the complete configuration and replace the entire
`instances.combined.errors` object with this local `errors` fragment. This gives exactly two
sources without also applying ARW and other sources from the complete example.

```yaml
errors:
  gyro_repeatability:
    enabled: true
    activation: {mode: full}
    target: imu.gyro_additive
    unit: deg/h
    typical: [6, 0, 0]
    axis: n
    models:
      - {id: fixed_part, type: gaussian, mean: [2, 0, 0], sigma: [0, 0, 0]}
      - {id: spread, type: uniform, low: [-1, 0, 0], high: [1, 0, 0]}
  gyro_stability:
    enabled: true
    activation: {mode: full}
    target: imu.gyro_additive
    unit: deg/h
    typical: [1, 0, 0]
    axis: t
    models:
      - id: slow
        type: markov1
        mean: [0, 0, 0]
        sigma: [0.5, 0, 0]
        correlation_s: [10, 10, 10]
```

`gyro_repeatability` and `gyro_stability` identify sources; changing an ID does not change the
injection point. `target` determines where and how values apply: both target additive gyroscope
angular-rate error here. Each `models[].type` specifies generation (Gaussian, uniform, or a
memory-bearing Markov process). Sum **model outputs** within a source, then sum sources for the
same target. Do not add sigmas or apply each model as a separate rotation. Targets remain separate.

`axis: n` indexes trials and remains constant during each trial; `axis: t` indexes global time.
This axis is a process argument, not a spatial direction. Target dimensions still define spatial
components. All models within a source share one axis. Use separate sources when combining
between-trial repeatability with within-trial drift.

Every source must specify exactly one `activation` scope: `{mode: full}`,
`{mode: stages, stage_ids: [stage IDs, ...]}`, or
`{mode: intervals, intervals: [{start_s, end_s}, ...]}`. Stage IDs must belong to the instance's
trajectory. Intervals use global trajectory seconds and are half-open `[start_s,end_s)`, with
nonnegative start less than end. They need not align with the sample grid; portions after trajectory
end contribute no samples. Multiple stages or intervals form a union. Activation applies when
physical data acts: at the IMU sample, GNSS observation sample, or master send sample. Master delay
applies only when active at send time; active sends read delayed truth, inactive sends current truth.
An `n` value is generated once per trial and masked to its scope. A `t` state evolves continuously
on the full global IMU axis even outside its application scope. Outside scope a source contributes
zero before target aggregation. Flexure angle and rate use the same mask.

`errors` maps source IDs to objects and may be `{}`. All fields below are required for each source.

| Field | Type | Meaning |
| --- | --- | --- |
| `enabled` | Boolean | Enables source in typical and MC experiments; false contributes zero |
| `target` | Enum in table below | Determines injection point, dimension, frame, and operation |
| `unit` | Fixed string for target | Unit of typical, mean, sigma, low, and high |
| `typical` | Fixed-dimension array | Signed deterministic value, not a standard deviation |
| `axis` | `n/t` | Trial-indexed / global-time-indexed |
| `models` | Array, possibly empty | MC components; model IDs unique within source |
| `activation` | Required object | Full run, selected trajectory stages, or global-time intervals |

Use arrays for all parameters, including a delay such as `[0.02]`. Disabled sources still satisfy
Schema and physical bounds. Section 6 switches the three experiments independently:

| Experiment | Source contribution | Example total gyroscope target (deg/h) |
| --- | --- | --- |
| Zero error | All sources zero, ignoring typical and models | `[0,0,0]` |
| Typical | Enabled typical values only; n/t both constant without draws | `[6,0,0]+[1,0,0]=[7,0,0]` |
| Monte Carlo | Enabled model outputs only, without adding typical | Changes by trial and time |

`models: []` means zero MC contribution but does not suppress a nonzero typical contribution. A
nonzero model mean remains part of its output: `fixed_part` with zero sigma still gives `[2,0,0]`.
For illustration, suppose MC trial 3 at global `t=1.000 s` has the **hypothetical** draws below.
They are not seed-derived or actual run values.

| Layer | Calculation (RFU three-vector, deg/h) |
| --- | --- |
| Repeatability model fixed_part | `[2,0,0]` |
| Repeatability model spread | Assumed draw `[0.5,0,0]` |
| Repeatability source | `[2,0,0]+[0.5,0,0]=[2.5,0,0]`, fixed for the trial |
| Drift model slow / drift source | Assumed `[-0.5,0,0]` here; evolves at other times |
| imu.gyro_additive total | `[2.5,0,0]+[-0.5,0,0]=[2,0,0]` |

RFU means right-forward-up with `[R,F,U]` order; ENU means east-north-up with `[E,N,U]` order.
ECEF `[X,Y,Z]` points X at equator/prime-meridian crossing, Y at equator/90° east, and Z at
North Pole. BLH is `[lat,lon,alt]` in rad,rad,m. AVP order is
`[pitch,roll,yaw,VE,VN,VU,lat,lon,alt]` in PSINS convention. Rotation vectors use frame x/y/z
components, not AVP attitude order.

| target | Dimensions | unit | Frame / operation | axis |
| --- | --- | --- | --- | --- |
| `imu.gyro_additive` | 3 | `deg/h` | Sensor RFU angular-rate error; multiply by dt for angular increment | n/t |
| `imu.accel_additive` | 3 | `m/s^2` | Sensor RFU specific-force error; multiply by dt for velocity increment | n/t |
| `imu.mounting` | 3 | `arcmin` | Fixed master-to-slave mounting rotation vector | n |
| `imu.flexure` | 3 | `arcmin` | Time-varying slave-to-master flexure angle; second-order model also yields rate | t |
| `master.delay` | 1 | `s` | Fixed trial delay for reading past master AVP | n |
| `master.velocity` | 3 | `m/s` | Addition to delayed master ENU velocity | n/t |
| `gnss.velocity` | 3 | `m/s` | Addition to current GNSS ENU velocity | n/t |
| `gnss.position` | 3 | `m` | Current GNSS ENU displacement converted through ECEF to BLH | n/t |

`imu.mounting`, `imu.flexure`, `master.delay`, and `master.velocity` apply only when the
instance's `init_params.AlignMode` is `transfer`. In every other alignment mode, configured
sources for these targets are treated as disabled in zero, typical, and Monte Carlo trials:
no model is sampled or seeded, no source series is saved, and their target totals and flexure
rate remain zero. This rule uses the alignment mode, not the instance ID or the presence of
source blocks. Other enabled sources still apply. Master AVP send scheduling is unchanged.

Rotation-vector components are right-handed rotations about frame x/y/z, **not** direct
`[pitch,roll,yaw]` offsets. Process axis n/t and three-dimensional spatial frame are different
concepts. This version does not support master attitude/position errors, GNSS delay/attitude
errors, IMU delay, scale-factor errors, initial AVP errors, correlated-axis matrices, lever-arm
effects, or arbitrary custom targets.

### 4.1 From error values to algorithm inputs

Keep shared undisturbed truth → generate model components → sum within sources → sum by target →
check physical bounds → consume channels by the operations below → save fixed-column physical
observations and submit them to the algorithm. Unconfigured or disabled targets use zero vectors
of the appropriate dimensions. Generation and application are distinct: additive terms add;
mounting and flexure rotate slave IMU components; master delay changes the external AVP read time;
velocity and position errors apply to their respective observations.

#### 4.1.1 IMU: master increments transformed into slave coordinates

For transfer alignment, trajectory truth gives ideal master angular and velocity increments.
Mounting is the fixed attitude difference between slave and master frames. Flexure angle is the
time-varying relative attitude; flexure rate is its rate of change. Both act on the three-axis
**master IMU increments** to produce increments submitted to the slave algorithm. No scale-factor
multiplication occurs; scale-factor errors are outside this contract.

The sequence matches `demo_windows/project-PSINS/demos/test_align_transfer_imu_simu.m`. Compose
mounting `qbba` and flexure `qbabs(k)` as `qbbs(k)=qmul(qbba,qbabs(k))`; `qbbs` represents slave
to master attitude. Apply `qmulv(qconj(qbbs(k)), ·)` separately to master angular and velocity
increments: the inverse rotation expresses master components in slave coordinates. Add
`omegak(k,:)*ts`, from the same flexure process, to angular increments only. IMU arrays already
hold per-sample increments, so they are not multiplied by dt again. `omegak` is a rate and is
multiplied by dt exactly once here.

```text
q_mount = rv2q(mounting)
q_flex(k) = rv2q(flexure_angle(k))
q_master_from_slave(k) = q_mount ⊗ q_flex(k)
Δθ_slave(k) = rotate(conj(q_master_from_slave(k)), Δθ_master(k)) + flexure_rate(k)·dt
Δv_slave(k) = rotate(conj(q_master_from_slave(k)), Δv_master(k))
```

`rotate(q,v)` has the meaning of PSINS `qmulv(q,v)`. Quaternion order must match
`qmul(qbba,qbabs)`: never rotate forward, swap multiplication order, or rotate flexure rate a
second time. Mounting is a trial-indexed fixed rotation vector; flexure is a time-indexed angle,
both configured in arcmin. Convert the second-order process rate from arcmin/s to rad/s along
with its angle. The flexure rate is in slave IMU axes and adds to the rotated master increment.
After rotation, add `imu.gyro_additive` and `imu.accel_additive` on slave RFU axes. Convert deg/h
to rad/s and multiply by dt for the former; multiply m/s² by dt for the latter. Ideal IMU data
already are increments. The wrapper divides increments by the configured period and does not
change axes again.

In the MATLAB example, mounting is `[66,77,88] arcmin`, flexure nominal `sigma` is
`[10,10,10] arcmin`, and correlation scales are `[0.5,0.4,10] s`. Source `activation` sets scope;
the transfer example uses `maneuvering` for mounting and flexure. The generator does not infer
scope from algorithm phase.

#### 4.1.2 Master delay/velocity and GNSS velocity/position

The master models delay of its complete AVP and velocity measurement error. `master.delay` is a
one-dimensional `axis: n` value in seconds: draw once per trial and retain it on all master update
samples. Typical uses `typical`; MC uses summed model outputs, which may be uniform, Gaussian,
markov1, or markov2. Trial-indexed Markov processes advance across trial numbers rather than
reinitializing each trial. Delay must be nonnegative; a negative random draw fails that trial
without clipping or resampling.

At master send time `t`, with trial delay `d`, read complete ideal attitude, velocity, and position
at `q=t-d`. Then add current `master.velocity` value to ENU velocity only; attitude and position
remain ideal at q. Master velocity may be n or t indexed. Delay affects neither slave IMU nor
external send time. Interpolate off-grid q as in Section 4.2.

GNSS has no delay. At planned send time `t`, read current ideal velocity and position, then apply
`gnss.velocity` and `gnss.position`, each n or t indexed. Master velocity error is local ENU at
q; GNSS velocity and position errors are local ENU at t. GNSS has no attitude. Neither lever arm
is simulated; `level_arm_master` and `level_arm_reciver` remain `[0,0,0]` for the C++ interface.

```text
q_master = t - d_trial
att_master_meas = att_ideal(q_master)
v_master_enu_meas = v_ideal_enu(q_master) + e_master_velocity(t)
p_master_meas = p_ideal(q_master)

v_gnss_enu_meas = v_ideal_enu(t) + e_gnss_velocity(t)
p_gnss_ecef_meas = p_ideal_ecef(t) + C_e_from_n(t) e_gnss_position(t)
p_gnss_blh_meas = PSINS_ellipsoid_inverse(p_gnss_ecef_meas)
```

`e_gnss_position` is a local ENU displacement in metres, not an amount to add directly to
latitude/longitude. `C_e_from_n(t)` uses undisturbed ideal position for the ENU→ECEF rotation;
the position disturbance does not change that basis. Master attitude uses PSINS
`[pitch,roll,yaw]`; GNSS stores ENU velocity and BLH position. `Gps_Data_Mode` controls native
interpretation; the wrapper performs no coordinate re-encoding. Zero error reads current ideal
values. No experiment modifies shared truth in place.

#### 4.1.3 Generation and navigation execution outline

```text
Validate the full configuration; generate shared read-only truth including t=0.
For each enabled experiment and trial:
    Generate errors by stable substreams and trial number (zero→zero, typical→typical, MC→models).
    Check sampled bounds; transform slave IMU per 4.1.1 and add additive errors.
    At scheduled master sends, read AVP at q=t-d, add velocity error, keep send/read times.
    At scheduled GNSS sends, read current velocity/position and add errors.
    Save physical observations, errors, and trace records.
Save plots, manifest, and index; generate ends here.
For navigate, start one isolated process per successfully generated trial (up to jobs in parallel):
    Bind all YAML initialization parameters, AVP, and origin; initialize once.
    For each IMU sample t=dt,...,T:
        Divide increments by configured period, copy valid external data in original order,
        and set placeholder metadata and trigger flags.
        Send mode commands per 3.2, call native algorithm, and save each raw sample.
        Retain algorithm state and native input mutations; do not reset at stage boundaries.
    Save first alignment event, raw navigation NPZ, record, and log.
Aggregate root manifest and index; preserve failed trial numbers, exit codes, and reasons.
```

Error sequences may be generated up front or advanced per sample, but never drawn twice. Time
indexed master/GNSS velocity or position processes evolve on the IMU grid even between send
samples; sends read existing values. No instance, trial, or injection modifies shared truth in
place. Errors not consumed by the chosen mode remain recorded per Section 9.

### 4.2 Master delayed read time and boundaries

`t` is the planned master send time, `d` is a fixed nonnegative delay for that trial, and `q=t-d`
is the read time for complete ideal master AVP. Master velocity error is evaluated at send time t.
GNSS always reads ideal velocity and position at t and adds t-time errors. Delay does not move IMU
timestamps, master/GNSS send schedules, or navigation mode commands.

For 200 Hz IMU (`dt=0.005 s`), a master update at `t=1.000 s` with `d=0.020 s` reads ideal AVP at
`q=0.980 s`. For `d=0.022 s`, interpolate between 0.975 and 0.980 s, weighting the latter by
0.6. In either case, velocity error is taken at 1.000 s and data is sent at 1.000 s.

Truth support includes explicit t=0. Between adjacent grid points `t_a≤q≤t_b`, define
`alpha=(q-t_a)/(t_b-t_a)`. Interpolate position and velocity linearly in ECEF, then convert to
BLH/ENU; interpolate attitude with shortest-arc quaternion SLERP. Do not linearly interpolate
Euler angles or latitude/longitude. At a grid point, take that point directly. For q<0 or outside
truth support, the master observation is invalid, while clock and navigation continue. Never
extrapolate or synthesize a first sample; q=0 reads the explicit initial state.

Schema requires nonnegative delay `typical` and each uniform `low`/`high`, even for disabled
sources. Cross-field semantics require low≤high. Gaussian and Markov delay models are allowed,
but a negative or nonfinite sampled or same-target total delay fails the trial. Do not clip,
resample, or take an absolute value. Draw delay once per trial, not at each master update. Delay
may alter actual algorithm alignment completion, but the injector cannot rewrite algorithm
responses or reset global time.

## 5. Random models: generate components before aggregation

Each Section 4 `models` entry produces values but does not directly modify a measurement. Apply
the definitions independently by spatial component, then aggregate models by source and sources
by target. The current generator implements these semantics. Every model needs a unique `id` and
`type`, with vector lengths matching target dimension. Spatial components, models, sources, and
instances are independent unless explicitly described; v1 has no implicit shared random stream.

| type | Required parameters besides id/type | Meaning |
| --- | --- | --- |
| `uniform` | `low`, `high` | Independent component U(low,high); low=high allowed, low≤high on every axis |
| `gaussian` | `mean`, `sigma` | Independent component N(mean,sigma²), sigma≥0 |
| `white_psd` | `psd`, `psd_unit` | Zero-mean, t-indexed white noise only for additive IMU targets; Section 5.1 |
| `markov1` | `mean`, `sigma`, correlation scale | PSINS discrete `markov1` IIR1 process |
| `markov2` | Same | PSINS discrete second-order IIR process, also returning state rate |

Markov models use only the discrete PSINS generation algorithm below; no configuration field
selects a different algorithm. An n-indexed model requires positive-vector
`correlation_trials`, while a t-indexed model requires positive-vector `correlation_s`; they are
not interchangeable. The axis sets the correlation unit. Implementation reproduces PSINS filter
coefficients, `ceil(max(tau)/dt)` warm-up length, and prefix trimming instead of approximating
continuous-time covariance.

An n model generates across trials r=1…runs and stays constant within each trial. Uniform and
Gaussian draws are independent between trials. A t model generates on the complete global IMU
grid t=0,dt,…,T. Uniform and Gaussian draws are independent between time points. Low-frequency
consumption by external sensors does not reduce process generation frequency. Each MC trial has
an independent t sequence that does not reset at trajectory stage boundaries.

Uniform output is `low+(high-low) U` for `U~Uniform(0,1)`; low=high gives that constant. Gaussian
output is `mean+sigma z` for `z~N(0,1)`; sigma=0 gives mean. Each uses independent draws on its
n or t grid. `markov1` uses `a=exp(-dt/tau)` and white-noise gain
`sqrt(2*sigma²/tau*dt)`. `markov2` uses `beta=2.146/tau`, recurrence coefficients
`a1=2*(1-beta*dt)` and `a2=-(1-beta*dt)²`, and gain
`sqrt(4*beta³*sigma²*dt³)`. Both filter from zero state through warm-up, then trim the first
`ceil(max(tau)/dt)` samples. `sigma` is a nominal filter amplitude; the first retained sample
after finite warm-up is not guaranteed to follow the exact stationary distribution.
`generate_markov2` returns both state and first-difference rate for flexure angle/rate.

| Symbol | Meaning |
| --- | --- |
| `dt` | Positive process grid step: one trial for n, IMU seconds for t |
| `x`, `mean`, `σ` | Centered output, mean, nominal filter amplitude in source unit; markov1 outputs mean+x |
| `τ`, `z` | Correlation scale and fresh standard normal draw per step; τ comes from the matching correlation field |
| `v` | First-difference rate of a second-order process, in source unit per process-axis unit, not navigation velocity |

Both first- and second-order filters start from zero state, generate warm-up samples using these
coefficients, then trim. `σ` is not the per-sample driving-noise standard deviation and does not
promise exact stationary standard deviation on the first retained sample. `σ=0` reduces to mean.
An n Markov process correlates across ordered trial numbers: never reinitialize for each trial or
treat the values as IID. Parallel execution must preserve trial numbers and correlated sequences;
reports must identify correlated sources, τ, and trial order.

### 5.1 IMU white-noise PSD

`{id, type: white_psd, psd, psd_unit}` is allowed only with `axis: t` and target
`imu.gyro_additive` or `imu.accel_additive`. `psd` is a nonnegative three-vector; model mean is
fixed at zero, and `mean` and `sigma` fields are not accepted. Gyro `psd_unit` is `rad^2/s`;
accelerometer `psd_unit` is `m^2/s^3`. `typical` still uses source unit, not PSD values.

PSD here is the **PSINS-equivalent two-sided PSD intensity**. Each component and sample draws
independent `z~N(0,1)`. For period dt seconds, gyro angular-increment noise is
`sqrt(psd_g*dt)*z` rad; accelerometer velocity-increment noise is `sqrt(psd_a*dt)*z` m/s.
Increment variances are `psd_g*dt` rad² and `psd_a*dt` m²/s². This matches MATLAB PSINS
`imuadderr` using `sqrt(dt) × coefficient × randn` on each increment; do not add a factor 2 or
√2 from a one-sided spectrum convention.

When generating source-rate components first, gyro uses
`sqrt(psd_g/dt)*(180/pi)*3600*z` deg/h, accelerometer uses
`sqrt(psd_a/dt)*z` m/s². After source and target aggregation, injection multiplies by dt only
once (also converting gyro deg/h to rad/s). Never add a second independent increment-noise draw.

Legacy `0.01 deg/sqrt(h)` gyro ARW corresponds to
`(0.01*pi/180/60)^2 ≈ 8.46159499407524e-12 rad^2/s`; legacy
`0.01 m/s/sqrt(h)` accelerometer VRW corresponds to
`(0.01/60)^2 ≈ 2.77777777777778e-8 m^2/s^3`. These calculations explain old magnitudes; the
configuration accepts only PSD. Ordinary t-indexed Gaussian `sigma` remains a per-sample rate
standard deviation. Its increment standard deviation is converted `sigma*dt`, not PSD scaling
with sample rate.

## 6. Experiment switches and minimum traceability

| Path | Requirement / meaning |
| --- | --- |
| `experiments.zero.enabled` | Required boolean; disables all error sources while retaining selected initial values and init_params; lever arms stay zero |
| `experiments.typical.enabled` | Required boolean; no draws, sums signed typical values of enabled sources |
| `experiments.monte_carlo.enabled` | Required boolean; uses random models of enabled sources only, without typical |
| `experiments.monte_carlo.runs` | Required positive integer when enabled; optional but still positive when disabled |

Switches are independent: any combination, including all off, is valid. An all-off instance does
not execute but is still validated. Source aggregation is in Section 4, input consumption in
Section 4.1, and process state rules in Section 5. Explicit nominal initial values may differ
from truth; that is an input condition, not an initial AVP error source.

Each generation batch saves raw YAML and normalized snapshots, configuration and source hashes,
Schema and random-model semantic versions, root and actual substream seeds, RNG name/version,
instance and trial IDs, and error/failure records. Each n source retains model components, source
total, and target total; retaining only sampling ranges is insufficient. Individual t model
components are not saved, but trial `errors.npz` retains source and target series; seeds and
implementation version must permit reconstruction. Substreams derive stably from
(instance ID, source ID, model ID, spatial component, n/t axis, t-trial number), independently
of dictionary order or scheduling. Current seed is the first eight bytes (unsigned big-endian)
of SHA-256 over compact UTF-8 JSON
`["sha256-json-v1",base_seed,instance_id,source_id,model_id,component_index,axis,trial_or_null]`.
A t model uses its trial number; an n model uses null and generates the whole MC trial sequence
once. RNG is NumPy PCG64 and the manifest records NumPy version; byte-identical values across
NumPy versions are not promised. Zero and typical switches do not consume MC substreams or change
MC draws. Failed trials remain with their original numbers, without redraw.

Each batch creates a new `runs/<simulation.id>/<UTC timestamp>_<random suffix>/`; an existing
name is rejected. `trajectories/<trajectory ID>/truth.npz` holds ideal IMU, AVP including t=0,
and stage/expanded-segment numbers. Adjacent `segments.csv` maps YAML segments to PSINS expanded
rows and global sample/time boundaries; `summary.json` gives ID, rate, counts, stage names, final
time, and column meanings. `cases/<instance ID>/<experiment>/[MC number]/observations.npz`
contains disturbed IMU, master, and GNSS data, masks, and master read times. `errors.npz` stores
source and target totals plus flexure rate on the global IMU grid. `record.json` always stores
trial identity, seeds, and status. On success it also stores sample/valid counts, n components and
totals, and both NPZ hashes; on failure it records the reason and does not resample. The root
retains raw YAML, normalized configuration, overall manifest, source and file hashes, and
`index.md`. See the [generation and navigation guide](generation_and_navigation_guide.md) for
current paths and plots.

### 6.1 Agent implementation checklist

Schema acceptance cannot replace these checks. The navigation wrapper preserves native evidence
without assessing health or accuracy.

| Check | Question / constraint |
| --- | --- |
| Input origin | Do external inputs read shared undisturbed PSINS truth, while initialization uses the selected explicit initial value? Is t=0 present and truth unchanged by injection? (4.1) |
| Sample time | Is master delay fixed per trial? Does its AVP read q but velocity error use t? Does GNSS read t? (4.2,5) |
| Unit conversion | Where do mounting/flexure arcmin→quaternion radians, deg/h→rad/s, and rates→increments occur? Is PSD converted once? (5.1) |
| Frames | Are fixed physical NPZ representation and YAML native format interpretation explained separately? (4,4.1) |
| Aggregation | Model outputs→source→same target; empty models and missing targets give zero; MC excludes typical. (4) |
| Operation order | Rotate master IMU by conjugate composite quaternion before RFU additive terms; delay master AVP then add velocity only; add GNSS velocity/position at current time; lever arms zero. (4.1) |
| State retention | Initialize once; n Markov correlates across trials and t process continues within a trial; stages/modes do not reset. (3.2,5) |
| Failure | Invalid draws such as negative delay fail a trial; missing past truth invalidates only the observation; never clip, redraw, or synthesize the first sample. (4.2,9) |
| Trace and claims | Save components, totals, seeds, failed numbers, and unconsumed targets; static contract acceptance does not establish engineering accuracy. (1,6,9) |

## 7. Examples and configuration rewrite recipes

[configs/simulation.yaml](../configs/simulation.yaml) is a complete, self-contained example
accepted by Schema. [configs/generation_branches.yaml](../configs/generation_branches.yaml) is a
branch catalog under the same v2 contract: each implemented PSINS segment occupies a named stage,
and error sources cover all eight targets, allowed n/t axes, five random models, and
full/stages/intervals activation. It checks interface coverage; it does not recommend applying
all errors simultaneously in a physical study. `generate` does not consume navigation
initialization or mode fields; `navigate` does.

- `maneuver` and `stationary` are separate trajectories.
- `combined`, `transfer`, and `single_typical` share `maneuver`; `stationary_reference` uses the other trajectory.
- `combined` enables zero, typical, and 10 MC trials. Its `all_external` alignment applies gyro,
  accelerometer, and GNSS errors; its configured mounting, flexure, and master errors are skipped.
- `transfer` uses transfer alignment with mounting, flexure, master delay, and velocity sources and all three experiments. `slave_mounting` and `slave_flexure` reproduce the MATLAB case's fixed mounting, second-order flexure, and `maneuvering` scope.
- `single_typical` uses one gyro typical error with empty models and MC disabled, while retaining a zero-error comparison.
- `stationary_reference` demonstrates explicit nominal initial AVP/origin and global-time switches; other instances demonstrate relative switches after actual alignment completion.

The following are **local replacement fragments**, not standalone Schema documents. Copy the
complete example and replace only the named object.

For trajectory-only generation, keep `version`, `simulation`, and `trajectories`, then replace
`instances` entirely:

```yaml
instances: {}
```

For one typical error, keep every initialization field of `single_typical` and replace its
`experiments`:

```yaml
experiments:
  zero: {enabled: false}
  typical: {enabled: true}
  monte_carlo: {enabled: false}
```

For bounded master delay, add this source under an instance's `errors`. It is in seconds,
one-dimensional, and fixed per trial:

```yaml
master_latency:
  enabled: true
  activation: {mode: full}
  target: master.delay
  unit: s
  typical: [0.02]
  axis: n
  models:
    - {id: bounded, type: uniform, low: [0.01], high: [0.03]}
```

For transfer-alignment slave mounting and flexure, add both sources under `errors`. Mounting is a
fixed master/slave relative attitude; the flexure model returns angle and its time derivative.
Both use the same explicit stage scope.

```yaml
slave_mounting:
  enabled: true
  activation: {mode: stages, stage_ids: [maneuvering]}
  target: imu.mounting
  unit: arcmin
  typical: [66, 77, 88]
  axis: n
  models:
    - {id: fixed, type: gaussian, mean: [66, 77, 88], sigma: [0, 0, 0]}
slave_flexure:
  enabled: true
  activation: {mode: stages, stage_ids: [maneuvering]}
  target: imu.flexure
  unit: arcmin
  typical: [0, 0, 0]
  axis: t
  models:
    - id: second_order
      type: markov2
      mean: [0, 0, 0]
      sigma: [10, 10, 10]
      correlation_s: [0.5, 0.4, 10]
```

The complete example also defines `accel_repeatability` (n Gaussian, 100 μg standard deviation)
and `accel_stability` (t markov1, nominal 20 μg sigma and 100 s correlation), analogous to gyro
sources. These are illustrative magnitudes. Configuration accelerometer values use `m/s^2`, with
`1 μg = 9.80665e-6 m/s^2`. Accelerometer VRW uses this t-indexed source:

```yaml
accel_vrw:
  enabled: true
  activation: {mode: full}
  target: imu.accel_additive
  unit: m/s^2
  typical: [0, 0, 0]
  axis: t
  models:
    - id: white
      type: white_psd
      psd: [2.77777777777778e-8, 2.77777777777778e-8, 2.77777777777778e-8]
      psd_unit: m^2/s^3
```

For a compound PSINS stage, replace one trajectory stage; other stages remain continuous:

```yaml
id: turns
segments:
  - {type: accelerate, duration_s: 10, acceleration_mps2: 1}
  - {type: 8turn, rate_dps: 1, transition_s: 10}
  - {type: climb, duration_s: 5, rate_dps: 1, uniform_s: 0}
  - {type: user, duration_s: 1, rate_dps: [0, 0, 0], acceleration_mps2: [0, 0, 0]}
```

## 8. Authoring workflow for people and AI agents

1. State objective, truth source, units, nominal geometry, needed experiments, and that engineering criteria require later study.
2. Copy one complete YAML and change simulation ID, description, and seed without includes or expressions.
3. Define complete t=0 state and sample rate for every trajectory. Build stages from PSINS segments and calculate expanded duration.
4. Select one trajectory for each instance. Supply all 14 initialization parameters and AVP/origin sources.
5. Define `after_alignment` and switches with explicit time bases; do not predict algorithm completion from stage names.
6. Define named sources by physical injection point; distinguish typical values, random models, n/t axes, nominal sigma, and PSD.
7. Select the three experiments independently; provide `runs` when MC is enabled and disclose trial-indexed Markov correlation.
8. Run raw YAML, Schema, and generation semantic checks before generating physical data. Navigation and accuracy claims require separate later evidence.

Configuration acceptance and complete-example generation:

```bash
uv sync
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run pytest -q tests/test_simulation_contract.py
uv run python -m sins_feas validate
uv run python -m sins_feas generate
```

## 9. Validation responsibilities and mandatory checks

Production and test strict YAML loaders inspect source text while parsing. Schema checks parsed
structure, full-length IDs without trailing newline, nonnegative delay typical and each uniform
low/high even for disabled sources. Schema does not compare low≤high or prohibit Gaussian/Markov
delay models. References, uniqueness, frequencies, and generation cross-field constraints belong
to semantic validation. Actual draws, aggregated delay, and algorithm operating range are runtime
checks. Static acceptance does not replace either later layer.

| Layer | Required rule |
| --- | --- |
| Raw YAML | Reject duplicate keys at every level; anchors, aliases, merges, custom tags, nonstring keys, NaN/Inf, and booleans other than lowercase true/false (including yes/no, on/off, and case variants). Schema cannot see overwritten duplicate keys. |
| References/uniqueness | Referenced trajectory exists; `stage.id` is unique within trajectory; `models[].id` is unique within source. Do not treat `uniqueItems` as an ID-uniqueness check. |
| Frequency/integer | Freq_IMU equals trajectory imu_hz; other rates are ≤IMU and divide it; duration×Hz does not overflow; durations used by selected alignment are positive. |
| PSINS expansion | Expand continuously with native speed state; each stage/segment contributes samples; internal zero rows may be skipped; counts, boundaries, and derived times agree; no stage reset. |
| Navigation timing | `at_s` lies on the sample grid; resolve sample numbers from actual alignment response; preserve incomplete, early, conflict, out-of-range, and elapsed outcomes without replay. |
| Random parameters | low≤high; convert PSD only by the stated formula; keep independent streams and n correlated trial order. |
| Physical limits | Every actual draw finite; aggregated master delay nonnegative; mounting/flexure rotation-vector norm <π; valid latitude, longitude, altitude, and distance from poles/attitude singularities; Earth model and algorithm operating range fit study conditions. |
| Injection/geometry | Apply mounting/flexure quaternion transform and angular-rate compensation; lever arms remain zero; master delay applies to complete AVP only; GNSS metre position error is not added to radians. |
| Mode adapter | Map each YAML init enum; copy NPZ column order and convert increments/rates once; do not override configured format; input trigger masks match observations. |
| Run trace | Record unconsumed external errors, failed trials, n components/totals, seeds, snapshots, and semantic versions. |

There is no universal engineering threshold for attitude, velocity, or altitude. The executor must
make algorithm operating limits and task applicability explicit, recording paths, trial IDs, and
reasons on failure rather than clipping invalid draws. Every new field, target, unit, model
semantic, or composition order must update the example, Schema, documentation, and contract tests
together. Changes to established mathematical meaning require a version bump, not silent
compatibility.
