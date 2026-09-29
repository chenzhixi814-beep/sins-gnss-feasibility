# NPZ Data Format

This document specifies arrays actually written by `simulation-artifacts-v3`. Update it and the
regression tests whenever NPZ fields change. Every file is a `numpy.savez_compressed` archive
without object arrays; read it with `np.load(path, allow_pickle=False)`. Dtypes below use NumPy
names. `bool` means `np.bool_`, and a scalar has shape `()`, not `(1,)`.

## Location, association, and time

Each execution creates `<output-root>/<simulation.id>/<run_id>/`; old runs are neither migrated nor
overwritten. `generate` saves the first three NPZ types. `navigate` performs that generation flow
and saves the remaining three.

| File | Location relative to the run root |
| --- | --- |
| truth.npz | `trajectories/<trajectory_id>/truth.npz` |
| observations.npz, errors.npz | `cases/<instance_id>/zero/`, `cases/<instance_id>/typical/`, or `cases/<instance_id>/monte_carlo/<number>/` |
| alignment.npz, navigation.npz, navigation_errors.npz | Alongside that trial's observations.npz |

MC numbering starts at `0001` and has at least four digits. `zero` and `typical` have internal
trial number 1 without a numbered path component. An instance's configured `trajectory` links it
to shared truth. Raw and normalized configurations reside at the run root. `record.json`,
`navigation_record.json`, and `manifest.json` give paths, counts, hashes, and failure details.
Generation failures can leave both trial-generation NPZ files absent. A crashed navigation process
can leave its three NPZ files absent or partially written; use the record, exit code, and log
rather than treating file existence as completed execution. Every successfully written file has
all fixed keys below. Only `source_*` keys depend on enabled sources.

For IMU frequency `H` Hz, sample period `dt=1/H`, and `N` samples, global time starts at zero and
continues across stages.

| Data | Rows | Time of row k (zero-based Python index) |
| --- | ---: | --- |
| Truth imu, physical observations, per-sample navigation | N | `(k+1)/H`, excluding t=0 |
| Truth avp, stage_id, segment_id | N+1 | `k/H`, including t=0 |
| Error-source time series | N+1 | `k/H`, including t=0 |

Navigation `sample_index` is **one-based**: it is the observation row index plus one and the
corresponding truth AVP row index. `navigation.time_s` copies physical `imu[:,6]` directly;
native algorithm counters do not reconstruct time. Source error files do not duplicate time; read
associated `truth.avp[:,9]` instead.

Global AVP order is `[pitch, roll, yaw, VE, VN, VU, lat, lon, alt]`: angles in rad, ENU velocity
in m/s, latitude/longitude in rad, and altitude in m. IMU axes are right, forward, up (RFU);
each row holds increments over one sample interval.

## truth.npz

Shared ideal motion for one trajectory. Arrays have no missing values.

| Key | dtype | Shape | Columns / meaning |
| --- | --- | --- | --- |
| imu | float64 | (N,7) | 0–2: RFU angular increments rad; 3–5: RFU velocity increments m/s; 6: interval-end global time s |
| avp | float64 | (N+1,10) | 0–8: AVP in the order above; 9: global time s; row 0 is the explicit initial state |
| stage_id | int64 | (N+1,) | Item 0 is 0; later items use the one-based configured stage number |
| segment_id | int64 | (N+1,) | Item 0 is 0; later items use the one-based expanded segment number |

Stages and expanded segments map to `segments.csv`; zero-duration rows occupy no samples. Truth
IMU row k is at truth AVP row k+1's time, and must not be joined to AVP row k directly.

## observations.npz

Physical sensor input for one trial. Every array has first dimension N and excludes t=0.

| Key | dtype | Shape | Columns / meaning |
| --- | --- | --- | --- |
| imu | float64 | (N,7) | Truth IMU column order and units, including mounting, flexure, and additive errors; valid each sample |
| master | float64 | (N,10) | 0–8: AVP; 9: planned send time s |
| gnss | float64 | (N,7) | 0–2: VE,VN,VU in m/s; 3–5: lat,lon,alt in rad,rad,m; 6: send time s |
| master_valid | bool | (N,) | Valid master INS observation can be submitted this sample |
| gnss_valid | bool | (N,) | Valid GNSS observation can be submitted this sample |
| master_read_time | float64 | (N,) | Delayed truth read time at planned master sends; NaN otherwise |

Master sends are scheduled at integer multiples of `H/Freq_master_update`; GNSS sends at integer
multiples of `H/Freq_meaupdate`. Master and GNSS rows outside send times are entirely NaN with
false masks. Master read time is send time minus that sample's delay. Its AVP is interpolated at
the read time, with velocity error applied on the send sample. If the read precedes trajectory
start, master columns 0–8 are NaN, column 9 retains planned send time,
`master_read_time` retains a negative value, and `master_valid` is false. Do not confuse send
time with truth AVP time or reapply delay or errors in navigation. Current GNSS has no independent
dropout model: planned sends are valid.

This is the NPZ's **fixed physical representation**. The wrapper divides the first six IMU
columns by the configured period to obtain rad/s angular rate and m/s² specific force without
reordering components. It copies GNSS velocity and position columns as stored. YAML
`Imu_Data_Mode` and `Gps_Data_Mode` map unchanged to native enums, which the algorithm interprets.
Choosing `ecef` in YAML does not mean NPZ data has been converted to ECEF. The wrapper does not
add a format-consistency check, override the configuration, or convert formats. External GNSS
triggering sets Pulse/Data/LCT on valid samples; internal triggering sets LCT and native code
produces Pulse/Data. DOP placeholders are 1.0 for all three fields and satellite count is 8;
the navigation record retains these values. Master INS supplies only AVP observations, while
extra native `omgxyz_master` and `accxyz_master` fields remain zero-initialized.

## errors.npz

Traceable source and target totals on the global N+1 grid including t=0.

| Key | dtype | Shape | Meaning |
| --- | --- | --- | --- |
| source_\<source ID\> | float64 | (N+1,D) | Enabled source after activation masking; target determines D |
| error_\<target with underscores\> | float64 | (N+1,D) | Sum of all sources for a target; periods in target name become underscores |
| flexure_rate_arcmin_s | float64 | (N+1,3) | Three components of flexure rotation-vector rate, arcmin/s |

For example, `imu.gyro_additive` becomes `error_imu_gyro_additive`, and source
`gyro_repeatability` becomes `source_gyro_repeatability` without changing its ID. All eight
`error_*` keys always exist and are zero for inactive or absent sources. Disabled sources have no
`source_*` key; applicable enabled sources still have all-zero arrays in the zero experiment.
A `t` source varies over time; a single `n` source value is broadcast over time before
activation. Do not mistake an `n` source array for an MC trial axis. There is no NaN or -1
missing-value encoding.

For instances whose `init_params.AlignMode` is not `transfer`, sources targeting `imu.mounting`,
`imu.flexure`, `master.delay`, or `master.velocity` are treated as disabled even when their
configuration says `enabled: true`. They have no `source_*` array or model seeds in any
experiment. Their `error_*` arrays and `flexure_rate_arcmin_s` remain present and zero. The run
index lists only sources actually applicable to the instance.

| Target | D | Component order / meaning | Unit |
| --- | ---: | --- | --- |
| imu.gyro_additive | 3 | R,F,U gyroscope additive error | deg/h |
| imu.accel_additive | 3 | R,F,U accelerometer additive error | m/s² |
| imu.mounting | 3 | RFU mounting rotation-vector components, not Euler angles | arcmin |
| imu.flexure | 3 | RFU flexure rotation-vector components, not Euler angles | arcmin |
| master.delay | 1 | Master INS read delay | s |
| master.velocity | 3 | E,N,U velocity error | m/s |
| gnss.velocity | 3 | E,N,U velocity error | m/s |
| gnss.position | 3 | E,N,U position displacement converted into BLH | m |

Source units can differ from observation units: `gyro_additive` deg/h becomes a rad increment
during IMU generation. The model provides flexure rate under the same activation mask; it is not
computed by differencing an already masked flexure array across boundaries.

## alignment.npz

Actual initial state binding, one native initialization return, and the first alignment completion
event; this is not an additional time series.

| Key | dtype | Shape | Meaning |
| --- | --- | --- | --- |
| initial_avp | float64 | (9,) | AVP resolved from initial_input before the call; angles converted from deg to rad |
| origin_blha | float64 | (4,) | lat rad, lon rad, alt m, azimuth rad |
| initialization_return | int64 | () | Native initial_navigation return: 1 success, 0 failure |
| alignment_end_seen | bool | () | Whether the first actual ALIGNMENT_END occurred |
| alignment_end_sample | int64 | () | One-based global event sample; -1 if absent |
| alignment_end_time_s | float64 | () | Event sample's global time s; NaN if absent |
| alignment_attitude_rad | float64 | (3,) | Internal Att pitch, roll, yaw after the event; all NaN if absent |
| alignment_avp | float64 | (9,) | Internal AVP snapshot after the event; all NaN if absent |

For event sample s, `alignment_avp` equals `navigation.state_avp[s-1]`, event time equals
`navigation.time_s[s-1]`, and that sample's `phase_response` is 2. The first event sample still
sends the alignment command; `after_alignment` begins on the next sample. Initial values bind
once, and native modifications to input structures persist. Do not invent alignment results from
truth or the last state if no completion event occurs.

## navigation.npz

One row per native `main_navigation` call: N rows for all physical IMU samples.

| Key | dtype | Shape | Meaning / unit |
| --- | --- | --- | --- |
| sample_index | int64 | (N,) | One-based global sample index, 1…N |
| time_s | float64 | (N,) | Global time s |
| phase_command | int64 | (N,) | Actual native command sent before this call |
| phase_response | int64 | (N,) | Actual main_navigation return enum |
| error_code | int64 | (N,) | Post-call INTERNAL.NaviKfMat.Error_Code, including early returns |
| state_avp | float64 | (N,9) | Post-call internal SINSdata.Att, Venu, Lat/Lon/Alt snapshot in AVP order |
| output_avp | float64 | (N,9) | Actually refreshed NAVI_OUTPUT.Att.ENUtoRFU_312, Avp_n.Vel/Pos in AVP order |
| output_written | bool | (N,) | Whether native navigation_output was called this sample |
| imu_sent | bool | (N,) | IMU.Data_flg supplied; currently true every sample |
| master_sent | bool | (N,) | Valid master data submitted; equals master_valid |
| gnss_sent | bool | (N,) | Valid GNSS data submitted; equals gnss_valid |
| counter_sins | int64 | (N,) | Post-call SINSdata.Num_SINS, uncorrected native update count |
| counter_kalman | int64 | (N,) | Post-call NaviKfMat.Kalman_total_Cnt, uncorrected accumulated filter count |
| counter_gnss_pulse | int64 | (N,) | Post-call NaviKfMat.Pulse_Cnt, uncorrected native pulse count |
| counter_gnss_data | int64 | (N,) | Post-call NaviKfMat.Data_Cnt, uncorrected native GNSS data count |
| gyro_bias_rad_s | float64 | (N,3) | RFU SINSdata.Inseb compensation, rad/s |
| accel_bias_mps2 | float64 | (N,3) | RFU SINSdata.Insdb compensation, m/s² |

`output_written` follows the native main_navigation output branches: SINS_ING, INAV_ING, and
ALIGNMENT_END when `lat_is_available_in_alignment` is enabled. Unrefreshed `output_avp` rows are
all NaN rather than reusing previous output. `state_avp` retains native state, including zeros,
even before alignment. Native NaN/Inf values remain unchanged; finite values alone do not imply
validity or acceptable accuracy. Input sent/valid flags show submission, not algorithm
consumption, successful filter update, or acceptable output. Counts widen to int64 without
correction or monotonicity enforcement and cannot replace global sample indices; native code may
reset them.

## navigation_errors.npz

Every successfully executed navigation trial saves analytical errors, without automatically
judging algorithm health or engineering accuracy. Navigation row k uses one-based
`sample_index[k]` to select the same-numbered truth `avp` row. Alignment attitude error compares
the internal attitude at the first `ALIGNMENT_END` to truth at that sample. Formal navigation uses
`output_avp` only after that event and only where `output_written=true`. All nine errors are NaN
on invalid rows.

| Key | dtype | Shape | Meaning |
| --- | --- | --- | --- |
| sample_index | int64 | (N,) | One-based global navigation sample index |
| time_s | float64 | (N,) | Navigation global time s |
| alignment_valid | bool | () | Whether a first alignment completion event exists |
| alignment_sample | int64 | () | One-based first completion sample; -1 if absent |
| alignment_attitude_error_deg | float64 | (3,) | Shortest signed pitch, roll, yaw angle differences in deg; all NaN if absent |
| output_valid | bool | (N,) | Actually refreshed output samples after alignment ends |
| avp_error | float64 | (N,9) | Pitch, roll, yaw angle differences in deg; VE,VN,VU velocity differences in m/s; E,N,U position differences in m |

For position error, convert output and same-sample truth BLH separately to ECEF and project their
difference into the local ENU frame **at the truth position**. Angle differences wrap to
[-180°, 180°). If alignment never completes, all `output_valid` values are false.

### Commands, responses, and fault codes

| Command | Native enum | YAML mode |
| ---: | --- | --- |
| 0 | STANDBY_ZER | Not sent by this executor |
| 1 | ALIGNMENT_ONE | Initial alignment |
| 2 | PRESINS_TWO | presins |
| 3 | SINS_THR | sins |
| 4 | INAV_FOU | integrated |

| Response | Native enum | Meaning |
| ---: | --- | --- |
| 0 | STAERROR | State error or unmet input/initialization condition |
| 1 | ALIGNMENT_ING | Alignment in progress |
| 2 | ALIGNMENT_END | Alignment complete |
| 3 | PRESINS_ING | Prelaunch navigation |
| 5 | SINS_ING | Inertial navigation |
| 6 | INAV_ING | Integrated navigation |
| 7 | WAITTING_MASTER | Waiting for master INS |
| 8 | PRECISION_KEEPING | Native name, not this project's accuracy verdict |

| error_code (hex) | Native enum | Native meaning |
| --- | --- | --- |
| FF | INI_FAILURE | Initialization failure |
| 00 | INIT_FINISHED | Initialization finished |
| 01 | ALIGNMENT_PROCESSING | Initial alignment |
| 02 | PRE_LAUNCH_PROCESSING | Prelaunch navigation |
| 03 | SINS_PROCESSING | Inertial navigation |
| 04 | SINS_GNSS_PROCESSING | Integrated navigation |
| 05 | SINS_GNSS_CONVERGENT | Native convergence flag |
| 06 | SINS_GNSS_DIVERGENT | Native divergence flag |
| 07 | MATRIX_SINGULAR | Singular matrix |
| 08 | GPS_SHORT_TERM_LOSS | Short-term loss |
| 09 | GPS_LONG_TERM_LOSS | Long-term loss |
| 0A | SINS_GPS_RESET | Reset integrated navigation |
| 0B | PULSE_CYCLE_UNDER_FRE | External pulse rate too low |
| 0C | DATA_CYCLE_UNDER_FRE | External data rate too low |
| 0D | PULSE_DATA_CYCLE_UNDER_FRE | Both external pulse and data rates too low |
| 0E | PULSE_CYCLE_OVER_FRE | External pulse rate too high |
| 0F | DATA_CYCLE_OVER_FRE | External data rate too high |
| 10 | PULSE_DATA_CYCLE_OVER_FRE | Both external pulse and data rates too high |
| 11 | LCT_CYCLE_UNDER_FRE | Internal location-flag rate too low |
| 12 | LCT_CYCLE_OVER_FRE | Internal location-flag rate too high |
| 13 | SINS_RESET | Inertial navigation reset |

These are native names and values, not automatic health or accuracy conclusions.

### Control and records

Switch times must lie on the configured IMU grid. A global switch resolves with `at_s*H`; a
relative switch adds `at_s*H` to the first alignment-end sample, never to a predicted completion
time. `navigation_record.json` retains YAML controls, each `resolved_sample`, and its status:
`executed`, `before_alignment`, `conflict`, `out_of_range`, `alignment_not_completed`, or
`already_elapsed`. An unresolved relative sample is -1. A global switch due before alignment
completion is `before_alignment`. Multiple switches on one later sample are all `conflict`. If a
manual switch coincides with automatic `after_alignment`, the automatic one executes and the
manual one is `conflict`. Relative offset zero is `already_elapsed` when the event becomes known,
after the pre-call opportunity has passed. Out-of-range or incomplete-alignment switches are
recorded without replay, reordering, or mode changes. Execution `complete` means only that all
samples were processed.

Navigation records also contain all 14 initialization settings, actual native enum values,
initial values, call counts, field dtypes and shapes, AVP columns, observation/output/source/library
hashes, process exit code, and log hash. A crashed process cannot confirm completed call counts;
those fields remain JSON `null`, never fabricated as 0 or N. Logs contain native and Python
stdout/stderr.

## Reading example

Set `run_dir` to a run-directory Path or string, and `trajectory_id` and `instance_id` to IDs with
a successful zero navigation trial in that run. This example reads all six NPZ types (use a
numbered directory for MC):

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
with np.load(trial_dir / "navigation_errors.npz", allow_pickle=False) as residual:
    assert residual["avp_error"].shape == (len(observation_time), 9)
    assert np.isnan(residual["avp_error"][~residual["output_valid"]]).all()
```
