# Generation and Navigation Run Guide

`generate` creates PSINS truth, error processes, and physical IMU, master INS, and GNSS observations.
`navigate` performs the same generation flow internally, then runs native navigation and records
raw results; a separate `generate` run is not required. Algorithm health and engineering accuracy
are not assessed automatically. See the [configuration specification](simulation_configuration_spec.md),
[PSINS trajectory guide](psins_trajectory_guide.md),
[feasibility evidence guidelines](feasibility_evidence_guidelines.md), and
[NPZ data format](npz_data_format.md) for the respective contracts.

## Setup and commands

Run from the repository root with the project-local Python 3.12 `.venv` and uv:

```bash
make sync
make lint test build
uv run python -m sins_feas validate configs/simulation.yaml
uv run python -m sins_feas generate configs/simulation.yaml
uv run python -m sins_feas navigate configs/simulation.yaml --jobs 4
```

`validate` accepts the same optional configuration path (default `configs/simulation.yaml`). It
checks strict YAML source rules, JSON Schema, and cross-field semantics, reports the first error
with exit code 1, or prints `Configuration validation passed: <path>` with exit code 0. It creates no run
directory, does not build C++, and does not execute generation, navigation, or runtime physical
checks. It has no output, run name, or jobs options.

`generate` and `navigate` process **all trajectories and all enabled experiments in all instances**. Instance
lists, experiment switches, and MC counts come only from YAML. `--instance`, `--experiment`, and
`--mc-runs` have been removed, and internal run functions do not accept those filters. Copy and
edit the YAML to narrow a scenario. Both commands display English stage progress on stderr for
trajectories, trials, and plots. `navigate` also reports native build, navigation trials, and
navigation error aggregation. Each stage occupies one terminal line and updates in place, leaving
a final state when complete. If stderr is redirected, it writes only one completed line per stage.
Parallel trial progress follows actual completion order. Stdout contains only the final run
path for scripts to consume. Relative paths are relative to the current working directory.

| Option | Default and constraints |
| --- | --- |
| `config` | Optional positional argument for all three commands, default `configs/simulation.yaml`; must satisfy the v2 YAML contract |
| `--output-root` | `runs`; simulation ID and run ID are appended |
| `--run-name` | UTC time plus random suffix by default; one directory name only; existing directories cannot be overwritten |
| `--jobs` | `navigate` only; positive integer, default `min(4, CPU count)`; maximum concurrent isolated navigation processes |
| `--help` | Shows subcommand options without creating a run directory |

```bash
uv run python -m sins_feas generate configs/generation_branches.yaml --output-root /tmp/sins-runs
uv run python -m sins_feas navigate configs/simulation.yaml --run-name review_01 --jobs 2
```

A fixed run name can succeed only once. In the default [complete example](../configs/simulation.yaml),
`combined` and `transfer` each have 10 MC trials; other instances have MC disabled. The
[generation branch configuration](../configs/generation_branches.yaml) demonstrates representative
trajectories, error targets, and models.

## Source changes and build

uv loads Python from this repository's `src` directory. Reinstallation is unnecessary when
dependencies have not changed. If they change, update `pyproject.toml` and `uv.lock` with uv, then
run `make sync`. CMake builds the C++17 `sins_navigation` static library and the
`sins_navigation_wrapper` shared library. At startup, `navigate` runs an incremental CMake build
and checks its output, so it needs CMake and a C++17 compiler. `generate` does not call navigation.

The navigation layer makes one whole-trial call through ctypes. All 14 initialization settings are
mapped from YAML. Initial AVP and origin come from `initial_input`; angular fields are converted to
radians. Initialization happens once, and changes the native algorithm makes to input structures
persist. Format enums do not change the fixed physical NPZ representation. Navigation records
contain wrapper, native source, and library hashes; the generation manifest contains Python source
hashes.

## Run directory

Every execution creates `<output-root>/<simulation.id>/<run_id>/`. Manifest paths are relative to
this root. Existing directories remain read-only; historical `zero/0001` or `typical/0001` layouts
are not migrated.

```text
<output-root>/<simulation.id>/<run_id>/
  config.yaml
  config.normalized.json
  manifest.json
  index.md
  trajectories/<trajectory_id>/
    truth.npz
    segments.csv
    summary.json
    interactive.html
    plots/avp_overview.png
    plots/imu_overview.png
  cases/<instance_id>/
    interactive.html
    plots/input/<observation_variable>.png
    plots/output/alignment_attitude_error.png  # navigate only
    plots/output/<avp_error_variable>.png       # navigate only
    zero/                                      # trial files directly here
    typical/                                   # trial files directly here
    monte_carlo/0001/                          # only MC has a numbered level
```

Each successfully generated trial has `observations.npz`, `errors.npz`, and `record.json`.
`navigate` adds `alignment.npz`, `navigation.npz`, `navigation_errors.npz`,
`navigation_record.json`, and `navigation.log` in the same directory. Failed generation or process
runs retain failure records and available data without resampling or renumbering.

`index.md` links truth, phase boundaries, trials, raw navigation results, and input/output plots.
The truth interactive page shows 15 IMU/AVP components and an East–North track. The instance
interactive page and its 21 PNG files in `plots/input/` overlay all successful observation trials.
Both interactive pages have English UI text. `navigate` extends the instance page with a per-trial
alignment attitude error table and nine selectable navigation AVP error variables in a separate
left sidebar. `plots/output/` contains the same table and nine per-variable curves, overlaying all
successful navigation trials for that instance. Curves with no valid output state why. The errors
support analysis only and do not automatically judge health or engineering accuracy. The input
YAML `version: simulation-config-v2` identifies the configuration contract. The output
`manifest.json` field `artifact_version: simulation-artifacts-v3` identifies the generated
artifact layout and NPZ protocol. These are separate versioned contracts and need not match.

## Navigation scheduling and failure records

The main process finishes generation first. Scheduler threads then run up to `jobs` independent
processes, one trial per process. Each process calls all samples sequentially and writes only to
its trial directory; the main process aggregates the root manifest and index. Seeds do not depend
on process IDs, scheduling order, or `jobs`. Serial and parallel results match for the same trial.

Execution starts in `ALIGNMENT_ONE`. On the sample after the first actual `ALIGNMENT_END`, it sends
`after_alignment`. Later switches resolve against the global sample number or the actual alignment
completion sample. Incomplete alignment and switches that are early, conflicting, out of range, or
already elapsed are recorded without replay, input changes, or automatic reset based on error,
attitude, or fault code. Global switches due before alignment finishes are skipped. Multiple
switches due on the same later sample are all skipped; if one coincides with the automatic switch,
the automatic switch executes and the manual switch is skipped. See the status rules in the
[NPZ data format](npz_data_format.md).

Each generation `record.json` stores seeds, error sampling information, valid observation counts,
and file hashes. Each scheduled trial's `navigation_record.json` stores configuration mappings,
initialization return, call counts, actual switch outcomes, field descriptions, and hashes.
`navigation.log` collects stdout and stderr. If a process exits abnormally, its exit code is saved
(a POSIX signal termination is negative), unknown call counts remain JSON `null`, and other tasks
continue. Trials whose generation failed have `navigation: skipped` in the root manifest.

A navigation status of `complete` means the process finished and raw records are complete. An
unfinished alignment or native error code does not automatically change that execution status or
establish algorithm health. Process, generation, or plotting failures set the root status to
`complete_with_failures`. Invalid YAML, Schema, or cross-field semantics do not create a run
directory.

Automatic integrity checks cover generation hashes, sample and valid counts, the time axis,
navigation output hashes, call counts, sample indices, input masks, NaN on unwritten output, and
the first alignment event relationship. Static contract checks, formula comparisons, successful
execution, and complete records do not replace algorithm health or engineering accuracy assessment.
