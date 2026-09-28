# Working agreements

- Do not run `git commit` or create a worktree unless explicitly requested.
- Work in this checkout. Preserve unrelated user changes.
- Use project-local `.venv`, Python 3.12 and uv; do not install dependencies into system Python.
- Keep `pyproject.toml`, `uv.lock`, `.python-version` versioned and `.venv/` ignored.
- `demo_windows/` is entirely read-only, including historical projects and reference data.
  Never add or upload files from this directory.

## Scope and structure

The project contains the unique configuration contract (`configs/simulation.yaml`,
`docs/simulation_configuration_spec.md`, `schemas/simulation.schema.json`), PSINS mathematical
core and formula verification in `src/sins_feas/`, and the native C++ navigation library in `cpp/`.
The `python -m sins_feas generate` entry point produces PSINS truth, error processes,
physical IMU/master/GNSS observations, manifests, and offline plots. The `navigate` command
runs the same generation flow followed by isolated native navigation trials and raw records.
Navigation mode switching is connected; health and engineering accuracy assessment remain deferred.
Generation and navigation use the v2 configuration contract; generate does not execute navigation. Do not reintroduce legacy CLI, workflow, configuration or output protocols.

Preserve the native algorithm sources, structs, enums and function interfaces unless specifically
asked to change them. CMake builds the C++17 static library `sins_navigation` with public headers.
Generated build output and Python caches are not source artifacts.

## Development and verification

Use `make sync` and `make lint test build`. Pytest disables external plugin autoload.
Keep Python annotations, four-space indentation, snake_case and Ruff's 100-character limit.
C++ must remain C++17 compatible and warning-clean with the configured flags.
Tests cover strict YAML source acceptance, Schema, documentation snippets, C++ initialization
fields, trajectory expansion, arrays, continuous time, attitude normalization and reference formulas.
The MATLAB scenario and exported reference data live in `tests/fixtures/`; reference files are
read-only and missing data must skip explicitly. Core regression tests must not generate research runs.
Use `docs/generation_and_navigation_guide.md` for CLI options and artifact details. Monte Carlo trial counts
come only from each instance's YAML `experiments.monte_carlo.runs`; `--mc-runs` is removed.
Each run creates `<output-root>/<simulation.id>/<run_id>/` (default `runs/`), with
`index.md`, `manifest.json`, `trajectories/<id>/`, and `cases/<instance_id>/`.
Existing run directories must not be overwritten or changed.
Only Monte Carlo trials have numbered directories; zero/typical files live directly in their
experiment directory. No CLI or internal instance/experiment filters. Keep all six NPZ artifact
contracts synchronized with `docs/npz_data_format.md`.

Attitude is [pitch, roll, yaw], velocity is ENU, position is [lat(rad), lon(rad), alt(m)].
IMU arrays contain per-sample increments. Preserve the global trajectory time axis and PSINS formulas.
The mathematical core receives explicit initial, segments and imu_hz arguments; it is not a YAML loader.

## Contract and evidence

Update the example, schema, specification and regression tests together for contract changes.
Separate YAML source checks, Schema checks, cross-field semantics and runtime checks.
Before any new feasibility or evidence-producing task, read `docs/feasibility_evidence_guidelines.md`.
Its separation of truth, interface, algorithm-health and engineering-accuracy conclusions is mandatory.
Its example matrices are not. Static acceptance or formula comparison cannot certify engineering accuracy.
