# Repository Guidelines

## Project Structure & Module Organization

Python code lives in `src/sins_feas/`. `cli.py` defines the `sins-feas` commands; `study.py` and `study_model.py` run the study matrix and generate trajectories; `injection.py` verifies one continuous zero-error run. The C++17 navigation driver and editable algorithm are in `cpp/`. Keep the active scenario in `configs/study.yaml`, tests in `tests/`, and operating notes in `docs/`. `demo_windows/legacy/` is archival and must not be used for builds or modified by runs. Treat `build/`, `runs/`, caches, and `.venv/` as generated output.

## Build, Test, and Development Commands

Use the project-local `uv` environment with Python 3.12 or 3.13:

- `make sync` installs dependencies from `uv.lock`.
- `make build` compiles `build/sins_driver` with CMake.
- `make lint` runs Ruff on `src/` and `tests/`.
- `make test` runs pytest with external plugin autoload disabled.
- `uv run sins-feas verify-injection configs/study.yaml` checks the 200 Hz, 470 s continuous zero-error trajectory and writes a new `runs/injection_<UTC>/` directory.
- `make study-smoke` runs two trials per Monte Carlo condition; `make study` runs the configured full matrix and report. These commands can take substantially longer than unit tests.

## Coding Style & Navigation Conventions

Use four-space indentation, clear type annotations, `snake_case` names, and Ruff's 100-character line limit for Python. Use `PascalCase` for classes. Keep C++ compatible with C++17 and warning-clean under `-Wall -Wextra -Wpedantic`. Attitude is `[pitch, roll, yaw]`, velocity is ENU, position is `[lat(rad), lon(rad), alt(m)]`, and IMU files contain per-sample increments. Preserve the global time axis across alignment and navigation.

## Testing Guidelines

Pytest discovers `tests/test_*.py`; name tests `test_<behavior>`. Add focused tests for trajectory, configuration, input mapping, and phase-switch behavior. Run `make lint test build` before submitting. For pipeline changes, run `verify-injection` and check `phase_transitions.json`, `outputs/navigation.tsv`, and the generated notebooks. For study-matrix changes, inspect the smoke-run statistics and report.

## Commit & Pull Request Guidelines

The visible history contains only the baseline import, so no established commit style exists. Use short imperative subjects, such as `Fix alignment input mapping`. PRs should describe algorithm or scenario impact, list verification commands, link relevant issues, and include key statistics or figures when outputs change. Do not commit generated outputs. Do not run `git commit` or create a worktree unless explicitly requested.

## Versioned Study Artifacts

Before starting any new feasibility or evidence-producing task, read
`docs/通用论证操作规范.md`. Its separation of truth, interface, algorithm-health,
and engineering-accuracy conclusions is mandatory; its example matrices are not.

Changes to study artifacts must update `docs/运行产物与文档规范.md`, the shared
`study_contract.py` inventory, generators, and validation regression tests together.
Never repair only one generated run. Preserve existing run directories; legacy
runs receive read-only compatibility checks and cannot claim `study-output-v2`.
A study is completed only after `validate-study` passes; this certifies evidence
completeness and consistency, not engineering accuracy. Do not omit failed trials.
