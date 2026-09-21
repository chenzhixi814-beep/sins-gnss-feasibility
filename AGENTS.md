# Repository Guidelines

## Project Structure & Module Organization

Python orchestration lives in `src/sins_feas/`: `cli.py` exposes the `sins-feas` command, `pipeline.py` coordinates experiments, and `trajectory.py`, `config.py`, and `analysis.py` handle their named concerns. The Linux navigation driver and editable algorithm sources are in `cpp/`; `demo_windows/legacy/` is archival and must not be used for builds or modified by runs. Scenario definitions belong in `configs/*.yaml`, tests in `tests/`, and design or operating notes in `docs/`. Treat `build/`, `runs/`, caches, and generated reports as disposable outputs, not source files.

## Build, Test, and Development Commands

Use the project-local `uv` environment (Python 3.12 or 3.13):

- `make sync` — install locked runtime and development dependencies from `uv.lock`.
- `make build` — compile the C++17 driver into `build/sins_driver` through the Python CLI and CMake.
- `make test` — run the pytest suite with external plugin autoload disabled.
- `make lint` — run Ruff checks over `src/` and `tests/`.
- `make demo` / `make zero` — execute the standard or zero-error scenario.
- `uv run sins-feas monte-carlo configs/monte_carlo.yaml --runs 2` — perform a quick Monte Carlo smoke test.

## Coding Style & Naming Conventions

Python uses four-space indentation, type annotations where they clarify interfaces, a 100-character line limit, and Ruff with the Python 3.12 target. Use `snake_case` for functions, modules, variables, configuration keys, and test files; use `PascalCase` for classes. Keep C++ compatible with C++17 and warning-clean under `-Wall -Wextra -Wpedantic`. Preserve established navigation units and conventions: attitude is `[pitch, roll, yaw]`, velocity is ENU, and position is `[lat(rad), lon(rad), alt(m)]`.

## Testing Guidelines

Pytest discovers `tests/test_*.py`; name test functions `test_<behavior>`. Add focused unit tests for configuration, trajectory, or analysis changes, and source/build checks for C++ changes. Run `make lint test build` before submitting. For pipeline changes, run a two-trial smoke scenario and inspect the generated statistics and report under `runs/`.

## Commit & Pull Request Guidelines

Git history is not included in this checkout, so no repository-specific commit convention can be inferred. Use short, imperative subjects such as `Add GNSS dropout scenario`, and keep unrelated changes separate. Pull requests should explain the scenario or algorithm impact, list commands run, link relevant issues, and include key statistics or report screenshots when outputs change. Do not commit generated `build/`, `runs/`, cache, or virtual-environment content.
