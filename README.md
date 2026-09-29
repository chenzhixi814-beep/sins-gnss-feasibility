# SINS/GNSS Physical Data Generation and Navigation Interface

This project generates configuration-driven PSINS continuous trajectory truth, error processes,
and disturbed physical IMU, master INS, and GNSS observations. The Python core includes reference
formulas and regression checks. A thin shared wrapper connects the C++17 `sins_navigation` static
library to YAML-driven navigation trials, mode switching, and raw execution records.
`generate` produces data only; `navigate` generates data and then runs navigation. Algorithm health
and engineering accuracy assessments remain deferred.

## Getting started

From the repository root, use the project-local Python 3.12 `.venv` and uv:

```bash
make sync
make lint test build
```

`make build` uses CMake to build the `sins_navigation` static library and its thin shared wrapper.
Regression tests do not create research runs. MATLAB comparison tests read exported reference data
from `tests/fixtures/reference/` and explicitly skip when the data is missing.

The default configuration processes every trajectory and every enabled experiment in each instance:

```bash
uv run python -m sins_feas validate configs/simulation.yaml
uv run python -m sins_feas generate configs/simulation.yaml
uv run python -m sins_feas navigate configs/simulation.yaml --jobs 4
```

`validate` checks strict YAML, JSON Schema, and cross-field configuration rules. It reports the
first error without creating a run directory or building C++. It does not generate data, run
navigation, or perform runtime physical checks.

Run the generation branch example:

```bash
uv run python -m sins_feas generate configs/generation_branches.yaml
```

See output and concurrency options:

```bash
uv run python -m sins_feas navigate --help
```

The [complete example](configs/simulation.yaml) is the default configuration. The
[generation branch configuration](configs/generation_branches.yaml) covers representative
trajectories, error targets, random models, and activation scopes. Monte Carlo trial counts come
only from each instance's YAML `experiments.monte_carlo.runs`; the default `combined` and `transfer`
instances each run 10 MC trials. Each invocation creates a new
`runs/<simulation.id>/<run_id>/` directory. `index.md` is the human entry point, while
`manifest.json` records statuses and file hashes. Trajectories and instances have offline
interactive pages and PNG plots; full precision arrays are stored in NPZ files. Files for `zero`
and `typical` trials live directly in those directories; only MC trials have numbered directories.
See the [generation and navigation guide](docs/generation_and_navigation_guide.md) for paths and CLI options.

## Specifications and limits

- [Simulation configuration specification](docs/simulation_configuration_spec.md) and
  [JSON Schema](schemas/simulation.schema.json): the configuration contract, units, and validation responsibilities.
- [PSINS trajectory guide](docs/psins_trajectory_guide.md): trajectory segments, arrays, and reference formulas.
- [Native C++ header](cpp/navi_algorithm.h): the navigation algorithm interface; native algorithm sources remain unchanged.
- [NPZ data format](docs/npz_data_format.md): fields, dtypes, shapes, units, and a reading example for all six NPZ artifacts.
- [Feasibility evidence guidelines](docs/feasibility_evidence_guidelines.md): distinct requirements for truth, interface, algorithm health, and engineering accuracy evidence.

Generated observations use RFU IMU increments, ENU velocity, and BLH position. The wrapper converts
increments to rates once and passes configured format enums through to the native algorithm. It
does not override the configuration or reorder observations. Static contract checks and formula
comparisons alone cannot establish navigation algorithm health or engineering accuracy.
