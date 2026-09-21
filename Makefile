.PHONY: sync build test lint demo zero monte-carlo

sync:
	uv sync

build:
	uv run sins-feas build

test:
	PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run pytest -q

lint:
	uv run ruff check src tests

demo:
	uv run sins-feas run configs/demo_490s.yaml

zero:
	uv run sins-feas zero configs/zero_error.yaml

monte-carlo:
	uv run sins-feas monte-carlo configs/demo_490s.yaml
