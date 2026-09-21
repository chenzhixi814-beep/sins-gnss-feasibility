.PHONY: sync build test lint study study-smoke

sync:
	uv sync

build:
	uv run sins-feas build

test:
	PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run pytest -q

lint:
	uv run ruff check src tests

study:
	uv run sins-feas study configs/study.yaml

study-smoke:
	uv run sins-feas study configs/study.yaml --runs 2
