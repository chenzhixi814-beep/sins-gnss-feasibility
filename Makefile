.PHONY: sync build test lint

sync:
	uv sync

build:
	cmake -S cpp -B build
	cmake --build build

test:
	PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run pytest -q

lint:
	uv run ruff check src tests
