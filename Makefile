SHELL := /bin/sh

UV ?= uv
MAP ?= maps/easy/01_linear_path.txt

.PHONY: install run debug clean lint lint-strict check

install:
	$(UV) sync --dev

run:
	$(UV) run python main.py $(MAP)

debug:
	$(UV) run python -m pdb main.py $(MAP)

clean:
	find . \( -path ./.git -o -path ./.venv \) -prune -o \
		-type d -name __pycache__ -prune -exec rm -rf {} +
	rm -rf .mypy_cache .pytest_cache .ruff_cache .coverage htmlcov

lint:
	$(UV) run flake8 .
	$(UV) run mypy . --warn-return-any --warn-unused-ignores \
		--ignore-missing-imports --disallow-untyped-defs --check-untyped-defs

lint-strict:
	$(UV) run flake8 .
	$(UV) run mypy . --strict

check: lint-strict
	$(UV) run pytest -q
