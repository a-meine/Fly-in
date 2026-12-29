SHELL := /bin/sh

UV ?= uv
MAP ?= maps/easy/01_linear_path.txt
SMOKE_MAP ?= maps/easy/01_linear_path.txt
SMOKE_IMAGE ?= /tmp/opencode/flyin-visual-smoke.png

.PHONY: install run debug clean lint lint-strict visual-smoke check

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

visual-smoke:
	SDL_VIDEODRIVER=dummy SDL_AUDIODRIVER=dummy \
		PYGAME_HIDE_SUPPORT_PROMPT=1 $(UV) run python main.py \
		$(SMOKE_MAP) --screenshot $(SMOKE_IMAGE)

check: lint-strict
	$(UV) run pytest -q
	$(MAKE) visual-smoke
