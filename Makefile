SHELL := /bin/sh

UV ?= uv
MAP ?= maps/easy/01_linear_path.txt
SMOKE_MAP ?= maps/easy/01_linear_path.txt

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
		PYGAME_HIDE_SUPPORT_PROMPT=1 $(UV) run python -c \
		"from pathlib import Path; from flyin.parser import parse_map; \
		from flyin.pathfinding import FlowRouter; \
		from flyin.render.pygame_renderer import PygameRenderer; \
		import pygame; m = parse_map(Path('$(SMOKE_MAP)')); \
		r = PygameRenderer(m, FlowRouter(time_budget=5).solve(m).schedule, \
		width=640, height=480); s = pygame.Surface((640, 480)); \
		[r.draw(s, i) for i in sorted({0, r.frame_count // 2, \
		r.frame_count - 1})]; print('visualization smoke: status=ok')"

check: lint-strict
	$(UV) run pytest -q
	$(MAKE) visual-smoke
