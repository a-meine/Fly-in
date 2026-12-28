"""CLI for clean protocol output and optional metrics/visualization."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Optional, Sequence

from .parser import ParseError, parse_map
from .pathfinding.errors import PathError
from .pathfinding.flow_router import FlowRouter
from .simulation.engine import SimulationEngine
from .simulation.validator import ScheduleValidationError


def build_arg_parser() -> argparse.ArgumentParser:
    """Build the public CLI shared by ``main.py`` and ``python -m flyin``."""
    parser = argparse.ArgumentParser(
        prog="flyin",
        description="Coordinate drones with time-expanded integral max-flow.",
    )
    parser.add_argument("mapfile", type=Path, help="Path to a map definition file.")
    parser.add_argument(
        "--visual",
        action="store_true",
        help="Open the interactive Pygame replay after printing the schedule.",
    )
    parser.add_argument(
        "--metrics",
        action="store_true",
        help="Print search metrics to stderr (never protocol stdout).",
    )
    parser.add_argument(
        "--time-budget",
        type=float,
        default=30.0,
        metavar="SECONDS",
        help="Finite exact-search budget before using the best safe schedule.",
    )
    parser.add_argument(
        "--node-limit",
        type=int,
        default=250_000,
        metavar="COUNT",
        help="Maximum time-expanded nodes per attempt (default: 250000).",
    )
    parser.add_argument(
        "--no-optimize",
        action="store_true",
        help="Skip min-cost secondary routing after Dinic finds the horizon.",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Parse, route, validate, print, and optionally visualize one map."""
    args = build_arg_parser().parse_args(argv)
    if args.time_budget <= 0 or args.node_limit <= 0:
        print("error: time budget and node limit must be positive", file=sys.stderr)
        return 2
    try:
        map_data = parse_map(args.mapfile)
        router = FlowRouter(
            time_budget=args.time_budget,
            node_limit=args.node_limit,
            optimize=not args.no_optimize,
        )
        engine = SimulationEngine(map_data, router=router)
        result = engine.solve()
        engine.run()
    except BrokenPipeError:
        return 0
    except (OSError, ParseError) as exc:
        print(f"input error: {exc}", file=sys.stderr)
        return 1
    except (PathError, ScheduleValidationError) as exc:
        print(f"routing error: {exc}", file=sys.stderr)
        return 3

    if args.metrics:
        print(
            f"map={args.mapfile} turns={result.schedule.total_turns} "
            f"moves={result.schedule.total_moves} "
            f"lower_bound={result.lower_bound} optimal={str(result.optimal).lower()} "
            f"attempts={result.attempts} algorithm={result.algorithm!r} "
            f"elapsed={result.elapsed_seconds:.6f}s",
            file=sys.stderr,
        )
    if args.visual:
        try:
            import pygame
            from .render.pygame_renderer import PygameRenderer
        except ImportError as exc:
            print(f"visualization error: {exc}", file=sys.stderr)
            return 4
        try:
            PygameRenderer(map_data, result.schedule).run()
        except (pygame.error, RuntimeError) as exc:
            print(f"visualization error: {exc}", file=sys.stderr)
            return 4
    return 0
