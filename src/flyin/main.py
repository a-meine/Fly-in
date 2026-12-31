"""CLI for clean protocol output, metrics, tracing, and visualization."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Optional, Sequence

from .parser import ParseError, parse_map, parse_stream
from .pathfinding.errors import PathError
from .pathfinding.flow_router import FlowRouter
from .simulation.engine import SimulationEngine
from .simulation.validator import ScheduleValidationError, ScheduleValidator


def build_arg_parser() -> argparse.ArgumentParser:
    """Build the public CLI shared by ``main.py`` and ``python -m flyin``."""
    parser = argparse.ArgumentParser(
        prog="flyin",
        description="Coordinate drones with time-expanded integral max-flow.",
    )
    parser.add_argument(
        "mapfile",
        type=Path,
        nargs="?",
        help="Path to a map definition file, or '-' to read stdin.",
    )
    parser.add_argument(
        "--visual",
        action="store_true",
        help="Open the interactive Pygame replay after printing the schedule.",
    )

    parser.add_argument(
        "--high-contrast",
        action="store_true",
        help="Use the high-contrast visualization palette (toggle with F2).",
    )
    parser.add_argument(
        "--metrics",
        action="store_true",
        help="Print search metrics to stderr (never protocol stdout).",
    )
    parser.add_argument(
        "--time-budget",
        type=float,
        default=None,
        metavar="SECONDS",
        help="Exact-search seconds (default: 30).",
    )
    parser.add_argument(
        "--node-limit",
        type=int,
        default=None,
        metavar="COUNT",
        help="Maximum time-expanded nodes (default: 250000).",
    )
    parser.add_argument(
        "--no-optimize",
        action="store_true",
        help="Skip min-cost secondary routing after Dinic finds the horizon.",
    )
    return parser


def _validate_args(
    parser: argparse.ArgumentParser, args: argparse.Namespace
) -> None:
    """Validate the single-map argument."""
    if args.mapfile is None:
        parser.error("the following arguments are required: mapfile")


def _run_single(args: argparse.Namespace) -> int:
    """Parse, route, validate, print, and optionally visualize one map."""
    try:
        if str(args.mapfile) == "-":
            map_data = parse_stream(sys.stdin)
        else:
            map_data = parse_map(args.mapfile)
        router = FlowRouter(
            time_budget=args.time_budget,
            node_limit=args.node_limit,
            optimize=not args.no_optimize,
        )
        engine = SimulationEngine(map_data, router=router)
        result = engine.solve()
        ScheduleValidator(map_data).validate(result.schedule)
        engine.run()
    except BrokenPipeError:
        return 0
    except (OSError, ParseError) as exc:
        print(f"input error: {exc}", file=sys.stderr)
        return 1
    except PathError as exc:
        print(f"routing error: {exc}", file=sys.stderr)
        return 3
    except ScheduleValidationError as exc:
        print(f"validation error: {exc}", file=sys.stderr)
        return 5

    if args.metrics:
        print(
            f"map={args.mapfile} turns={result.schedule.total_turns} "
            f"moves={result.schedule.total_moves} "
            f"distance_bound={result.distance_bound} "
            f"throughput_bound={result.throughput_bound} "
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
            PygameRenderer(
                map_data,
                result.schedule,
                high_contrast=args.high_contrast,
            ).run()
        except (pygame.error, RuntimeError) as exc:
            print(f"visualization error: {exc}", file=sys.stderr)
            return 4
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run single-map routing and optional diagnostics or visualization."""
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    _validate_args(parser, args)
    invalid_time = args.time_budget is not None and args.time_budget <= 0
    invalid_nodes = args.node_limit is not None and args.node_limit <= 0
    if invalid_time or invalid_nodes:
        print("error: time budget and node limit must be positive", file=sys.stderr)
        return 2
    return _run_single(args)
