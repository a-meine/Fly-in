"""Globally coordinated minimum-horizon routing using time-expanded flow."""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Callable, Dict, List, Literal, Mapping, Optional, Tuple, Union

from ..model import Graph, Map, Zone, ZoneType
from ..simulation.schedule import Schedule
from ..simulation.validator import ScheduleValidationError, ScheduleValidator
from .bounds import CapacityCutLowerBound
from .dijkstra import Dijkstra
from .dinic import MinCostMaxFlow
from .errors import FlowDecompositionError, RoutingTimeoutError
from .time_expanded import TimeExpandedNetwork, TimeExpandedNetworkRegistry

TraceScalar = Union[str, int, float, bool, None]
TraceEventKind = Literal[
    "bounds_initialized",
    "horizon_attempt",
    "max_flow_result",
    "feasibility_decision",
    "bounds_updated",
    "decomposition",
    "validation",
    "secondary_pass",
    "search_interrupted",
    "fallback",
    "final_result",
]


@dataclass(frozen=True, slots=True)
class TraceEvent:
    """One immutable, structured observation of the horizon search."""

    kind: TraceEventKind
    data: Mapping[str, TraceScalar]
    timestamp: float = field(default_factory=time.monotonic)


TraceListener = Callable[[TraceEvent], None]


@dataclass(frozen=True, slots=True)
class RoutingResult:
    """A verified schedule plus honest information about the search."""

    schedule: Schedule
    optimal: bool
    algorithm: str
    lower_bound: int
    elapsed_seconds: float
    attempts: int
    distance_bound: int = 0
    throughput_bound: int = 0


@dataclass(frozen=True, slots=True)
class _Attempt:
    """The completed status and result of one fixed-horizon solve."""

    feasible: bool
    schedule: Optional[Schedule]


class FlowRouter:
    """Find a minimum feasible horizon, with safe deterministic fallback."""

    def __init__(
        self,
        time_budget: Optional[float] = None,
        node_limit: Optional[int] = None,
        optimize: bool = True,
        trace: Optional[TraceListener] = None,
    ) -> None:
        """Configure finite resource budgets for exact and secondary searches.

        ``None`` selects complexity-scaled defaults. Explicit numeric budgets
        retain their exact meanings, including the CLI's constructor overrides.
        """
        if time_budget is not None and time_budget <= 0:
            raise ValueError("routing budgets must be positive")
        if node_limit is not None and node_limit <= 0:
            raise ValueError("routing budgets must be positive")
        self._time_budget = time_budget
        self._node_limit = node_limit
        self._optimize = optimize
        self._trace = trace

    def solve(self, map_data: Map) -> RoutingResult:
        """Route every drone, raising ``NoPathError`` for disconnected maps."""
        started = time.monotonic()
        validator = ScheduleValidator(map_data)
        graph = self._graph(map_data)
        path = Dijkstra().shortest_path(
            graph, map_data.start_zone, map_data.end_zone
        )
        distance = self._path_distance(path)
        serial = self._serial_schedule(map_data, graph, path, distance)
        validator.validate(serial)
        registry = TimeExpandedNetworkRegistry(map_data)
        time_budget, node_limit = self._budgets(
            map_data, registry, serial.total_turns
        )
        deadline = started + time_budget
        bounds = CapacityCutLowerBound(map_data).compute(distance)
        best = serial
        algorithm = "safe serial fallback"
        attempts = 0
        complete = True
        interruption: Optional[str] = None

        lower = bounds.value
        upper = serial.total_turns
        horizon = lower
        used_flow = False
        self._emit(
            "bounds_initialized",
            distance_bound=distance,
            throughput_bound=bounds.throughput_bound,
            lower_bound=lower,
            upper_bound=upper,
            drones=map_data.nb_drones,
            time_budget=time_budget,
            node_limit=node_limit,
        )
        while horizon < upper:
            nodes = registry.node_count(horizon)
            if nodes > node_limit:
                complete = False
                interruption = "node_limit"
                self._emit(
                    "search_interrupted",
                    reason=interruption,
                    phase="exponential",
                    horizon=horizon,
                    node_count=nodes,
                    node_limit=node_limit,
                )
                break
            attempts += 1
            self._emit(
                "horizon_attempt",
                phase="exponential",
                attempt=attempts,
                horizon=horizon,
                lower_bound=lower,
                upper_bound=upper,
                node_count=nodes,
            )
            try:
                attempt = self._attempt(
                    map_data, registry, horizon, deadline, phase="exponential"
                )
            except RoutingTimeoutError:
                complete = False
                interruption = "timeout"
                self._emit(
                    "search_interrupted",
                    reason=interruption,
                    phase="exponential",
                    horizon=horizon,
                )
                break
            except (FlowDecompositionError, ScheduleValidationError) as error:
                complete = False
                interruption = type(error).__name__
                self._emit(
                    "search_interrupted",
                    reason=interruption,
                    phase="exponential",
                    horizon=horizon,
                    message=str(error),
                )
                break
            if attempt.feasible and attempt.schedule is not None:
                best = attempt.schedule
                upper = best.total_turns
                used_flow = True
                algorithm = "time-expanded Dinic"
                self._emit(
                    "bounds_updated",
                    reason="feasible",
                    lower_bound=lower,
                    upper_bound=upper,
                    best_turns=best.total_turns,
                )
                break
            if not attempt.feasible:
                lower = horizon + 1
                next_horizon = max(horizon + 1, horizon * 2)
                horizon = min(next_horizon, upper)
                self._emit(
                    "bounds_updated",
                    reason="infeasible",
                    lower_bound=lower,
                    upper_bound=upper,
                    best_turns=best.total_turns,
                )
                continue
            complete = False
            interruption = "incomplete_attempt"
            break

        while lower < upper:
            middle = (lower + upper) // 2
            if middle >= best.total_turns:
                upper = best.total_turns
                self._emit(
                    "bounds_updated",
                    reason="incumbent_makespan",
                    lower_bound=lower,
                    upper_bound=upper,
                    best_turns=best.total_turns,
                )
                continue
            nodes = registry.node_count(middle)
            if nodes > node_limit:
                complete = False
                interruption = "node_limit"
                self._emit(
                    "search_interrupted",
                    reason=interruption,
                    phase="binary",
                    horizon=middle,
                    node_count=nodes,
                    node_limit=node_limit,
                )
                break
            attempts += 1
            self._emit(
                "horizon_attempt",
                phase="binary",
                attempt=attempts,
                horizon=middle,
                lower_bound=lower,
                upper_bound=upper,
                node_count=nodes,
            )
            try:
                attempt = self._attempt(
                    map_data, registry, middle, deadline, phase="binary"
                )
            except RoutingTimeoutError:
                complete = False
                interruption = "timeout"
                self._emit(
                    "search_interrupted",
                    reason=interruption,
                    phase="binary",
                    horizon=middle,
                )
                break
            except (FlowDecompositionError, ScheduleValidationError) as error:
                complete = False
                interruption = type(error).__name__
                self._emit(
                    "search_interrupted",
                    reason=interruption,
                    phase="binary",
                    horizon=middle,
                    message=str(error),
                )
                break
            if not attempt.feasible:
                lower = middle + 1
            elif attempt.schedule is not None:
                best = attempt.schedule
                upper = best.total_turns
                used_flow = True
                algorithm = "time-expanded Dinic"
            else:
                complete = False
                interruption = "incomplete_attempt"
                break
            self._emit(
                "bounds_updated",
                reason="feasible" if attempt.feasible else "infeasible",
                lower_bound=lower,
                upper_bound=upper,
                best_turns=best.total_turns,
            )

        optimal = complete and lower == upper == best.total_turns
        if (
            self._optimize
            and (used_flow or lower == upper)
            and time.monotonic() < deadline
        ):
            secondary_size = registry.node_count(best.total_turns)
            if secondary_size <= node_limit:
                attempts += 1
                self._emit(
                    "secondary_pass",
                    status="started",
                    horizon=best.total_turns,
                    node_count=secondary_size,
                    attempt=attempts,
                )
                try:
                    secondary = self._secondary(
                        map_data, registry, best.total_turns, deadline
                    )
                    if secondary.total_turns < best.total_turns and optimal:
                        raise FlowDecompositionError(
                            "secondary pass contradicted the proven horizon"
                        )
                    best = secondary
                    algorithm = "time-expanded Dinic + min-cost flow"
                    self._emit(
                        "secondary_pass",
                        status="completed",
                        horizon=best.total_turns,
                        turns=best.total_turns,
                    )
                except (
                    RoutingTimeoutError,
                    FlowDecompositionError,
                    ScheduleValidationError,
                ) as error:
                    self._emit(
                        "secondary_pass",
                        status="interrupted",
                        reason=type(error).__name__,
                        message=str(error),
                    )
            else:
                self._emit(
                    "secondary_pass",
                    status="skipped",
                    reason="node_limit",
                    horizon=best.total_turns,
                    node_count=secondary_size,
                    node_limit=node_limit,
                )
        elif self._optimize and (used_flow or lower == upper):
            self._emit("secondary_pass", status="skipped", reason="timeout")

        if not optimal:
            self._emit(
                "fallback",
                strategy="selected",
                status="completed",
                algorithm=algorithm,
                turns=best.total_turns,
                optimal=False,
                reason=interruption or "incomplete_search",
            )

        validator.validate(best)
        self._emit(
            "validation",
            stage="final",
            valid=True,
            turns=best.total_turns,
            moves=best.total_moves,
        )
        result = RoutingResult(
            schedule=best,
            optimal=optimal,
            algorithm=algorithm,
            lower_bound=bounds.value,
            elapsed_seconds=time.monotonic() - started,
            attempts=attempts,
            distance_bound=distance,
            throughput_bound=bounds.throughput_bound,
        )
        self._emit(
            "final_result",
            turns=result.schedule.total_turns,
            moves=result.schedule.total_moves,
            optimal=result.optimal,
            algorithm=result.algorithm,
            lower_bound=result.lower_bound,
            distance_bound=result.distance_bound,
            throughput_bound=result.throughput_bound,
            attempts=result.attempts,
            elapsed_seconds=result.elapsed_seconds,
        )
        return result

    def _budgets(
        self,
        map_data: Map,
        registry: TimeExpandedNetworkRegistry,
        upper_bound: int,
    ) -> Tuple[float, int]:
        """Scale only omitted budgets; explicit constructor values are exact."""
        complexity = (
            max(1, len(map_data.zones) + len(map_data.connections))
            * max(1, upper_bound)
            * max(1, map_data.nb_drones)
        )
        default_time = min(120.0, 30.0 + complexity / 250_000.0)
        default_nodes = max(
            250_000,
            min(4_000_000, registry.node_count(upper_bound)),
        )
        time_budget = (
            default_time if self._time_budget is None else self._time_budget
        )
        node_limit = default_nodes if self._node_limit is None else self._node_limit
        return time_budget, node_limit

    def _attempt(
        self,
        map_data: Map,
        registry: TimeExpandedNetworkRegistry,
        horizon: int,
        deadline: float,
        phase: str,
    ) -> _Attempt:
        """Run primary Dinic and validate every flow-derived decomposition."""
        expanded = registry.build(horizon)
        flow = expanded.network.max_flow(
            expanded.source,
            expanded.sink,
            limit=map_data.nb_drones,
            deadline=deadline,
        )
        self._emit(
            "max_flow_result",
            search_pass="primary",
            phase=phase,
            horizon=horizon,
            flow=flow,
            required_flow=map_data.nb_drones,
        )
        if flow < map_data.nb_drones:
            self._emit(
                "feasibility_decision",
                horizon=horizon,
                feasible=False,
                flow=flow,
            )
            return _Attempt(feasible=False, schedule=None)
        schedule = self._decompose_and_validate(
            map_data, expanded, flow, search_pass="primary"
        )
        self._emit(
            "feasibility_decision",
            horizon=horizon,
            feasible=True,
            flow=flow,
            turns=schedule.total_turns,
        )
        return _Attempt(feasible=True, schedule=schedule)

    def _secondary(
        self,
        map_data: Map,
        registry: TimeExpandedNetworkRegistry,
        horizon: int,
        deadline: float,
    ) -> Schedule:
        """Optimize duration, equal-duration priority use, and delivery times."""
        expanded = registry.build(horizon)
        result = MinCostMaxFlow(expanded.network).solve(
            expanded.source,
            expanded.sink,
            map_data.nb_drones,
            deadline=deadline,
        )
        self._emit(
            "max_flow_result",
            search_pass="secondary",
            horizon=horizon,
            flow=result.flow,
            required_flow=map_data.nb_drones,
            cost=result.cost,
        )
        if result.flow < map_data.nb_drones:
            raise FlowDecompositionError(
                "secondary network could not reproduce feasible flow"
            )
        return self._decompose_and_validate(
            map_data, expanded, result.flow, search_pass="secondary"
        )

    def _decompose_and_validate(
        self,
        map_data: Map,
        expanded: TimeExpandedNetwork,
        flow: int,
        search_pass: str,
    ) -> Schedule:
        self._emit(
            "decomposition",
            status="started",
            search_pass=search_pass,
            horizon=expanded.horizon,
            flow=flow,
        )
        try:
            schedule = expanded.decompose(flow)
        except FlowDecompositionError as error:
            self._emit(
                "decomposition",
                status="failed",
                search_pass=search_pass,
                horizon=expanded.horizon,
                message=str(error),
            )
            raise
        self._emit(
            "decomposition",
            status="completed",
            search_pass=search_pass,
            horizon=expanded.horizon,
            turns=schedule.total_turns,
            moves=schedule.total_moves,
        )
        try:
            ScheduleValidator(map_data).validate(schedule)
        except ScheduleValidationError as error:
            self._emit(
                "validation",
                stage=search_pass,
                valid=False,
                horizon=expanded.horizon,
                message=str(error),
            )
            raise
        self._emit(
            "validation",
            stage=search_pass,
            valid=True,
            horizon=expanded.horizon,
            turns=schedule.total_turns,
            moves=schedule.total_moves,
        )
        return schedule

    def _emit(self, kind: TraceEventKind, **data: TraceScalar) -> None:
        if self._trace is not None:
            self._trace(TraceEvent(kind, MappingProxyType(dict(data))))

    @staticmethod
    def _graph(map_data: Map) -> Graph:
        """Build the small static graph used for bounds and safe fallback."""
        graph = Graph()
        for zone in map_data.zones:
            graph.add_zone(zone)
        for connection in map_data.connections:
            graph.add_connection(connection)
        return graph

    @staticmethod
    def _path_distance(path: List[Zone]) -> int:
        """Sum destination-based costs along a nonempty static path."""
        distance = 0
        for zone in path[1:]:
            cost = zone.zone_type.cost
            if cost is None:
                raise ValueError("shortest path entered a blocked zone")
            distance += cost
        return distance

    @staticmethod
    def _serial_schedule(
        map_data: Map,
        graph: Graph,
        path: List[Zone],
        distance: int,
    ) -> Schedule:
        """Move one drone at a time, a universally feasible reachable-map bound."""
        actions: Dict[int, Dict[int, str]] = {}
        for index in range(map_data.nb_drones):
            identifier = index + 1
            offset = index * distance
            elapsed = 0
            drone_actions: Dict[int, str] = {}
            for source, target in zip(path, path[1:]):
                graph.connection_between(source, target)
                if target.zone_type is ZoneType.RESTRICTED:
                    drone_actions[offset + elapsed + 1] = (
                        f"{source.name}-{target.name}"
                    )
                    drone_actions[offset + elapsed + 2] = target.name
                    elapsed += 2
                else:
                    drone_actions[offset + elapsed + 1] = target.name
                    elapsed += 1
            actions[identifier] = drone_actions
        return Schedule.from_actions(actions, horizon=map_data.nb_drones * distance)
