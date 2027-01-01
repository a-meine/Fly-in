"""Globally coordinated minimum-horizon routing using time-expanded flow."""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Dict, List, Optional

from ..model import Graph, Map, Zone, ZoneType
from ..simulation.schedule import Schedule
from ..simulation.validator import ScheduleValidationError, ScheduleValidator
from .bounds import CapacityCutLowerBound
from .dijkstra import Dijkstra
from .dinic import MinCostMaxFlow
from .errors import FlowDecompositionError, RoutingTimeoutError
from .time_expanded import TimeExpandedNetwork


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

    DEFAULT_TIME_BUDGET = 30.0
    DEFAULT_NODE_LIMIT = 250_000

    def __init__(
        self,
        time_budget: Optional[float] = None,
        node_limit: Optional[int] = None,
        optimize: bool = True,
    ) -> None:
        """Configure finite resource budgets for exact and secondary searches."""
        if time_budget is not None and time_budget <= 0:
            raise ValueError("time budget must be positive")
        if node_limit is not None and node_limit <= 0:
            raise ValueError("node limit must be positive")
        self._time_budget = time_budget
        self._node_limit = node_limit
        self._optimize = optimize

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
        time_budget = (
            self._time_budget
            if self._time_budget is not None
            else self.DEFAULT_TIME_BUDGET
        )
        node_limit = (
            self._node_limit
            if self._node_limit is not None
            else self.DEFAULT_NODE_LIMIT
        )
        deadline = started + time_budget
        bounds = CapacityCutLowerBound(map_data).compute(distance)
        best = serial
        algorithm = "safe serial fallback"
        attempts = 0
        complete = True

        lower = bounds.value
        upper = serial.total_turns
        horizon = lower
        used_flow = False
        while horizon < upper:
            nodes = TimeExpandedNetwork.node_count(map_data, horizon)
            if nodes > node_limit:
                complete = False
                break
            attempts += 1
            try:
                attempt = self._attempt(
                    map_data, horizon, deadline, phase="exponential"
                )
            except RoutingTimeoutError:
                complete = False
                break
            except (FlowDecompositionError, ScheduleValidationError):
                complete = False
                break
            if attempt.feasible and attempt.schedule is not None:
                best = attempt.schedule
                upper = best.total_turns
                used_flow = True
                algorithm = "time-expanded Dinic"
                break
            if not attempt.feasible:
                lower = horizon + 1
                next_horizon = max(horizon + 1, horizon * 2)
                horizon = min(next_horizon, upper)
                continue
            complete = False
            break

        while lower < upper:
            middle = (lower + upper) // 2
            if middle >= best.total_turns:
                upper = best.total_turns
                continue
            nodes = TimeExpandedNetwork.node_count(map_data, middle)
            if nodes > node_limit:
                complete = False
                break
            attempts += 1
            try:
                attempt = self._attempt(
                    map_data, middle, deadline, phase="binary"
                )
            except RoutingTimeoutError:
                complete = False
                break
            except (FlowDecompositionError, ScheduleValidationError):
                complete = False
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
                break

        optimal = complete and lower == upper == best.total_turns
        if (
            self._optimize
            and (used_flow or lower == upper)
            and time.monotonic() < deadline
        ):
            secondary_size = TimeExpandedNetwork.node_count(map_data, best.total_turns)
            if secondary_size <= node_limit:
                attempts += 1
                try:
                    secondary = self._secondary(
                        map_data, best.total_turns, deadline
                    )
                    if secondary.total_turns < best.total_turns and optimal:
                        raise FlowDecompositionError(
                            "secondary pass contradicted the proven horizon"
                        )
                    best = secondary
                    algorithm = "time-expanded Dinic + min-cost flow"
                except (
                    RoutingTimeoutError,
                    FlowDecompositionError,
                    ScheduleValidationError,
                ):
                    pass
        validator.validate(best)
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
        return result

    def _attempt(
        self,
        map_data: Map,
        horizon: int,
        deadline: float,
        phase: str,
    ) -> _Attempt:
        """Run primary Dinic and validate every flow-derived decomposition."""
        expanded = TimeExpandedNetwork(map_data, horizon)
        flow = expanded.network.max_flow(
            expanded.source,
            expanded.sink,
            limit=map_data.nb_drones,
            deadline=deadline,
        )
        if flow < map_data.nb_drones:
            return _Attempt(feasible=False, schedule=None)
        schedule = self._decompose_and_validate(
            map_data, expanded, flow, search_pass="primary"
        )
        return _Attempt(feasible=True, schedule=schedule)

    def _secondary(
        self,
        map_data: Map,
        horizon: int,
        deadline: float,
    ) -> Schedule:
        """Optimize duration, equal-duration priority use, and delivery times."""
        expanded = TimeExpandedNetwork(map_data, horizon)
        result = MinCostMaxFlow(expanded.network).solve(
            expanded.source,
            expanded.sink,
            map_data.nb_drones,
            deadline=deadline,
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
        """Decompose flow into a schedule and independently validate it.

        Args:
            map_data: Map used to validate the schedule.
            expanded: Network containing the solved flow.
            flow: Number of delivered drone units to decompose.
            search_pass: Label identifying the primary or secondary solve.

        Returns:
            A validated schedule produced by the expanded network.

        Raises:
            FlowDecompositionError: If the flow cannot be decomposed legally.
            ScheduleValidationError: If the resulting schedule violates map rules.
        """
        try:
            schedule = expanded.decompose(flow)
        except FlowDecompositionError:
            raise
        try:
            ScheduleValidator(map_data).validate(schedule)
        except ScheduleValidationError:
            raise
        return schedule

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
