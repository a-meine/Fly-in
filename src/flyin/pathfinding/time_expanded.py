"""Exact zone-time and shared-link gadgets for coordinated integral routing."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
from typing import Dict, List, Optional, Tuple

from ..model import Connection, Map, Zone, ZoneType
from ..simulation.schedule import Schedule
from .dinic import Dinic
from .errors import FlowDecompositionError


class NodeKind(Enum):
    """Residual-node roles needed by deterministic path decomposition."""

    ZONE_IN = auto()
    ZONE_OUT = auto()
    TRANSIT = auto()


@dataclass(frozen=True, slots=True)
class NodeState:
    """Semantic metadata attached to a time-expanded residual node."""

    kind: NodeKind
    time: int
    zone: Optional[Zone] = None
    connection: Optional[Connection] = None
    destination: Optional[Zone] = None


class TimeExpandedNetwork:
    """A fixed-horizon single-commodity flow model of all drone movements.

    Zone ``in -> out`` edges enforce post-turn occupancy. Each connection and
    turn has one shared bottleneck for both directions. Restricted crossings
    leave that bottleneck after their start turn, enter an explicit transit
    node, and have exactly one forced arrival arc on the following turn.
    """

    def __init__(self, map_data: Map, horizon: int) -> None:
        """Build all states and arcs for turns ``1 .. horizon``."""
        if horizon <= 0:
            raise ValueError("horizon must be positive")
        self.map_data = map_data
        self.horizon = horizon
        self.source = 0
        self.sink = self.node_count(map_data, horizon) - 1
        self.network = Dinic(self.sink + 1)
        self.states: Dict[int, NodeState] = {}
        self.zone_in: Dict[Tuple[str, int], int] = {}
        self.zone_out: Dict[Tuple[str, int], int] = {}
        self._next_node = 1
        self._maximum_sum = map_data.nb_drones * horizon
        self._priority_weight = self._maximum_sum + 1
        self._duration_weight = (
            self._maximum_sum * self._priority_weight
            + self._maximum_sum
            + 1
        )
        self._build()

    @staticmethod
    def node_count(map_data: Map, horizon: int) -> int:
        """Return the exact allocated size, useful for safe search limits."""
        restricted_directions = 0
        for connection in map_data.connections:
            directions = (
                (connection.zone_a, connection.zone_b),
                (connection.zone_b, connection.zone_a),
            )
            restricted_directions += sum(
                int(
                    source.name != map_data.end_zone.name
                    and destination.zone_type is ZoneType.RESTRICTED
                )
                for source, destination in directions
            )
        return (
            2
            + 2 * len(map_data.zones) * (horizon + 1)
            + 2 * len(map_data.connections) * horizon
            + restricted_directions * max(0, horizon - 1)
        )

    def _new_node(self, state: Optional[NodeState] = None) -> int:
        """Allocate one pre-counted residual vertex and optional semantics."""
        if self._next_node > self.sink:
            raise RuntimeError("time-expanded node pre-count was too small")
        node = self._next_node
        self._next_node += 1
        if state is not None:
            self.states[node] = state
        return node

    def _build(self) -> None:
        """Construct source, zone layers, connection layers, and delivery sink."""
        drones = self.map_data.nb_drones
        for zone in self.map_data.zones:
            for turn in range(self.horizon + 1):
                incoming = self._new_node(
                    NodeState(NodeKind.ZONE_IN, turn, zone=zone)
                )
                outgoing = self._new_node(
                    NodeState(NodeKind.ZONE_OUT, turn, zone=zone)
                )
                self.zone_in[(zone.name, turn)] = incoming
                self.zone_out[(zone.name, turn)] = outgoing
                capacity = self.map_data.capacity_of(zone)
                self.network.add_edge(
                    incoming,
                    outgoing,
                    drones if capacity is None else min(capacity, drones),
                )

        # Add waits only after every zone dictionary is complete.
        for zone in self.map_data.zones:
            if zone.name == self.map_data.end_zone.name:
                continue
            for turn in range(self.horizon):
                self.network.add_edge(
                    self.zone_out[(zone.name, turn)],
                    self.zone_in[(zone.name, turn + 1)],
                    drones,
                )

        for turn in range(1, self.horizon + 1):
            for connection in self.map_data.connections:
                self._add_connection_turn(connection, turn)

        self.network.add_edge(
            self.source,
            self.zone_in[(self.map_data.start_zone.name, 0)],
            drones,
        )
        for turn in range(1, self.horizon + 1):
            self.network.add_edge(
                self.zone_in[(self.map_data.end_zone.name, turn)],
                self.sink,
                drones,
                cost=turn,
            )
        if self._next_node != self.sink:
            raise RuntimeError("time-expanded node pre-count was inconsistent")

    def _add_connection_turn(self, connection: Connection, turn: int) -> None:
        """Add one shared link bottleneck and both directed traversals."""
        link_in = self._new_node()
        link_out = self._new_node()
        self.network.add_edge(link_in, link_out, connection.max_link_capacity)
        directions = (
            (connection.zone_a, connection.zone_b),
            (connection.zone_b, connection.zone_a),
        )
        for source, destination in directions:
            if (
                source.name == self.map_data.end_zone.name
                or destination.zone_type is ZoneType.BLOCKED
            ):
                continue
            source_node = self.zone_out[(source.name, turn - 1)]
            self.network.add_edge(source_node, link_in, self.map_data.nb_drones)
            if destination.zone_type is ZoneType.RESTRICTED:
                if turn >= self.horizon:
                    continue
                transit = self._new_node(
                    NodeState(
                        NodeKind.TRANSIT,
                        turn,
                        connection=connection,
                        destination=destination,
                    )
                )
                self.network.add_edge(
                    link_out,
                    transit,
                    self.map_data.nb_drones,
                    cost=self._movement_cost(destination, 2),
                )
                self.network.add_edge(
                    transit,
                    self.zone_in[(destination.name, turn + 1)],
                    self.map_data.nb_drones,
                )
            else:
                self.network.add_edge(
                    link_out,
                    self.zone_in[(destination.name, turn)],
                    self.map_data.nb_drones,
                    cost=self._movement_cost(destination, 1),
                )

    def _movement_cost(self, destination: Zone, duration: int) -> int:
        """Encode duration, then priority preference, then delivery-time costs."""
        penalty = int(destination.zone_type is not ZoneType.PRIORITY)
        return duration * self._duration_weight + penalty * self._priority_weight

    def decompose(self, required_flow: int) -> Schedule:
        """Extract integral source/sink paths and assign deterministic drone IDs."""
        paths: List[List[Tuple[int, str]]] = []
        for _ in range(required_flow):
            node_path = self._extract_one_path()
            paths.append(self._actions_from_path(node_path))
        paths.sort(
            key=lambda actions: (
                actions[-1][0] if actions else self.horizon + 1,
                tuple(actions),
            )
        )
        actions = {
            identifier: {turn: target for turn, target in path}
            for identifier, path in enumerate(paths, start=1)
        }
        schedule = Schedule.from_actions(actions)
        if schedule.total_turns > self.horizon:
            raise FlowDecompositionError("decomposed schedule exceeds its horizon")
        return schedule

    def _extract_one_path(self) -> List[int]:
        """Consume one unit of positive original flow along the acyclic network."""
        node = self.source
        path = [node]
        for _ in range(self.network.node_count + 1):
            if node == self.sink:
                return path
            selected = None
            for edge in self.network.graph[node]:
                if edge.original_capacity > 0 and edge.flow > 0:
                    selected = edge
                    break
            if selected is None:
                raise FlowDecompositionError(
                    "positive flow ended before reaching the delivery sink"
                )
            selected.capacity += 1
            node = selected.to
            path.append(node)
        raise FlowDecompositionError("cycle encountered during flow decomposition")

    def _actions_from_path(self, path: List[int]) -> List[Tuple[int, str]]:
        """Translate zone/transit state transitions into protocol movements."""
        actions: List[Tuple[int, str]] = []
        current_zone: Optional[Zone] = None
        current_time = 0
        pending: Optional[NodeState] = None
        for node in path:
            state = self.states.get(node)
            if state is None or state.kind is NodeKind.ZONE_OUT:
                continue
            if state.kind is NodeKind.TRANSIT:
                if current_zone is None or pending is not None:
                    raise FlowDecompositionError("invalid restricted transit path")
                if state.time != current_time + 1 or state.connection is None:
                    raise FlowDecompositionError("invalid restricted departure time")
                if state.destination is None:
                    raise FlowDecompositionError("restricted state has no destination")
                if state.destination.name == current_zone.name:
                    raise FlowDecompositionError(
                        "shared-link flow produced a restricted self-crossing"
                    )
                token = f"{current_zone.name}-{state.destination.name}"
                actions.append((state.time, token))
                pending = state
                continue

            zone = state.zone
            if zone is None:
                raise FlowDecompositionError("zone state has no zone")
            if current_zone is None:
                if state.time != 0 or zone.name != self.map_data.start_zone.name:
                    raise FlowDecompositionError("flow path has an invalid origin")
                current_zone = zone
                current_time = state.time
                continue
            if pending is not None:
                if (
                    pending.destination is None
                    or zone.name != pending.destination.name
                    or state.time != pending.time + 1
                ):
                    raise FlowDecompositionError("restricted arrival was not forced")
                actions.append((state.time, zone.name))
            elif zone.name != current_zone.name:
                if state.time != current_time + 1:
                    raise FlowDecompositionError("normal movement must take one turn")
                if zone.zone_type is ZoneType.RESTRICTED:
                    raise FlowDecompositionError("restricted arrival lacks transit")
                connection = self._connection(current_zone, zone)
                if connection is None:
                    raise FlowDecompositionError("movement has no map connection")
                actions.append((state.time, zone.name))
            elif state.time <= current_time:
                raise FlowDecompositionError("zone time did not advance")
            current_zone = zone
            current_time = state.time
            pending = None

        if pending is not None or current_zone is None:
            raise FlowDecompositionError("flow path ended during restricted transit")
        if current_zone.name != self.map_data.end_zone.name:
            raise FlowDecompositionError("flow path did not reach the end zone")
        if len({turn for turn, _ in actions}) != len(actions):
            raise FlowDecompositionError("a drone received two actions in one turn")
        return actions

    def _connection(self, source: Zone, target: Zone) -> Optional[Connection]:
        """Find a declared connection during independent path translation."""
        for connection in self.map_data.connections:
            endpoints = {connection.zone_a.name, connection.zone_b.name}
            if endpoints == {source.name, target.name}:
                return connection
        return None
