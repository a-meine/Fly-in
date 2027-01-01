"""Exact zone-time and shared-link gadgets for coordinated integral routing."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
from typing import Dict, List, Optional, Tuple, Union

from ..model import Connection, Map, Zone, ZoneType
from ..simulation.schedule import Schedule
from .dinic import Dinic, FlowEdge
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


# Integer costs are already complete (delivery arcs). A tuple encodes a
# movement's duration and non-priority penalty for horizon-scaled cost weights.
_ArcCost = Union[int, Tuple[int, int]]


@dataclass(frozen=True, slots=True)
class _Arc:
    """An immutable original arc template for a fixed-horizon network."""

    source: int
    target: int
    capacity: int
    cost: _ArcCost = 0


@dataclass(frozen=True, slots=True)
class _PendingTransit:
    """A restricted departure whose arrival layer is not allocated yet."""

    link_out: int
    connection: Connection
    destination: Zone
    departure_turn: int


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
        self.horizon = 0
        self.source = 0
        self.sink = 1
        self.states: Dict[int, NodeState] = {}
        self.zone_in: Dict[Tuple[str, int], int] = {}
        self.zone_out: Dict[Tuple[str, int], int] = {}
        self._next_node = 2
        self._layer_node_counts: List[int] = [0]
        self._arc_layers: List[List[_Arc]] = [[]]
        self._pending_transits: List[_PendingTransit] = []
        self._restricted_directions = self._count_restricted_directions()
        self._build_initial_layer()
        self.expand(horizon)
        self._initialize_snapshot(horizon)

    def _count_restricted_directions(self) -> int:
        """Count directed connections entering restricted destinations.

        The end zone is excluded because it terminates delivery rather than
        requiring a separate transit state.

        Returns:
            Number of restricted source-to-destination directions.
        """
        restricted_directions = 0
        for connection in self.map_data.connections:
            directions = (
                (connection.zone_a, connection.zone_b),
                (connection.zone_b, connection.zone_a),
            )
            restricted_directions += sum(
                int(
                    source.name != self.map_data.end_zone.name
                    and destination.zone_type is ZoneType.RESTRICTED
                )
                for source, destination in directions
            )
        return restricted_directions

    def _expected_node_count(self, horizon: int) -> int:
        """Return the exact compact snapshot size for *horizon*."""
        if horizon <= 0:
            raise ValueError("horizon must be positive")
        return (
            2
            + 2 * len(self.map_data.zones) * (horizon + 1)
            + 2 * len(self.map_data.connections) * horizon
            + self._restricted_directions * max(0, horizon - 1)
        )

    def _new_node(self, state: Optional[NodeState] = None) -> int:
        """Allocate a residual node and record optional metadata.

        Args:
            state: Optional zone or transit metadata for the node.

        Returns:
            The next available integer node identifier.
        """
        node = self._next_node
        self._next_node += 1
        self._layer_node_counts[-1] += 1
        if state is not None:
            self.states[node] = state
        return node

    def _add_edge(
        self,
        source: int,
        target: int,
        capacity: int,
        cost: _ArcCost = 0,
    ) -> None:
        """Append an immutable arc template with capacity and cost.

        Args:
            source: Source node identifier.
            target: Target node identifier.
            capacity: Number of drones allowed to traverse the arc.
            cost: Duration and priority-penalty encoding for the arc.
        """
        self._arc_layers[-1].append(_Arc(source, target, capacity, cost))

    def _build_initial_layer(self) -> None:
        """Create turn-zero zone states and connect the source to start."""
        for zone in self.map_data.zones:
            self._add_zone_layer(zone, 0)
        self._add_edge(
            self.source,
            self.zone_in[(self.map_data.start_zone.name, 0)],
            self.map_data.nb_drones,
        )

    def _add_zone_layer(self, zone: Zone, turn: int) -> None:
        """Create a zone's in/out states and occupancy arc for a turn.

        Args:
            zone: Zone to duplicate at this time step.
            turn: Turn index for the new zone-time states.
        """
        incoming = self._new_node(
            NodeState(NodeKind.ZONE_IN, turn, zone=zone)
        )
        outgoing = self._new_node(
            NodeState(NodeKind.ZONE_OUT, turn, zone=zone)
        )
        self.zone_in[(zone.name, turn)] = incoming
        self.zone_out[(zone.name, turn)] = outgoing
        capacity = self.map_data.capacity_of(zone)
        self._add_edge(
            incoming,
            outgoing,
            self.map_data.nb_drones
            if capacity is None
            else min(capacity, self.map_data.nb_drones),
        )

    def expand(self, horizon: int) -> None:
        """Incrementally register every layer through *horizon*."""
        if horizon <= 0:
            raise ValueError("horizon must be positive")
        while self.horizon < horizon:
            turn = self.horizon + 1
            self.horizon = turn
            self._layer_node_counts.append(0)
            self._arc_layers.append([])
            previous_transits = self._pending_transits
            self._pending_transits = []

            for zone in self.map_data.zones:
                self._add_zone_layer(zone, turn)
            for zone in self.map_data.zones:
                if zone.name == self.map_data.end_zone.name:
                    continue
                self._add_edge(
                    self.zone_out[(zone.name, turn - 1)],
                    self.zone_in[(zone.name, turn)],
                    self.map_data.nb_drones,
                )
            self._add_edge(
                self.zone_in[(self.map_data.end_zone.name, turn)],
                self.sink,
                self.map_data.nb_drones,
                cost=turn,
            )
            for connection in self.map_data.connections:
                self._add_connection_turn(connection, turn)
            for pending in previous_transits:
                self._complete_transit(pending)

    def _add_connection_turn(self, connection: Connection, turn: int) -> None:
        """Register a shared link; restricted arrivals finish one layer later."""
        link_in = self._new_node()
        link_out = self._new_node()
        self._add_edge(link_in, link_out, connection.max_link_capacity)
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
            self._add_edge(source_node, link_in, self.map_data.nb_drones)
            if destination.zone_type is ZoneType.RESTRICTED:
                self._pending_transits.append(
                    _PendingTransit(
                        link_out=link_out,
                        connection=connection,
                        destination=destination,
                        departure_turn=turn,
                    )
                )
            else:
                self._add_edge(
                    link_out,
                    self.zone_in[(destination.name, turn)],
                    self.map_data.nb_drones,
                    cost=(1, int(destination.zone_type is not ZoneType.PRIORITY)),
                )

    def _complete_transit(self, pending: _PendingTransit) -> None:
        """Add a no-wait restricted transit node and forced arrival arc.

        Args:
            pending: Restricted departure awaiting its next-turn arrival.
        """
        arrival_turn = pending.departure_turn + 1
        transit = self._new_node(
            NodeState(
                NodeKind.TRANSIT,
                pending.departure_turn,
                connection=pending.connection,
                destination=pending.destination,
            )
        )
        self._add_edge(
            pending.link_out,
            transit,
            self.map_data.nb_drones,
            cost=(
                2,
                int(pending.destination.zone_type is not ZoneType.PRIORITY),
            ),
        )
        self._add_edge(
            transit,
            self.zone_in[(pending.destination.name, arrival_turn)],
            self.map_data.nb_drones,
        )

    def arcs_through(self, horizon: int) -> List[_Arc]:
        """Return original arc templates, never mutable residual edges."""
        return [
            arc
            for layer in self._arc_layers[: horizon + 1]
            for arc in layer
        ]

    def snapshot_node_count(self, horizon: int) -> int:
        """Count the contiguous source/sink and layer-prefix vertices."""
        return 2 + sum(self._layer_node_counts[: horizon + 1])

    def _initialize_snapshot(self, horizon: int) -> None:
        """Materialize independent residual edges with exact arc reservations."""
        self.horizon = horizon
        node_count = self.snapshot_node_count(horizon)
        if node_count != self._expected_node_count(horizon):
            raise RuntimeError("time-expanded node pre-count was inconsistent")

        self.states = {
            node: state
            for node, state in self.states.items()
            if node < node_count
        }
        self.zone_in = {
            key: node
            for key, node in self.zone_in.items()
            if key[1] <= horizon
        }
        self.zone_out = {
            key: node
            for key, node in self.zone_out.items()
            if key[1] <= horizon
        }
        self._connections: Dict[Tuple[str, str], Connection] = {}
        for connection in self.map_data.connections:
            first = connection.zone_a.name
            second = connection.zone_b.name
            self._connections[(first, second)] = connection
            self._connections[(second, first)] = connection

        arcs = self.arcs_through(horizon)
        adjacency_sizes = [0] * node_count
        for arc in arcs:
            if arc.source >= node_count or arc.target >= node_count:
                raise RuntimeError("time-expanded arc references a future layer")
            # Every original arc creates one forward and one reverse list entry.
            adjacency_sizes[arc.source] += 1
            adjacency_sizes[arc.target] += 1
        self.network = Dinic(node_count, adjacency_sizes=adjacency_sizes)

        self._maximum_sum = self.map_data.nb_drones * horizon
        self._priority_weight = self._maximum_sum + 1
        self._duration_weight = (
            self._maximum_sum * self._priority_weight
            + self._maximum_sum
            + 1
        )
        for arc in arcs:
            cost = self._materialized_cost(arc.cost)
            self.network.add_edge(
                arc.source, arc.target, arc.capacity, cost=cost
            )

    def _materialized_cost(self, encoded: _ArcCost) -> int:
        """Convert an arc's duration and priority penalty into an integer cost.

        Args:
            encoded: Duration or a duration and non-priority penalty pair.

        Returns:
            The lexicographically weighted movement cost.
        """
        if isinstance(encoded, int):
            return encoded
        duration, penalty = encoded
        return duration * self._duration_weight + penalty * self._priority_weight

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

    def decompose(self, required_flow: int) -> Schedule:
        """Extract integral source/sink paths and assign deterministic drone IDs."""
        flow_adjacency: Dict[int, List[FlowEdge]] = {
            node: [
                edge
                for edge in self.network.graph[node]
                if edge.original_capacity > 0
            ]
            for node in range(self.network.node_count)
        }
        cursors = [0] * self.network.node_count
        paths: List[List[Tuple[int, str]]] = []
        for _ in range(required_flow):
            node_path = self._extract_one_path(flow_adjacency, cursors)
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

    def _extract_one_path(
        self,
        flow_adjacency: Dict[int, List[FlowEdge]],
        cursors: List[int],
    ) -> List[int]:
        """Consume one unit using monotone per-node positive-flow cursors."""
        node = self.source
        path = [node]
        for _ in range(self.network.node_count + 1):
            if node == self.sink:
                return path
            edges = flow_adjacency[node]
            index = cursors[node]
            while index < len(edges) and edges[index].flow <= 0:
                index += 1
            cursors[node] = index
            if index == len(edges):
                raise FlowDecompositionError(
                    "positive flow ended before reaching the delivery sink"
                )
            selected = edges[index]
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
        """Find a declared connection through the preindexed direction map."""
        return self._connections.get((source.name, target.name))
