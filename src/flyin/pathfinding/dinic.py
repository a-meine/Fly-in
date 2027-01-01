"""Hand-written integral Dinic and min-cost residual-flow solvers."""

from __future__ import annotations

import heapq
import time
from collections import deque
from dataclasses import dataclass
from typing import (
    Deque,
    Iterator,
    List,
    Optional,
    Sequence,
    Tuple,
    Union,
    overload,
)

from .errors import RoutingTimeoutError


@dataclass(slots=True, eq=False)
class FlowEdge:
    """A residual edge with remaining capacity, original capacity, and cost."""

    to: int
    reverse_index: int
    capacity: int
    cost: int = 0
    original_capacity: int = 0

    @property
    def flow(self) -> int:
        """Return nonnegative flow on an original (non-reverse) edge."""
        return self.original_capacity - self.capacity


class _ResidualArcs(Sequence[FlowEdge]):
    """A small sequence with optional exact backing-storage reservation."""

    __slots__ = ("_storage", "_size")

    def __init__(self, reserved: int = 0) -> None:
        """Reserve arc storage and reject negative reservation sizes.

        Args:
            reserved: Number of residual arc slots to preallocate.
        """
        if reserved < 0:
            raise ValueError("reserved arc counts cannot be negative")
        self._storage: List[Optional[FlowEdge]] = [None] * reserved
        self._size = 0

    def __len__(self) -> int:
        """Return the number of residual arcs currently stored."""
        return self._size

    @property
    def reserved(self) -> int:
        """Return backing slots, exposed for allocation diagnostics."""
        return len(self._storage)

    @overload
    def __getitem__(self, index: int) -> FlowEdge:
        """Return one residual arc by integer index."""
        ...

    @overload
    def __getitem__(self, index: slice) -> List[FlowEdge]:
        """Return a list of residual arcs selected by a slice."""
        ...

    def __getitem__(
        self, index: Union[int, slice]
    ) -> Union[FlowEdge, List[FlowEdge]]:
        """Return one arc by index or a list for a slice.

        Args:
            index: Arc index or slice to retrieve.

        Returns:
            The selected arc or list of arcs.

        Raises:
            IndexError: If the index is outside the stored arc range.
        """
        if isinstance(index, slice):
            return list(self)[index]
        if index < 0:
            index += self._size
        if index < 0 or index >= self._size:
            raise IndexError("residual arc index out of range")
        edge = self._storage[index]
        if edge is None:  # pragma: no cover - guarded by the logical size
            raise RuntimeError("unset residual arc storage")
        return edge

    def __iter__(self) -> Iterator[FlowEdge]:
        """Yield residual arcs in insertion order."""
        for index in range(self._size):
            edge = self._storage[index]
            if edge is None:  # pragma: no cover - guarded by the logical size
                raise RuntimeError("unset residual arc storage")
            yield edge

    def append(self, edge: FlowEdge) -> None:
        """Append without reallocating while the reservation has spare slots."""
        if self._size == len(self._storage):
            self._storage.append(edge)
        else:
            self._storage[self._size] = edge
        self._size += 1


class Dinic:
    """Dinic's level-graph algorithm for integer-capacity networks."""

    def __init__(
        self,
        node_count: int,
        adjacency_sizes: Optional[Sequence[int]] = None,
    ) -> None:
        """Create fixed-size adjacency, optionally reserving every arc slot."""
        if node_count <= 0:
            raise ValueError("node_count must be positive")
        if adjacency_sizes is not None and len(adjacency_sizes) != node_count:
            raise ValueError("adjacency sizes must match the node count")
        sizes = (
            [0] * node_count if adjacency_sizes is None else adjacency_sizes
        )
        self.graph: List[_ResidualArcs] = [
            _ResidualArcs(size) for size in sizes
        ]
        self._levels: List[int] = [-1] * node_count

    @property
    def node_count(self) -> int:
        """Return the number of residual-graph vertices."""
        return len(self.graph)

    def add_edge(
        self, source: int, target: int, capacity: int, cost: int = 0
    ) -> FlowEdge:
        """Add one forward edge and its zero-capacity reverse residual edge."""
        if capacity < 0:
            raise ValueError("edge capacities cannot be negative")
        forward = FlowEdge(
            to=target,
            reverse_index=len(self.graph[target]),
            capacity=capacity,
            cost=cost,
            original_capacity=capacity,
        )
        reverse = FlowEdge(
            to=source,
            reverse_index=len(self.graph[source]),
            capacity=0,
            cost=-cost,
            original_capacity=0,
        )
        self.graph[source].append(forward)
        self.graph[target].append(reverse)
        return forward

    def max_flow(
        self,
        source: int,
        sink: int,
        limit: Optional[int] = None,
        deadline: Optional[float] = None,
    ) -> int:
        """Return maximum flow, stopping early at *limit* when supplied."""
        if source == sink:
            raise ValueError("max-flow source and sink must differ")
        total = 0
        target_flow = limit if limit is not None else 2**63 - 1
        while total < target_flow:
            self._check_timeout(deadline)
            if not self._build_levels(source, sink, deadline):
                break
            next_edge = [0] * self.node_count
            while total < target_flow:
                pushed = self._send_flow(
                    source,
                    sink,
                    target_flow - total,
                    next_edge,
                    deadline,
                )
                if pushed == 0:
                    break
                total += pushed
        return total

    def _build_levels(
        self, source: int, sink: int, deadline: Optional[float]
    ) -> bool:
        """Breadth-first construction of the current residual level graph."""
        self._levels = [-1] * self.node_count
        self._levels[source] = 0
        queue: Deque[int] = deque([source])
        while queue:
            node = queue.popleft()
            for edge in self.graph[node]:
                if edge.capacity > 0 and self._levels[edge.to] < 0:
                    self._levels[edge.to] = self._levels[node] + 1
                    queue.append(edge.to)
            self._check_timeout(deadline)
        return self._levels[sink] >= 0

    def _send_flow(
        self,
        source: int,
        sink: int,
        amount: int,
        next_edge: List[int],
        deadline: Optional[float],
    ) -> int:
        """Iterative level-graph DFS with the standard current-arc rule."""
        node = source
        path: List[Tuple[int, int]] = []
        while True:
            self._check_timeout(deadline)
            if node == sink:
                pushed = amount
                for previous, index in path:
                    pushed = min(pushed, self.graph[previous][index].capacity)
                for previous, index in path:
                    edge = self.graph[previous][index]
                    edge.capacity -= pushed
                    self.graph[edge.to][edge.reverse_index].capacity += pushed
                return pushed

            while next_edge[node] < len(self.graph[node]):
                edge = self.graph[node][next_edge[node]]
                if (
                    edge.capacity > 0
                    and self._levels[edge.to] == self._levels[node] + 1
                ):
                    break
                next_edge[node] += 1
            if next_edge[node] < len(self.graph[node]):
                index = next_edge[node]
                path.append((node, index))
                node = self.graph[node][index].to
                continue
            if node == source:
                return 0
            previous, _ = path.pop()
            next_edge[previous] += 1
            node = previous

    @staticmethod
    def _check_timeout(deadline: Optional[float]) -> None:
        """Abort a search cooperatively without corrupting output schedules."""
        if deadline is not None and time.monotonic() >= deadline:
            raise RoutingTimeoutError("max-flow search exceeded its time budget")


@dataclass(frozen=True, slots=True)
class MinCostResult:
    """Flow and lexicographically encoded cost from the secondary pass."""

    flow: int
    cost: int


class MinCostMaxFlow:
    """Optimize integral flow using potentials and heap shortest paths."""

    def __init__(self, network: Dinic) -> None:
        """Use a fresh residual network with nonnegative original arc costs."""
        self._network = network

    def solve(
        self,
        source: int,
        sink: int,
        required_flow: int,
        deadline: Optional[float] = None,
    ) -> MinCostResult:
        """Send exactly the requested flow at minimum cost when feasible."""
        if required_flow < 0:
            raise ValueError("required_flow cannot be negative")
        count = self._network.node_count
        potentials = [0] * count
        flow = 0
        cost = 0
        infinity = 10**100
        while flow < required_flow:
            Dinic._check_timeout(deadline)
            distances = [infinity] * count
            parent: List[Optional[Tuple[int, int]]] = [None] * count
            distances[source] = 0
            heap: List[Tuple[int, int]] = [(0, source)]
            while heap:
                distance, node = heapq.heappop(heap)
                if distance != distances[node]:
                    continue
                for index, edge in enumerate(self._network.graph[node]):
                    if edge.capacity <= 0:
                        continue
                    reduced = edge.cost + potentials[node] - potentials[edge.to]
                    candidate = distance + reduced
                    if candidate < distances[edge.to]:
                        distances[edge.to] = candidate
                        parent[edge.to] = (node, index)
                        heapq.heappush(heap, (candidate, edge.to))
                Dinic._check_timeout(deadline)
            if parent[sink] is None:
                break
            for node, distance in enumerate(distances):
                if distance < infinity:
                    potentials[node] += distance
            amount = required_flow - flow
            node = sink
            while node != source:
                step = parent[node]
                if step is None:
                    raise RuntimeError("broken shortest-path parent chain")
                previous, index = step
                amount = min(
                    amount, self._network.graph[previous][index].capacity
                )
                node = previous
            node = sink
            while node != source:
                step = parent[node]
                if step is None:
                    raise RuntimeError("broken shortest-path parent chain")
                previous, index = step
                edge = self._network.graph[previous][index]
                edge.capacity -= amount
                reverse = self._network.graph[node][edge.reverse_index]
                reverse.capacity += amount
                cost += amount * edge.cost
                node = previous
            flow += amount
        return MinCostResult(flow=flow, cost=cost)
