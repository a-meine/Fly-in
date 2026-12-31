"""Deterministic weighted shortest paths using Dijkstra's algorithm."""

from __future__ import annotations

import heapq
from typing import Dict, List, Optional, Set, Tuple

from ..model.enums import ZoneType
from ..model.graph import Graph
from ..model.zone import Zone
from .errors import NoPathError


class Dijkstra:
    """Compute destination-cost paths without external graph libraries."""

    def shortest_path(
        self, graph: Graph, start: Zone, target: Zone
    ) -> List[Zone]:
        """Return the cheapest path, preferring priority zones on cost ties."""
        distances: Dict[str, Tuple[int, int]] = {start.name: (0, 0)}
        previous: Dict[str, Optional[str]] = {start.name: None}
        visited: Set[str] = set()
        heap: List[Tuple[int, int, str]] = [(0, 0, start.name)]

        while heap:
            distance, non_priority, current = heapq.heappop(heap)
            if (
                current in visited
                or (distance, non_priority) != distances[current]
            ):
                continue
            visited.add(current)
            if current == target.name:
                return self._reconstruct(start.name, current, previous, graph)
            for neighbor in graph.neighbors(graph.get_zone(current)):
                if neighbor.name in visited:
                    continue
                cost = graph.edge_cost(graph.get_zone(current), neighbor)
                if cost is None:
                    continue
                candidate_distance = distance + cost
                candidate_non_priority = non_priority + int(
                    neighbor.zone_type is not ZoneType.PRIORITY
                )
                candidate = (candidate_distance, candidate_non_priority)
                infinity = (2**63 - 1, 2**63 - 1)
                if candidate < distances.get(neighbor.name, infinity):
                    distances[neighbor.name] = candidate
                    previous[neighbor.name] = current
                    heapq.heappush(
                        heap,
                        (candidate_distance, candidate_non_priority, neighbor.name),
                    )
        raise NoPathError(start.name, target.name)

    @staticmethod
    def _reconstruct(
        start: str, end: str, previous: Dict[str, Optional[str]], graph: Graph
    ) -> List[Zone]:
        """Rebuild the zone path list from the predecessor map."""
        path: List[Zone] = []
        current: Optional[str] = end
        while current is not None:
            path.append(graph.get_zone(current))
            current = previous[current]
        path.reverse()
        if not path or path[0].name != start:
            raise NoPathError(start, end)
        return path
