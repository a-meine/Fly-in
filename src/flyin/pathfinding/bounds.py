"""Admissible static distance and fleet-throughput lower bounds."""

from __future__ import annotations

import heapq
from dataclasses import dataclass
from typing import Dict, Iterable, List, Set, Tuple

from ..model import Connection, Map, Zone, ZoneType


@dataclass(frozen=True, slots=True)
class LowerBoundReport:
    """Keep the original Dijkstra metric beside the stronger fleet bound."""

    distance_bound: int
    throughput_bound: int

    @property
    def value(self) -> int:
        """Return the admissible lower bound used by horizon search."""
        return max(self.distance_bound, self.throughput_bound)


class CapacityCutLowerBound:
    """Relax routing to necessary capacity-cut crossings in space and time.

    Every start-to-end trajectory crosses each directed cut. If a cut has total
    shared-link capacity ``C``, its Nth useful departure cannot happen before
    ``ceil(N / C) - 1`` turns after the earliest possible departure. Adding the
    shortest possible post-crossing suffix gives a safe, map-generic bound.
    """

    def __init__(self, map_data: Map) -> None:
        """Index bidirectional map connections for capacity-cut analysis.

        Args:
            map_data: The validated map to analyze.
        """
        self._map = map_data
        self._adjacency: Dict[str, List[Tuple[Zone, Connection]]] = {
            zone.name: [] for zone in map_data.zones
        }
        self._incoming: Dict[str, List[Zone]] = {
            zone.name: [] for zone in map_data.zones
        }
        for connection in map_data.connections:
            first = connection.zone_a
            second = connection.zone_b
            self._adjacency[first.name].append((second, connection))
            self._adjacency[second.name].append((first, connection))
            self._incoming[first.name].append(second)
            self._incoming[second.name].append(first)

    def compute(self, distance_bound: int) -> LowerBoundReport:
        """Return distance and throughput bounds without map-specific rules."""
        from_start = self._distances_from_start()
        to_end = self._distances_to_end()
        throughput = distance_bound
        for threshold in range(1, distance_bound + 1):
            start_side = {
                name
                for name, distance in from_start.items()
                if distance < threshold
            }
            end_side = {
                name for name, distance in to_end.items() if distance < threshold
            }
            throughput = max(
                throughput,
                self._forward_cut_bound(start_side, from_start, to_end),
                self._reverse_cut_bound(end_side, from_start, to_end),
            )
        return LowerBoundReport(
            distance_bound=distance_bound,
            throughput_bound=throughput,
        )

    def _distances_from_start(self) -> Dict[str, int]:
        """Return minimum entry-cost distances from start to each reachable zone."""
        start = self._map.start_zone.name
        distances = {start: 0}
        heap: List[Tuple[int, str]] = [(0, start)]
        visited: Set[str] = set()
        while heap:
            distance, name = heapq.heappop(heap)
            if name in visited or distance != distances[name]:
                continue
            visited.add(name)
            for target, _ in self._adjacency[name]:
                cost = target.zone_type.cost
                if cost is None:
                    continue
                candidate = distance + cost
                if candidate < distances.get(target.name, 2**63 - 1):
                    distances[target.name] = candidate
                    heapq.heappush(heap, (candidate, target.name))
        return distances

    def _distances_to_end(self) -> Dict[str, int]:
        """Return minimum entry-cost distances from every zone to the end zone."""
        end = self._map.end_zone.name
        distances = {end: 0}
        heap: List[Tuple[int, str]] = [(0, end)]
        visited: Set[str] = set()
        while heap:
            distance, name = heapq.heappop(heap)
            if name in visited or distance != distances[name]:
                continue
            visited.add(name)
            target = self._map.get_zone(name)
            if target is None:  # pragma: no cover - names come from the map
                continue
            entry_cost = target.zone_type.cost
            if entry_cost is None:  # pragma: no cover - the end is reachable
                continue
            for source in self._incoming[name]:
                candidate = distance + entry_cost
                if candidate < distances.get(source.name, 2**63 - 1):
                    distances[source.name] = candidate
                    heapq.heappush(heap, (candidate, source.name))
        return distances

    def _forward_cut_bound(
        self,
        side: Set[str],
        from_start: Dict[str, int],
        to_end: Dict[str, int],
    ) -> int:
        """Return the lower bound imposed by a start-side capacity cut.

        Args:
            side: Zones on the start side of the cut.
            from_start: Distances from start to each zone.
            to_end: Distances from each zone to the end.

        Returns:
            The cut's admissible lower bound on the makespan.
        """
        arcs = self._crossing_arcs(side, inside_sources=True)
        return self._cut_bound(arcs, from_start, to_end)

    def _reverse_cut_bound(
        self,
        side: Set[str],
        from_start: Dict[str, int],
        to_end: Dict[str, int],
    ) -> int:
        """Return the lower bound imposed by an end-side capacity cut.

        Args:
            side: Zones on the end side of the cut.
            from_start: Distances from start to each zone.
            to_end: Distances from each zone to the end.

        Returns:
            The cut's admissible lower bound on the makespan.
        """
        arcs = self._crossing_arcs(side, inside_sources=False)
        return self._cut_bound(arcs, from_start, to_end)

    def _crossing_arcs(
        self, side: Set[str], inside_sources: bool
    ) -> List[Tuple[Zone, Zone, int]]:
        """Return directed arcs crossing a zone subset, with their capacities.

        Args:
            side: Set of zone names on one side of the cut.
            inside_sources: Whether to select arcs leaving the subset; otherwise,
                select arcs entering it.

        Returns:
            Tuples of source zone, target zone, and link capacity.
        """
        arcs: List[Tuple[Zone, Zone, int]] = []
        for connection in self._map.connections:
            directions = (
                (connection.zone_a, connection.zone_b),
                (connection.zone_b, connection.zone_a),
            )
            for source, target in directions:
                source_inside = source.name in side
                target_inside = target.name in side
                if source_inside == target_inside:
                    continue
                if source_inside != inside_sources:
                    continue
                arcs.append((source, target, connection.max_link_capacity))
        return arcs

    def _cut_bound(
        self,
        arcs: Iterable[Tuple[Zone, Zone, int]],
        from_start: Dict[str, int],
        to_end: Dict[str, int],
    ) -> int:
        """Compute the makespan lower bound imposed by crossing arcs.

        Args:
            arcs: Directed arcs crossing a capacity cut.
            from_start: Distances from start to each zone.
            to_end: Distances from each zone to the end.

        Returns:
            The lower bound in turns, or zero when the cut has no capacity.
        """
        capacity = 0
        earliest_departure = 2**63 - 1
        shortest_suffix = 2**63 - 1
        for source, target, link_capacity in arcs:
            if source.name not in from_start or target.name not in to_end:
                continue
            if target.zone_type is ZoneType.BLOCKED:
                continue
            cost = target.zone_type.cost
            if cost is None:  # pragma: no cover - blocked was excluded above
                continue
            capacity += link_capacity
            earliest_departure = min(
                earliest_departure, from_start[source.name] + 1
            )
            shortest_suffix = min(
                shortest_suffix, cost + to_end[target.name] - 1
            )
        if capacity == 0:
            return 0
        release_delay = (self._map.nb_drones + capacity - 1) // capacity - 1
        return earliest_departure + release_delay + shortest_suffix
