"""Weighted graph representation of the zone network."""

from __future__ import annotations

from typing import Dict, List, Optional, Set

from .connection import Connection
from .zone import Zone


class Graph:
    """An adjacency-list graph with destination-based movement costs."""

    def __init__(self) -> None:
        """Initialize an empty graph."""
        self._adjacency: Dict[str, Dict[str, Connection]] = {}
        self._nodes: Dict[str, Zone] = {}

    def add_zone(self, zone: Zone) -> None:
        """Register a zone, rejecting duplicate names."""
        if zone.name in self._nodes:
            raise ValueError(f"duplicate zone '{zone.name}'")
        self._nodes[zone.name] = zone
        self._adjacency[zone.name] = {}

    def add_connection(self, connection: Connection) -> None:
        """Register an undirected connection between registered zones."""
        first = connection.zone_a.name
        second = connection.zone_b.name
        if first not in self._nodes or second not in self._nodes:
            raise ValueError("connection endpoints must be registered first")
        if second in self._adjacency[first]:
            raise ValueError(f"duplicate connection '{connection.name}'")
        self._adjacency[first][second] = connection
        self._adjacency[second][first] = connection

    def neighbors(self, zone: Zone) -> List[Zone]:
        """Return directly connected zones in declaration order."""
        self.get_zone(zone.name)
        links = self._adjacency[zone.name]
        return [self._nodes[name] for name in links]

    def get_zone(self, name: str) -> Zone:
        """Return a registered zone or raise a descriptive ``KeyError``."""
        try:
            return self._nodes[name]
        except KeyError:
            raise KeyError(f"unknown zone '{name}'") from None

    def connection_between(self, source: Zone, target: Zone) -> Connection:
        """Return the connection joining two zones."""
        if source.name not in self._nodes or target.name not in self._nodes:
            raise KeyError("both connection endpoints must be registered")
        try:
            return self._adjacency[source.name][target.name]
        except KeyError:
            raise KeyError(
                f"no connection from '{source.name}' to '{target.name}'"
            ) from None

    def edge_cost(self, source: Zone, target: Zone) -> Optional[int]:
        """Return entry cost, or ``None`` when the target is blocked."""
        self.connection_between(source, target)
        return target.zone_type.cost

    def nodes(self) -> Set[str]:
        """Return a copy of the registered node names."""
        return set(self._nodes)
