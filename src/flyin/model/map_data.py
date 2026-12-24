"""Aggregate map data model for the whole simulation."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

from .connection import Connection
from .zone import Zone


@dataclass(slots=True)
class Map:
    """A validated map definition and its unique start and end zones."""

    nb_drones: int
    start_zone: Zone
    end_zone: Zone
    zones: List[Zone] = field(default_factory=list)
    connections: List[Connection] = field(default_factory=list)
    _zones_by_name: Dict[str, Zone] = field(init=False, repr=False)

    def __post_init__(self) -> None:
        """Validate aggregate uniqueness and reference invariants."""
        if self.nb_drones <= 0:
            raise ValueError("nb_drones must be positive")
        if self.start_zone.name == self.end_zone.name:
            raise ValueError("start and end zones must be distinct")

        self._zones_by_name = {}
        for zone in self.zones:
            if zone.name in self._zones_by_name:
                raise ValueError(f"duplicate zone '{zone.name}'")
            self._zones_by_name[zone.name] = zone

        for endpoint in (self.start_zone, self.end_zone):
            if endpoint.name not in self._zones_by_name:
                raise ValueError(
                    f"endpoint '{endpoint.name}' is missing from zones"
                )

        seen_connections: Set[Tuple[str, str]] = set()
        for connection in self.connections:
            for endpoint in (connection.zone_a, connection.zone_b):
                if endpoint.name not in self._zones_by_name:
                    raise ValueError(
                        f"unknown connection endpoint '{endpoint.name}'"
                    )
            key = connection.endpoint_key
            if key in seen_connections:
                raise ValueError(f"duplicate connection '{connection.name}'")
            seen_connections.add(key)

    def get_zone(self, name: str) -> Optional[Zone]:
        """Return the zone with the given name, or ``None``."""
        return self._zones_by_name.get(name)

    def capacity_of(self, zone: Zone) -> Optional[int]:
        """Return occupancy capacity, with unlimited start/end zones."""
        if zone.name in {self.start_zone.name, self.end_zone.name}:
            return None
        return zone.max_drones
