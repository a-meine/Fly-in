"""Drone and restricted-transit state models."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional

from .connection import Connection
from .enums import ZoneType
from .zone import Zone


@dataclass(frozen=True, slots=True)
class TransitState:
    """A committed crossing toward a restricted destination zone."""

    connection: Connection
    destination: Zone
    arrival_turn: int

    def __post_init__(self) -> None:
        """Validate the mandatory restricted-arrival contract."""
        if self.arrival_turn <= 0:
            raise ValueError("arrival_turn must be positive")
        if self.destination.zone_type is not ZoneType.RESTRICTED:
            raise ValueError("transit destination must be restricted")
        self.connection.other(self.destination)

    @property
    def source(self) -> Zone:
        """Return the zone from which the crossing started."""
        return self.connection.other(self.destination)


@dataclass(slots=True)
class Drone:
    """A single drone with a cached route and optional transit state."""

    identifier: int
    zone: Optional[Zone] = None
    path: List[Zone] = field(default_factory=list)
    delivered: bool = False
    transit: Optional[TransitState] = None

    def __post_init__(self) -> None:
        """Validate identifier and mutually exclusive movement states."""
        if self.identifier <= 0:
            raise ValueError("drone identifier must be positive")
        if self.delivered and self.transit is not None:
            raise ValueError("a delivered drone cannot be in transit")
        if self.zone is not None and self.transit is not None:
            raise ValueError("an in-flight drone cannot occupy a zone")

    @property
    def name(self) -> str:
        """Return the output identifier, for example ``D1``."""
        return f"D{self.identifier}"

    @property
    def in_flight(self) -> bool:
        """Return whether the drone is committed to a restricted crossing."""
        return self.transit is not None
