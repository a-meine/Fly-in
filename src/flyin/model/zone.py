"""The Zone model: a node of the drone network."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from .enums import ZoneType


@dataclass(frozen=True, slots=True)
class Zone:
    """A validated zone of the drone network.

    ``max_drones=None`` represents unlimited occupancy. The parser uses this
    for start and end zones, whose configured capacities are ignored.
    """

    name: str
    x: int
    y: int
    zone_type: ZoneType = ZoneType.NORMAL
    color: Optional[str] = None
    max_drones: Optional[int] = 1

    def __post_init__(self) -> None:
        """Validate the zone's intrinsic naming and capacity rules."""
        if not self.name:
            raise ValueError("zone name cannot be empty")
        if "-" in self.name or any(char.isspace() for char in self.name):
            raise ValueError("zone names cannot contain dashes or spaces")
        if self.max_drones is not None and self.max_drones <= 0:
            raise ValueError("max_drones must be positive or None")
        if self.color is not None and (
            not self.color or any(char.isspace() for char in self.color)
        ):
            raise ValueError("color must be a non-empty single word")
