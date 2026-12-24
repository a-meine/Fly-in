"""The connection model: a bidirectional edge of the network."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

from .zone import Zone


@dataclass(frozen=True, slots=True)
class Connection:
    """A validated bidirectional connection between two zones."""

    zone_a: Zone
    zone_b: Zone
    max_link_capacity: int = 1

    def __post_init__(self) -> None:
        """Validate the shared traversal capacity."""
        if self.max_link_capacity <= 0:
            raise ValueError("max_link_capacity must be positive")

    @property
    def name(self) -> str:
        """Return the connection name in its declaration direction."""
        return f"{self.zone_a.name}-{self.zone_b.name}"

    @property
    def endpoint_key(self) -> Tuple[str, str]:
        """Return a direction-independent key for duplicate detection."""
        if self.zone_a.name <= self.zone_b.name:
            return self.zone_a.name, self.zone_b.name
        return self.zone_b.name, self.zone_a.name

    def other(self, zone: Zone) -> Zone:
        """Return the opposite endpoint, rejecting unrelated zones."""
        if zone.name == self.zone_a.name:
            return self.zone_b
        if zone.name == self.zone_b.name:
            return self.zone_a
        raise ValueError(
            f"zone '{zone.name}' is not an endpoint of '{self.name}'"
        )
