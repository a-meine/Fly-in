"""Errors raised by the pathfinding and global-routing layers."""

from __future__ import annotations


class PathError(Exception):
    """Base class for pathfinding errors."""


class NoPathError(PathError):
    """Raised when no valid path exists between two zones."""

    def __init__(self, start: str, target: str) -> None:
        """Initialize with the start and target zone names."""
        self.start = start
        self.target = target
        super().__init__(f"no path from '{start}' to '{target}'")


class RoutingError(PathError):
    """Base class for global coordination failures."""


class RoutingTimeoutError(RoutingError):
    """A bounded exact or secondary search exhausted its time budget."""


class FlowDecompositionError(RoutingError):
    """Residual flow could not be converted into safe drone actions."""
