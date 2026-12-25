"""Clean terminal protocol rendering (colors are reserved for diagnostics)."""

from __future__ import annotations

from ..model import Map
from ..simulation.schedule import Schedule


class TextRenderer:
    """Render map summaries and movement schedules without implicit output."""

    def __init__(self, use_color: bool = False) -> None:
        """Retain compatibility; protocol output itself is never ANSI-colored."""
        self.use_color = use_color

    def render(self, map_data: Map) -> str:
        """Return a human-readable map summary for diagnostics, not protocol use."""
        return (
            f"Map: {map_data.nb_drones} drones, {len(map_data.zones)} zones, "
            f"{len(map_data.connections)} connections; "
            f"{map_data.start_zone.name} -> {map_data.end_zone.name}"
        )

    def render_schedule(self, schedule: Schedule) -> str:
        """Return exactly one newline-terminated protocol line per turn."""
        return "".join(f"{line}\n" for line in schedule.lines())
