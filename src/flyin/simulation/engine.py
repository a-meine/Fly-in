"""Application-level simulation execution and clean protocol output."""

from __future__ import annotations

import sys
from typing import Optional, TextIO, TYPE_CHECKING

from ..model import Map
from ..render.text_renderer import TextRenderer
from .schedule import Schedule

if TYPE_CHECKING:
    from ..pathfinding.flow_router import FlowRouter, RoutingResult


class SimulationEngine:
    """Route, independently validate, and emit a complete drone timeline."""

    def __init__(
        self,
        map_data: Map,
        use_color: bool = False,
        router: Optional[FlowRouter] = None,
    ) -> None:
        """Initialize the engine; terminal colors never affect protocol stdout."""
        self._map = map_data
        self._renderer = TextRenderer(use_color=use_color)
        if router is None:
            from ..pathfinding.flow_router import FlowRouter

            router = FlowRouter()
        self._router = router
        self._result: Optional[RoutingResult] = None

    def solve(self) -> RoutingResult:
        """Solve once and cache the verified result for renderers and metrics."""
        if self._result is None:
            self._result = self._router.solve(self._map)
        return self._result

    def run(self, output: Optional[TextIO] = None) -> Schedule:
        """Print exactly one movement line per turn and return the schedule."""
        result = self.solve()
        stream = output if output is not None else sys.stdout
        stream.write(self._renderer.render_schedule(result.schedule))
        stream.flush()
        return result.schedule
