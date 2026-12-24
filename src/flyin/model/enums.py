"""Enums and shared model constants."""

from __future__ import annotations

from enum import Enum
from typing import Dict, Optional

from .. import config


class ZoneType(str, Enum):
    """The four zone kinds with their movement cost in turns."""

    NORMAL = "normal"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"
    PRIORITY = "priority"

    @property
    def cost(self) -> Optional[int]:
        """Return the entry cost, or ``None`` for an inaccessible zone."""
        costs: Dict[ZoneType, Optional[int]] = {
            ZoneType.NORMAL: config.TURN_COST_NORMAL,
            ZoneType.PRIORITY: config.TURN_COST_PRIORITY,
            ZoneType.RESTRICTED: config.TURN_COST_RESTRICTED,
            ZoneType.BLOCKED: None,
        }
        return costs[self]
