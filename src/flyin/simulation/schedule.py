"""Immutable turn-by-turn movement schedules and protocol formatting."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Mapping, Tuple


@dataclass(frozen=True, slots=True)
class Movement:
    """One drone's single action during a turn."""

    drone_id: int
    target: str

    def __post_init__(self) -> None:
        """Validate identifiers and protocol tokens."""
        if self.drone_id <= 0:
            raise ValueError("drone_id must be positive")
        if not self.target or any(char.isspace() for char in self.target):
            raise ValueError("movement target must be a non-empty single word")

    def render(self) -> str:
        """Return the required ``D<ID>-<target>`` representation."""
        return f"D{self.drone_id}-{self.target}"


@dataclass(frozen=True, slots=True)
class Turn:
    """An atomic batch of movements; omitted drones do not move."""

    number: int
    movements: Tuple[Movement, ...] = ()

    def __post_init__(self) -> None:
        """Validate turn numbering and unique drone decisions."""
        if self.number <= 0:
            raise ValueError("turn numbers must be positive")
        identifiers = [movement.drone_id for movement in self.movements]
        if len(identifiers) != len(set(identifiers)):
            raise ValueError("a drone can move at most once per turn")

    def line(self) -> str:
        """Format this turn deterministically by ascending drone identifier."""
        ordered = sorted(self.movements, key=lambda movement: movement.drone_id)
        return " ".join(movement.render() for movement in ordered)


@dataclass(frozen=True, slots=True)
class Schedule:
    """A complete timeline, including empty turns as empty protocol lines."""

    turns: Tuple[Turn, ...]

    def __post_init__(self) -> None:
        """Require exactly one explicitly represented entry per turn."""
        for expected, turn in enumerate(self.turns, start=1):
            if turn.number != expected:
                raise ValueError("schedule turns must be consecutive from one")

    @classmethod
    def from_actions(
        cls,
        actions: Mapping[int, Mapping[int, str]],
        horizon: int | None = None,
    ) -> "Schedule":
        """Build a timeline from ``drone -> turn -> target`` action mappings."""
        last_action = max(
            (turn for drone_actions in actions.values() for turn in drone_actions),
            default=0,
        )
        last_turn = last_action if horizon is None else max(horizon, last_action)
        turns: List[Turn] = []
        for number in range(1, last_turn + 1):
            movements = tuple(
                Movement(drone_id, drone_actions[number])
                for drone_id, drone_actions in sorted(actions.items())
                if number in drone_actions
            )
            turns.append(Turn(number, movements))
        return cls(tuple(turns))

    @property
    def total_turns(self) -> int:
        """Return the number of printed protocol lines."""
        return len(self.turns)

    @property
    def total_moves(self) -> int:
        """Return emitted movements, including restricted transit starts."""
        return sum(len(turn.movements) for turn in self.turns)

    def lines(self) -> List[str]:
        """Return exactly one output line for every simulated turn."""
        return [turn.line() for turn in self.turns]

    def actions(self) -> Dict[int, Dict[int, str]]:
        """Expand the timeline into a convenient replay/test representation."""
        actions: Dict[int, Dict[int, str]] = {}
        for turn in self.turns:
            for movement in turn.movements:
                actions.setdefault(movement.drone_id, {})[turn.number] = (
                    movement.target
                )
        return actions
