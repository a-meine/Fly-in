"""Independent, atomic simulation and validation of movement schedules."""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from typing import Dict, List, NoReturn, Optional, Set, Tuple

from ..model import Connection, Map, TransitState, Zone, ZoneType
from .schedule import Movement, Schedule, Turn


class ScheduleValidationError(ValueError):
    """A schedule violates a protocol, movement, or capacity rule."""


@dataclass(frozen=True, slots=True)
class DroneSnapshot:
    """The externally visible state of one drone after an atomic turn."""

    zone: Optional[Zone]
    transit: Optional[TransitState]
    delivered: bool


@dataclass(frozen=True, slots=True)
class TurnSnapshot:
    """A replay frame, with frame zero representing the initial state."""

    turn: int
    drones: Dict[int, DroneSnapshot]
    movements: Tuple[Movement, ...]


class ScheduleValidator:
    """Replay schedules without relying on routing-network internals."""

    def __init__(self, map_data: Map) -> None:
        """Index the map independently for fast, strict replay."""
        self._map = map_data
        self._zones = {zone.name: zone for zone in map_data.zones}
        self._adjacency: Dict[str, Dict[str, Connection]] = {
            zone.name: {} for zone in map_data.zones
        }
        self._transit_tokens: Dict[Tuple[str, str], Connection] = {}
        for connection in map_data.connections:
            first = connection.zone_a
            second = connection.zone_b
            self._adjacency[first.name][second.name] = connection
            self._adjacency[second.name][first.name] = connection
            for source, destination in ((first, second), (second, first)):
                token = f"{source.name}-{destination.name}"
                self._transit_tokens[(source.name, token)] = connection

    def validate(self, schedule: Schedule) -> None:
        """Raise :class:`ScheduleValidationError` unless all drones arrive."""
        self.replay(schedule)

    def replay(self, schedule: Schedule) -> List[TurnSnapshot]:
        """Validate and return initial plus post-turn visualization snapshots."""
        zones: Dict[int, Optional[Zone]] = {
            identifier: self._map.start_zone
            for identifier in range(1, self._map.nb_drones + 1)
        }
        transits: Dict[int, Optional[TransitState]] = {
            identifier: None for identifier in zones
        }
        delivered: Set[int] = set()
        snapshots = [self._snapshot(0, zones, transits, delivered, ())]

        for turn in schedule.turns:
            movements = self._unique_movements(turn)
            normal_arrivals: Dict[int, Zone] = {}
            forced_arrivals: Dict[int, Zone] = {}
            departures: Dict[int, Zone] = {}
            new_transits: Dict[int, TransitState] = {}
            link_usage: Counter[Tuple[str, str]] = Counter()

            for identifier in zones:
                movement = movements.get(identifier)
                transit = transits[identifier]
                if identifier in delivered:
                    if movement is not None:
                        self._fail(turn, f"D{identifier} moved after delivery")
                    continue
                if transit is not None:
                    if movement is None:
                        self._fail(
                            turn,
                            f"D{identifier} must arrive at "
                            f"'{transit.destination.name}'",
                        )
                    if movement.target != transit.destination.name:
                        self._fail(
                            turn,
                            f"D{identifier} cannot wait or change destination "
                            "during restricted transit",
                        )
                    if transit.arrival_turn != turn.number:
                        self._fail(turn, f"D{identifier} has an invalid arrival time")
                    forced_arrivals[identifier] = transit.destination
                    continue

                zone = zones[identifier]
                if zone is None:
                    self._fail(turn, f"D{identifier} has no zone or transit state")
                if movement is None:
                    continue
                target = self._zones.get(movement.target)
                if target is not None:
                    connection = self._adjacency[zone.name].get(target.name)
                    if connection is None:
                        self._fail(
                            turn,
                            f"D{identifier} has no connection from "
                            f"'{zone.name}' to '{target.name}'",
                        )
                    if target.zone_type is ZoneType.BLOCKED:
                        self._fail(turn, f"D{identifier} entered a blocked zone")
                    if target.zone_type is ZoneType.RESTRICTED:
                        self._fail(
                            turn,
                            f"D{identifier} must start restricted transit using "
                            f"'{zone.name}-{target.name}'",
                        )
                    normal_arrivals[identifier] = target
                    departures[identifier] = zone
                    link_usage[connection.endpoint_key] += 1
                    continue

                connection = self._transit_tokens.get(
                    (zone.name, movement.target)
                )
                if connection is None:
                    self._fail(
                        turn,
                        f"D{identifier} has unknown target '{movement.target}'",
                    )
                destination = connection.other(zone)
                if destination.zone_type is not ZoneType.RESTRICTED:
                    self._fail(
                        turn,
                        f"D{identifier} used connection-token output for a "
                        "non-restricted destination",
                    )
                transit_state = TransitState(
                    connection=connection,
                    destination=destination,
                    arrival_turn=turn.number + 1,
                )
                new_transits[identifier] = transit_state
                departures[identifier] = zone
                link_usage[connection.endpoint_key] += 1

            for connection in self._map.connections:
                used = link_usage[connection.endpoint_key]
                if used > connection.max_link_capacity:
                    self._fail(
                        turn,
                        f"connection '{connection.name}' used by {used} drones; "
                        f"capacity is {connection.max_link_capacity}",
                    )

            occupancy: Counter[str] = Counter(
                zone.name
                for identifier, zone in zones.items()
                if zone is not None
                and identifier not in delivered
                and transits[identifier] is None
            )
            for identifier, zone in departures.items():
                occupancy[zone.name] -= 1
            for arrivals in (normal_arrivals, forced_arrivals):
                for zone in arrivals.values():
                    occupancy[zone.name] += 1
            for zone in self._map.zones:
                capacity = self._map.capacity_of(zone)
                if capacity is not None and occupancy[zone.name] > capacity:
                    self._fail(
                        turn,
                        f"zone '{zone.name}' holds {occupancy[zone.name]} drones; "
                        f"capacity is {capacity}",
                    )

            for identifier, target in normal_arrivals.items():
                transits[identifier] = None
                if target.name == self._map.end_zone.name:
                    zones[identifier] = None
                    delivered.add(identifier)
                else:
                    zones[identifier] = target
            for identifier, transit_state in new_transits.items():
                zones[identifier] = None
                transits[identifier] = transit_state
            for identifier, target in forced_arrivals.items():
                transits[identifier] = None
                if target.name == self._map.end_zone.name:
                    zones[identifier] = None
                    delivered.add(identifier)
                else:
                    zones[identifier] = target

            snapshots.append(
                self._snapshot(
                    turn.number,
                    zones,
                    transits,
                    delivered,
                    turn.movements,
                )
            )

        if len(delivered) != self._map.nb_drones:
            missing = self._map.nb_drones - len(delivered)
            raise ScheduleValidationError(
                f"schedule ended with {missing} undelivered drone(s)"
            )
        return snapshots

    def _unique_movements(self, turn: Turn) -> Dict[int, Movement]:
        """Check protocol identifiers and return decisions keyed by drone."""
        movements: Dict[int, Movement] = {}
        for movement in turn.movements:
            identifier = movement.drone_id
            if identifier > self._map.nb_drones:
                self._fail(turn, f"unknown drone D{identifier}")
            movements[identifier] = movement
        return movements

    @staticmethod
    def _snapshot(
        turn: int,
        zones: Dict[int, Optional[Zone]],
        transits: Dict[int, Optional[TransitState]],
        delivered: Set[int],
        movements: Tuple[Movement, ...],
    ) -> TurnSnapshot:
        """Copy mutable replay state into an immutable-by-convention frame."""
        return TurnSnapshot(
            turn=turn,
            drones={
                identifier: DroneSnapshot(
                    zone=zones[identifier],
                    transit=transits[identifier],
                    delivered=identifier in delivered,
                )
                for identifier in zones
            },
            movements=movements,
        )

    @staticmethod
    def _fail(turn: Turn, message: str) -> NoReturn:
        """Raise a consistently contextualized validation failure."""
        raise ScheduleValidationError(f"turn {turn.number}: {message}")
