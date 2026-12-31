"""Build a validated :class:`Map` from a map definition file."""

from __future__ import annotations

import re
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Set, TextIO, Tuple

from ..model import Connection, Map, Zone, ZoneType
from .errors import ParseError
from .lexer import split_metadata, strip_comment


class _MapBuilder:
    """Accumulate and cross-validate declarations during one parse pass."""

    _ZONE_METADATA = {"zone", "color", "max_drones"}
    _CONNECTION_METADATA = {"max_link_capacity"}

    def __init__(self) -> None:
        """Initialize empty map-building state."""
        self.nb_drones: Optional[int] = None
        self.zones: List[Zone] = []
        self.by_name: Dict[str, Zone] = {}
        self.start_zone: Optional[Zone] = None
        self.end_zone: Optional[Zone] = None
        self.connections: List[Connection] = []
        self.seen_connections: Set[Tuple[str, str]] = set()
        self.last_line = 0

    def add_drones(self, body: str, line_number: int) -> None:
        """Parse the unique positive drone-count declaration."""
        if self.nb_drones is not None:
            raise ParseError("duplicate nb_drones declaration", line_number)
        self.nb_drones = self._positive_integer(
            body.strip(), "nb_drones", line_number
        )

    def add_zone(
        self,
        kind: str,
        body: str,
        metadata: Dict[str, str],
        line_number: int,
    ) -> None:
        """Parse and register one start, end, or regular zone."""
        fields = body.split()
        if len(fields) != 3:
            raise ParseError(
                f"{kind} expects: <name> <x> <y> [metadata]",
                line_number,
            )
        name, raw_x, raw_y = fields
        self._validate_name(name, line_number)
        if name in self.by_name:
            raise ParseError(f"duplicate zone name '{name}'", line_number)
        if kind == "start_hub" and self.start_zone is not None:
            raise ParseError("duplicate start_hub declaration", line_number)
        if kind == "end_hub" and self.end_zone is not None:
            raise ParseError("duplicate end_hub declaration", line_number)

        unknown = set(metadata) - self._ZONE_METADATA
        if unknown:
            key = sorted(unknown)[0]
            raise ParseError(f"unknown zone metadata '{key}'", line_number)

        x = self._integer(raw_x, "x coordinate", line_number)
        y = self._integer(raw_y, "y coordinate", line_number)
        zone_type = self._zone_type(metadata.get("zone"), line_number)
        capacity = self._zone_capacity(metadata, line_number)
        unlimited = kind in {"start_hub", "end_hub"}
        zone = Zone(
            name=name,
            x=x,
            y=y,
            zone_type=zone_type,
            color=metadata.get("color"),
            max_drones=None if unlimited else capacity,
        )

        self.zones.append(zone)
        self.by_name[name] = zone
        if kind == "start_hub":
            self.start_zone = zone
        elif kind == "end_hub":
            self.end_zone = zone

    def add_connection(
        self,
        body: str,
        metadata: Dict[str, str],
        line_number: int,
    ) -> None:
        """Parse and register a connection between previously defined zones."""
        fields = body.split()
        if len(fields) != 1 or fields[0].count("-") != 1:
            raise ParseError(
                "connection expects: <zone1>-<zone2> [metadata]",
                line_number,
            )
        first, second = fields[0].split("-", 1)
        if not first or not second:
            raise ParseError(
                "connection endpoints cannot be empty", line_number
            )

        for name in (first, second):
            if name not in self.by_name:
                raise ParseError(
                    f"unknown zone '{name}'; zones must be defined before "
                    "their connections",
                    line_number,
                )

        key = (first, second) if first <= second else (second, first)
        if key in self.seen_connections:
            raise ParseError(
                f"duplicate connection '{first}-{second}'",
                line_number,
            )
        unknown = set(metadata) - self._CONNECTION_METADATA
        if unknown:
            unknown_key = sorted(unknown)[0]
            raise ParseError(
                f"unknown connection metadata '{unknown_key}'",
                line_number,
            )
        raw_capacity = metadata.get("max_link_capacity", "1")
        capacity = self._positive_integer(
            raw_capacity, "max_link_capacity", line_number
        )

        connection = Connection(
            self.by_name[first],
            self.by_name[second],
            max_link_capacity=capacity,
        )
        self.connections.append(connection)
        self.seen_connections.add(key)

    def build(self) -> Map:
        """Run whole-file checks and return an immutable parse result."""
        error_line = self.last_line + 1
        if self.nb_drones is None:
            raise ParseError("missing nb_drones declaration", error_line)
        if self.start_zone is None:
            raise ParseError("missing start_hub declaration", error_line)
        if self.end_zone is None:
            raise ParseError("missing end_hub declaration", error_line)
        return Map(
            nb_drones=self.nb_drones,
            start_zone=self.start_zone,
            end_zone=self.end_zone,
            zones=list(self.zones),
            connections=list(self.connections),
        )

    def _zone_capacity(
        self, metadata: Dict[str, str], line_number: int
    ) -> int:
        """Parse an ordinary zone capacity, defaulting to one."""
        raw_capacity = metadata.get("max_drones", "1")
        return self._positive_integer(
            raw_capacity, "max_drones", line_number
        )

    @staticmethod
    def _zone_type(value: Optional[str], line_number: int) -> ZoneType:
        """Parse a zone type, applying the normal-zone default."""
        if value is None:
            return ZoneType.NORMAL
        try:
            return ZoneType(value)
        except ValueError:
            allowed = ", ".join(member.value for member in ZoneType)
            raise ParseError(
                f"invalid zone type '{value}'; expected one of: {allowed}",
                line_number,
            ) from None

    @staticmethod
    def _validate_name(name: str, line_number: int) -> None:
        """Reject names that are incompatible with connection syntax."""
        if not name or "-" in name or any(char.isspace() for char in name):
            raise ParseError(
                "zone names must be non-empty and contain no dashes or spaces",
                line_number,
            )

    @staticmethod
    def _integer(value: str, field: str, line_number: int) -> int:
        """Parse a decimal integer without accepting partial values."""
        if re.fullmatch(r"[+-]?[0-9]+", value) is None:
            raise ParseError(
                f"invalid {field} '{value}'; expected an integer",
                line_number,
            )
        return int(value)

    @classmethod
    def _positive_integer(
        cls, value: str, field: str, line_number: int
    ) -> int:
        """Parse an integer and require it to be greater than zero."""
        number = cls._integer(value, field, line_number)
        if number <= 0:
            raise ParseError(f"{field} must be positive", line_number)
        return number


class MapParser:
    """Parse map files using a fresh builder for each invocation."""

    def parse(self, path: Path) -> Map:
        """Read, parse, and validate a UTF-8 map file."""
        with path.open("r", encoding="utf-8") as handle:
            return self.parse_stream(handle)

    def parse_stream(self, stream: TextIO) -> Map:
        """Parse a text stream without closing it or changing line numbers."""
        return self._parse_lines(stream)

    def parse_text(self, text: str) -> Map:
        """Parse map source held in memory."""
        return self._parse_lines(text.splitlines(keepends=True))

    def _parse_lines(self, raw_lines: Iterable[str]) -> Map:
        """Build a map from physical source lines."""
        lines = self._read_lines(raw_lines)
        if not lines:
            raise ParseError(
                "expected first line: nb_drones: <positive_integer>", 1
            )

        first_line, first_text = lines[0]
        keyword, separator, _ = first_text.partition(":")
        if keyword != "nb_drones" or not separator:
            raise ParseError(
                "first line must be nb_drones: <positive_integer>",
                first_line,
            )

        builder = _MapBuilder()
        for line_number, text in lines:
            builder.last_line = line_number
            keyword, separator, body = text.partition(":")
            if not separator:
                raise ParseError("missing ':' after declaration", line_number)
            if keyword not in {
                "nb_drones",
                "start_hub",
                "end_hub",
                "hub",
                "connection",
            }:
                raise ParseError(
                    f"unknown declaration '{keyword}'", line_number
                )

            if keyword == "nb_drones":
                builder.add_drones(body, line_number)
                continue

            body, metadata = split_metadata(body, line_number)
            if keyword == "connection":
                builder.add_connection(body, metadata, line_number)
            else:
                builder.add_zone(keyword, body, metadata, line_number)
        return builder.build()

    @staticmethod
    def _read_lines(raw_lines: Iterable[str]) -> List[Tuple[int, str]]:
        """Select meaningful lines while preserving original line numbers."""
        lines: List[Tuple[int, str]] = []
        for line_number, raw_line in enumerate(raw_lines, start=1):
            cleaned = strip_comment(raw_line).strip()
            if cleaned:
                lines.append((line_number, cleaned))
        return lines


def parse_map(path: Path) -> Map:
    """Parse a map file into a validated domain model."""
    return MapParser().parse(path)


def parse_stream(stream: TextIO) -> Map:
    """Parse an open map text stream without taking ownership of it."""
    return MapParser().parse_stream(stream)


def parse_text(text: str) -> Map:
    """Parse in-memory map source into a validated domain model."""
    return MapParser().parse_text(text)
