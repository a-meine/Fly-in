"""Interactive and headless Pygame visualization of verified schedules."""

from __future__ import annotations

import math
import os
from collections import defaultdict
from typing import DefaultDict, Dict, List, Tuple

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import pygame  # noqa: E402

from ..model import Map, Zone, ZoneType  # noqa: E402
from ..simulation.schedule import Schedule  # noqa: E402
from ..simulation.validator import (  # noqa: E402
    ScheduleValidator,
    TurnSnapshot,
)

Point = Tuple[float, float]
Color = Tuple[int, int, int]


class PygameRenderer:
    """Draw map geometry, capacities, and animated verified replay frames."""

    BACKGROUND: Color = (20, 25, 35)
    FOREGROUND: Color = (225, 232, 240)
    MUTED: Color = (145, 158, 175)
    LINK: Color = (82, 96, 115)
    DRONE: Color = (245, 248, 255)
    TRANSIT: Color = (255, 190, 80)

    def __init__(
        self,
        map_data: Map,
        schedule: Schedule,
        width: int = 1200,
        height: int = 800,
    ) -> None:
        """Validate the schedule and prepare geometry without opening a window."""
        if width < 640 or height < 480:
            raise ValueError("visualization dimensions must be at least 640x480")
        self._map = map_data
        self._schedule = schedule
        self._frames = ScheduleValidator(map_data).replay(schedule)
        self._width = width
        self._height = height
        self._positions = self._scale_positions()
        if not pygame.font.get_init():
            pygame.font.init()
        self._font = pygame.font.Font(None, 22)
        self._small_font = pygame.font.Font(None, 17)
        self._title_font = pygame.font.Font(None, 30)

    @property
    def frame_count(self) -> int:
        """Return the number of snapshots, including the initial frame."""
        return len(self._frames)

    def draw(
        self,
        surface: pygame.Surface,
        frame_index: int,
        progress: float = 1.0,
        playing: bool = False,
        speed: float = 1.0,
    ) -> None:
        """Render a synchronized transition between two turn snapshots."""
        if frame_index < 0 or frame_index >= len(self._frames):
            raise IndexError("replay frame is outside the schedule")
        progress = min(1.0, max(0.0, progress))
        surface.fill(self.BACKGROUND)
        frame = self._frames[frame_index]
        previous = self._frames[max(0, frame_index - 1)]
        self._draw_title(surface, frame, playing, speed)
        self._draw_links(surface)
        self._draw_zones(surface)
        current_positions = self._frame_positions(frame)
        previous_positions = self._frame_positions(previous)
        for identifier in range(1, self._map.nb_drones + 1):
            snapshot = frame.drones[identifier]
            if snapshot.delivered and progress >= 1.0:
                continue
            current = current_positions.get(identifier)
            if current is None and snapshot.delivered:
                current = self._positions[self._map.end_zone.name]
            if current is None:
                continue
            start = previous_positions.get(identifier, current)
            position = self._interpolate(start, current, progress)
            color = self.TRANSIT if snapshot.transit is not None else self.DRONE
            pygame.draw.circle(
                surface,
                (25, 32, 45),
                (round(position[0]), round(position[1])),
                11,
            )
            pygame.draw.circle(
                surface,
                color,
                (round(position[0]), round(position[1])),
                9,
            )
            label = self._small_font.render(str(identifier), True, (25, 32, 45))
            label_rect = label.get_rect(
                center=(round(position[0]), round(position[1]))
            )
            surface.blit(label, label_rect)
        self._draw_controls(surface)

    def run(self) -> None:
        """Open the interactive window and process controls until quit."""
        pygame.display.init()
        # screen = pygame.display.set_mode((self._width, self._height))
        flags = pygame.RESIZABLE
        screen = pygame.display.set_mode(
            (self._width, self._height),
            flags,
            )
        pygame.display.set_caption("Fly-in — coordinated drone replay")
        clock = pygame.time.Clock()
        frame_index = 0
        progress = 0.0
        playing = False
        speed = 1.0
        try:
            running = True
            while running:
                elapsed = clock.tick(60) / 1000.0
                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        running = False
                    elif event.type == pygame.VIDEORESIZE:
                        self._width, self._height = event.size
                        screen = pygame.display.set_mode(event.size, flags)
                        self._positions = self._scale_positions()
                    elif event.type == pygame.KEYDOWN:
                        if event.key in (pygame.K_ESCAPE, pygame.K_q):
                            running = False
                        elif event.key == pygame.K_SPACE:
                            playing = not playing
                        elif event.key in (pygame.K_RIGHT, pygame.K_n):
                            playing = False
                            if progress < 1.0:
                                if frame_index == 0:
                                    frame_index = min(
                                        1, len(self._frames) - 1
                                    )
                                progress = 1.0
                            else:
                                frame_index = min(
                                    frame_index + 1, len(self._frames) - 1
                                )
                                progress = 1.0
                        elif event.key == pygame.K_LEFT:
                            playing = False
                            frame_index = max(0, frame_index - 1)
                            progress = 1.0
                        elif event.key in (pygame.K_r, pygame.K_HOME):
                            frame_index = 0
                            progress = 0.0
                        elif event.key in (
                            pygame.K_EQUALS,
                            pygame.K_PLUS,
                            pygame.K_KP_PLUS,
                        ):
                            speed = min(8.0, speed * 2.0)
                        elif event.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                            speed = max(0.25, speed / 2.0)
                if playing:
                    progress += elapsed * speed
                    if progress >= 1.0:
                        if frame_index < len(self._frames) - 1:
                            frame_index += 1
                            progress = 0.0
                        else:
                            progress = 1.0
                            playing = False
                self.draw(screen, frame_index, progress, playing, speed)
                pygame.display.flip()
        finally:
            pygame.display.quit()

    def _scale_positions(self) -> Dict[str, Point]:
        """Scale coordinates with preserved aspect ratio and safe margins."""
        xs = [zone.x for zone in self._map.zones]
        ys = [zone.y for zone in self._map.zones]
        minimum_x, maximum_x = min(xs), max(xs)
        minimum_y, maximum_y = min(ys), max(ys)
        available_width = self._width - 180.0
        available_height = self._height - 230.0
        span_x = max(1, maximum_x - minimum_x)
        span_y = max(1, maximum_y - minimum_y)
        scale = min(available_width / span_x, available_height / span_y)
        used_width = (maximum_x - minimum_x) * scale
        used_height = (maximum_y - minimum_y) * scale
        left = (self._width - used_width) / 2.0
        top = 105.0 + (available_height - used_height) / 2.0
        return {
            zone.name: (
                left + (zone.x - minimum_x) * scale,
                top + (maximum_y - zone.y) * scale,
            )
            for zone in self._map.zones
        }

    def _draw_title(
        self,
        surface: pygame.Surface,
        frame: TurnSnapshot,
        playing: bool,
        speed: float,
    ) -> None:
        """Draw turn, delivered count, and playback state."""
        delivered = sum(view.delivered for view in frame.drones.values())
        title = self._title_font.render(
            f"Fly-in  |  turn {frame.turn}/{self._schedule.total_turns}",
            True,
            self.FOREGROUND,
        )
        status = self._font.render(
            f"Delivered {delivered}/{self._map.nb_drones}    "
            f"{'playing' if playing else 'paused'}    speed {speed:g}x",
            True,
            self.MUTED,
        )
        surface.blit(title, (24, 18))
        surface.blit(status, (25, 53))

    def _draw_links(self, surface: pygame.Surface) -> None:
        """Draw each shared connection and its capacity at map coordinates."""
        for connection in self._map.connections:
            first = self._positions[connection.zone_a.name]
            second = self._positions[connection.zone_b.name]
            width = min(6, 1 + connection.max_link_capacity)
            pygame.draw.line(
                surface,
                self.LINK,
                (round(first[0]), round(first[1])),
                (round(second[0]), round(second[1])),
                width,
            )
            midpoint = ((first[0] + second[0]) / 2, (first[1] + second[1]) / 2)
            label = self._small_font.render(
                f"link {connection.max_link_capacity}", True, self.MUTED
            )
            surface.blit(label, (midpoint[0] + 4, midpoint[1] + 4))

    def _draw_zones(self, surface: pygame.Surface) -> None:
        """Draw zone type, custom color, name, and unlimited/finite capacity."""
        for zone in self._map.zones:
            center = self._positions[zone.name]
            color = self._zone_color(zone)
            pygame.draw.circle(
                surface, color, (round(center[0]), round(center[1])), 24
            )
            if zone.name == self._map.end_zone.name:
                pygame.draw.circle(
                    surface,
                    (255, 100, 180),
                    (round(center[0]), round(center[1])),
                    28,
                    3,
                )
            capacity = self._map.capacity_of(zone)
            capacity_text = "∞" if capacity is None else str(capacity)
            name = self._font.render(zone.name, True, self.FOREGROUND)
            details = self._small_font.render(
                f"{zone.zone_type.value} · cap {capacity_text}", True, self.MUTED
            )
            surface.blit(name, (center[0] - name.get_width() / 2, center[1] + 29))
            surface.blit(
                details,
                (center[0] - details.get_width() / 2, center[1] + 49),
            )

    def _zone_color(self, zone: Zone) -> Color:
        """Resolve valid Pygame color names with informative type fallbacks."""
        if zone.color and zone.color != "rainbow":
            rgb = pygame.colordict.THECOLORS.get(zone.color.lower())
            if rgb is not None:
                return (rgb[0], rgb[1], rgb[2])
        if zone.name == self._map.start_zone.name:
            return (50, 190, 115)
        if zone.name == self._map.end_zone.name:
            return (150, 95, 220)
        colors: Dict[ZoneType, Color] = {
            ZoneType.NORMAL: (75, 135, 200),
            ZoneType.BLOCKED: (55, 58, 65),
            ZoneType.RESTRICTED: (205, 95, 65),
            ZoneType.PRIORITY: (225, 180, 55),
        }
        return colors[zone.zone_type]

    def _frame_positions(self, frame: TurnSnapshot) -> Dict[int, Point]:
        """Lay out waiting stacks and explicit restricted-transit groups."""
        zone_groups: DefaultDict[str, List[int]] = defaultdict(list)
        transit_groups: DefaultDict[Tuple[str, str], List[int]] = defaultdict(list)
        for identifier, view in frame.drones.items():
            if view.zone is not None:
                zone_groups[view.zone.name].append(identifier)
            elif view.transit is not None:
                transit_groups[view.transit.connection.endpoint_key].append(identifier)
        positions: Dict[int, Point] = {}
        for zone_name, identifiers in zone_groups.items():
            center = self._positions[zone_name]
            for index, identifier in enumerate(sorted(identifiers)):
                positions[identifier] = self._stack_offset(center, index)
        for identifiers in transit_groups.values():
            for index, identifier in enumerate(sorted(identifiers)):
                transit = frame.drones[identifier].transit
                if transit is None:
                    continue
                source = self._positions[transit.source.name]
                destination = self._positions[transit.destination.name]
                center = self._interpolate(source, destination, 0.55)
                positions[identifier] = self._stack_offset(center, index, radius=13.0)
        return positions

    @staticmethod
    def _stack_offset(center: Point, index: int, radius: float = 34.0) -> Point:
        """Spread co-located drones on a small deterministic circle."""
        if index == 0:
            return center
        angle = (index - 1) * (2.0 * math.pi / 8.0)
        ring = 1 + (index - 1) // 8
        return (
            center[0] + math.cos(angle) * radius * ring,
            center[1] + math.sin(angle) * radius * ring,
        )

    @staticmethod
    def _interpolate(first: Point, second: Point, amount: float) -> Point:
        """Linear interpolation used for normal moves and restricted arrivals."""
        return (
            first[0] + (second[0] - first[0]) * amount,
            first[1] + (second[1] - first[1]) * amount,
        )

    def _draw_controls(self, surface: pygame.Surface) -> None:
        """Render concise, discoverable keyboard controls."""
        controls = (
            "SPACE play/pause   →/N step   ← back   R restart   "
            "+/- speed   Q/ESC quit"
        )
        label = self._font.render(controls, True, self.MUTED)
        surface.blit(label, (24, self._height - 38))
