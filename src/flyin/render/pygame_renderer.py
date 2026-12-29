"""Interactive and headless Pygame visualization of verified schedules."""

from __future__ import annotations

import math
import os
import sys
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
from .replay_controller import ReplayController  # noqa: E402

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
    CONTRAST_BACKGROUND: Color = (0, 0, 0)
    CONTRAST_FOREGROUND: Color = (255, 255, 255)
    CONTRAST_MUTED: Color = (220, 220, 220)
    CONTRAST_LINK: Color = (180, 180, 180)
    CONTRAST_DRONE: Color = (255, 255, 255)
    CONTRAST_TRANSIT: Color = (255, 225, 0)

    def __init__(
        self,
        map_data: Map,
        schedule: Schedule,
        width: int = 1200,
        height: int = 800,
        high_contrast: bool = False,
    ) -> None:
        """Validate the schedule and prepare geometry without opening a window."""
        if width < 640 or height < 480:
            raise ValueError("visualization dimensions must be at least 640x480")
        self._map = map_data
        self._schedule = schedule
        self._frames = ScheduleValidator(map_data).replay(schedule)
        self._width = width
        self._height = height
        self._windowed_size = (width, height)
        self._fullscreen = False
        self._high_contrast = high_contrast
        self._apply_palette()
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

    @property
    def high_contrast(self) -> bool:
        """Return whether the high-contrast interface palette is active."""
        return self._high_contrast

    @property
    def fullscreen(self) -> bool:
        """Return the most recently applied display mode."""
        return self._fullscreen

    def toggle_high_contrast(self) -> None:
        """Toggle interface colors without changing custom zone semantics."""
        self._high_contrast = not self._high_contrast
        self._apply_palette()

    def _apply_palette(self) -> None:
        """Apply only interface colors; zone colors retain their fallbacks."""
        palette = type(self)
        contrast = self._high_contrast
        self.BACKGROUND = (
            palette.CONTRAST_BACKGROUND if contrast else palette.BACKGROUND
        )
        self.FOREGROUND = (
            palette.CONTRAST_FOREGROUND if contrast else palette.FOREGROUND
        )
        self.MUTED = palette.CONTRAST_MUTED if contrast else palette.MUTED
        self.LINK = palette.CONTRAST_LINK if contrast else palette.LINK
        self.DRONE = palette.CONTRAST_DRONE if contrast else palette.DRONE
        self.TRANSIT = (
            palette.CONTRAST_TRANSIT if contrast else palette.TRANSIT
        )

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
        """Open one interactive window and process replay/search controls."""
        pygame.display.init()
        try:
            screen = pygame.display.set_mode(
                (self._width, self._height), pygame.RESIZABLE
            )
            pygame.display.set_caption("Fly-in — coordinated drone replay")
            clock = pygame.time.Clock()
            controller = ReplayController(self.frame_count)
            running = True
            while running:
                elapsed = clock.tick(60) / 1000.0
                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        running = False
                    elif event.type == pygame.VIDEORESIZE:
                        screen = self._resize_display(screen, event.size)
                    elif event.type == pygame.KEYDOWN:
                        if event.key in (pygame.K_ESCAPE, pygame.K_q):
                            running = False
                        elif event.key == pygame.K_F11:
                            screen = self._toggle_fullscreen(screen)
                        elif event.key == pygame.K_F2:
                            self.toggle_high_contrast()
                        elif event.key == pygame.K_SPACE:
                            controller.toggle_playback()
                        elif event.key in (pygame.K_RIGHT, pygame.K_n):
                            controller.step_forward()
                        elif event.key == pygame.K_LEFT:
                            controller.step_backward()
                        elif event.key in (pygame.K_r, pygame.K_HOME):
                            controller.restart()
                        elif event.key in (
                            pygame.K_EQUALS,
                            pygame.K_PLUS,
                            pygame.K_KP_PLUS,
                        ):
                            controller.increase_speed()
                        elif event.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                            controller.decrease_speed()
                controller.advance(elapsed)
                self.draw(
                    screen,
                    controller.frame_index,
                    controller.progress,
                    controller.playing,
                    controller.speed,
                )
                pygame.display.flip()
        finally:
            pygame.display.quit()

    def _resize_display(
        self, screen: pygame.Surface, size: Tuple[int, int]
    ) -> pygame.Surface:
        """Apply VIDEORESIZE atomically and retain the old surface on failure."""
        flags = pygame.RESIZABLE
        if self._fullscreen:
            flags |= pygame.FULLSCREEN
        try:
            resized = pygame.display.set_mode(size, flags)
        except pygame.error as exc:
            self._display_warning("resize", exc)
            return screen
        self._update_layout(size)
        if not self._fullscreen:
            self._windowed_size = (self._width, self._height)
        return resized

    def _toggle_fullscreen(self, screen: pygame.Surface) -> pygame.Surface:
        """Toggle fullscreen in the same event loop, preserving graph geometry."""
        entering = not self._fullscreen
        if entering:
            self._windowed_size = (self._width, self._height)
        size = (0, 0) if entering else self._windowed_size
        flags = pygame.RESIZABLE | (pygame.FULLSCREEN if entering else 0)
        try:
            changed = pygame.display.set_mode(size, flags)
        except pygame.error as exc:
            self._display_warning("fullscreen toggle", exc)
            return screen
        self._fullscreen = entering
        applied_size = changed.get_size() if entering else size
        self._update_layout(applied_size)
        return changed

    def _update_layout(self, size: Tuple[int, int]) -> None:
        """Recompute every zone center for a newly applied display size."""
        self._width, self._height = size
        self._positions = self._scale_positions()

    @staticmethod
    def _display_warning(action: str, error: pygame.error) -> None:
        """Keep SDL diagnostics off protocol stdout and continue the replay."""
        print(f"visualization warning: {action} failed: {error}", file=sys.stderr)

    def _scale_positions(self) -> Dict[str, Point]:
        """Scale coordinates and spread duplicates within safe margins."""
        xs = [zone.x for zone in self._map.zones]
        ys = [zone.y for zone in self._map.zones]
        minimum_x, maximum_x = min(xs), max(xs)
        minimum_y, maximum_y = min(ys), max(ys)
        map_width = self._width
        margin_x = min(90.0, max(8.0, map_width * 0.08))
        margin_top = min(105.0, max(24.0, self._height * 0.15))
        margin_bottom = min(125.0, max(24.0, self._height * 0.15))
        available_width = max(1.0, map_width - 2 * margin_x)
        available_height = max(
            1.0, self._height - margin_top - margin_bottom
        )
        span_x = max(1, maximum_x - minimum_x)
        span_y = max(1, maximum_y - minimum_y)
        scale = min(available_width / span_x, available_height / span_y)
        used_width = (maximum_x - minimum_x) * scale
        used_height = (maximum_y - minimum_y) * scale
        left = margin_x + (available_width - used_width) / 2.0
        top = margin_top + (available_height - used_height) / 2.0

        groups: DefaultDict[Tuple[int, int], List[Zone]] = defaultdict(list)
        for zone in self._map.zones:
            groups[(zone.x, zone.y)].append(zone)
        positions: Dict[str, Point] = {}
        for (x, y), zones in groups.items():
            center = (
                left + (x - minimum_x) * scale,
                top + (maximum_y - y) * scale,
            )
            for index, zone in enumerate(
                sorted(zones, key=lambda candidate: candidate.name)
            ):
                positions[zone.name] = self._spread_position(
                    center, index, len(zones)
                )
        return positions

    def _spread_position(self, center: Point, index: int, count: int) -> Point:
        """Separate coincident zones deterministically without leaving the window."""
        if count <= 1:
            return self._clamp_to_window(center)
        ring = 1 + index // 8
        radius = min(
            32.0, max(8.0, min(self._width, self._height) * 0.06)
        )
        angle = -math.pi / 2 + index * (2 * math.pi / min(count, 8))
        spread = (
            center[0] + math.cos(angle) * radius * ring,
            center[1] + math.sin(angle) * radius * ring,
        )
        return self._clamp_to_window(spread)

    def _clamp_to_window(self, point: Point) -> Point:
        """Keep a zone center inside the current window when space permits."""
        padding = 24.0
        map_width = self._width
        if map_width >= 2 * padding:
            x = min(max(point[0], padding), map_width - padding)
        else:
            x = map_width / 2.0
        if self._height >= 2 * padding:
            y = min(max(point[1], padding), self._height - padding)
        else:
            y = self._height / 2.0
        return x, y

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
        """Render concise, discoverable replay and display keyboard controls."""
        replay = (
            "SPACE play/pause   →/N step   ← back   R restart   +/- speed"
        )
        display = "F2 contrast   F11 fullscreen   PgUp/PgDn search   Q/ESC quit"
        replay_label = self._small_font.render(replay, True, self.MUTED)
        display_label = self._small_font.render(display, True, self.MUTED)
        surface.blit(replay_label, (24, self._height - 54))
        surface.blit(display_label, (24, self._height - 31))
