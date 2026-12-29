"""State and transitions for synchronized, turn-based replay playback."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(slots=True)
class ReplayController:
    """Own replay position and timing independently of a display backend."""

    frame_count: int
    frame_index: int = 0
    progress: float = 0.0
    playing: bool = False
    speed: float = 1.0

    def __post_init__(self) -> None:
        """Validate the timeline and initial playback state."""
        if self.frame_count <= 0:
            raise ValueError("frame_count must be positive")
        if not 0 <= self.frame_index < self.frame_count:
            raise ValueError("frame_index is outside the timeline")
        if not 0.0 <= self.progress <= 1.0:
            raise ValueError("progress must be between zero and one")
        if self.speed <= 0:
            raise ValueError("speed must be positive")

    def toggle_playback(self) -> None:
        """Toggle between playing and paused states."""
        self.playing = not self.playing

    def step_forward(self) -> None:
        """Complete the current transition, then advance on the next step."""
        self.playing = False
        if self.progress < 1.0:
            if self.frame_index == 0:
                self.frame_index = min(1, self.frame_count - 1)
            self.progress = 1.0
        else:
            self.frame_index = min(
                self.frame_index + 1, self.frame_count - 1
            )
            self.progress = 1.0

    def step_backward(self) -> None:
        """Move to the previous completed snapshot and pause."""
        self.playing = False
        self.frame_index = max(0, self.frame_index - 1)
        self.progress = 1.0

    def restart(self) -> None:
        """Return to the initial frame without changing the playing flag."""
        self.frame_index = 0
        self.progress = 0.0

    def increase_speed(self) -> None:
        """Double playback speed, capped at eight times normal speed."""
        self.speed = min(8.0, self.speed * 2.0)

    def decrease_speed(self) -> None:
        """Halve playback speed, capped at one quarter normal speed."""
        self.speed = max(0.25, self.speed / 2.0)

    def advance(self, elapsed: float) -> None:
        """Advance synchronized progress and move to the next turn at one.

        Playback time controls only the interval between snapshots. Every
        moving drone uses the same ``progress`` value for its interpolation.
        """
        if not self.playing:
            return
        self.progress += elapsed * self.speed
        if self.progress < 1.0:
            return
        if self.frame_index < self.frame_count - 1:
            self.frame_index += 1
            self.progress = 0.0
        else:
            self.progress = 1.0
            self.playing = False
