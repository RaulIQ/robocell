"""Decisions for a lost target in simulation time."""

from typing import Literal, Protocol, Self

Point = tuple[float, float]
History = tuple[tuple[int, Point], ...]
Trail = tuple[Point, ...]
Rejected = tuple[Point, ...]
Track = tuple[History, Trail, Rejected]
Decision = Literal["wait", "follow", "viewpoint", "expire"]


class Searching(Protocol):
    """Preserve the observed track and deadline across viewpoint attempts."""

    def remember(self, stamp: int, point: Point) -> Self:
        """Resume following from a newer target observation."""
        ...

    def reject(self, stamp: int, point: Point) -> Self:
        """Exclude an inspected or blocked position for this loss."""
        ...

    def advance(self, now: int, *, mapped: bool) -> tuple[Self, Decision]:
        """Decide the next action at the given simulation time."""
        ...

    def stop(self) -> Self:
        """Discard the current session."""
        ...

    def track(self) -> Track:
        """Supply history, trail and rejected viewpoints for planning."""
        ...
