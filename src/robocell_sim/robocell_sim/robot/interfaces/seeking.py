"""An operator request and its search on the observed track."""

from collections.abc import Callable
from typing import Literal, Protocol, Self

from robocell_sim.robot.interfaces.searching import Point, Track

View = tuple[Point, float, str]
Projection = tuple[Point, Point, Callable[[tuple[Point, ...]], View]]
Locate = Callable[[Point, Point], Projection]
Action = (
    tuple[Literal["wait", "follow"]]
    | tuple[Literal["viewpoint"], View]
    | tuple[Literal["predict"], bytes, Track]
    | tuple[Literal["expire"], bytes, int]
)


class Seeking(Protocol):
    """Choose one viewpoint at a time until the request ends."""

    def enable(self, request: bytes, cutoff: int) -> Self:
        """Accept a new request or withdraw the previous one."""
        ...

    def remember(
        self, stamp: int, point: Point, *, strict: bool = False
    ) -> Self:
        """Record a newer sighting for this or the next request."""
        ...

    def reject(self, stamp: int, point: Point) -> Self:
        """Retire the matching attempt without changing the deadline."""
        ...

    def advance(
        self,
        now: int,
        distance: float,
        locate: Locate,
        *,
        mapped: bool | Literal["predictive"],
    ) -> tuple[Self, Action]:
        """Decide whether to follow, wait, publish a viewpoint or expire."""
        ...

    def approach(
        self, distance: float, target: Point, robot: Point
    ) -> tuple[Point, str]:
        """Choose the observed route or approach the target directly."""
        ...
