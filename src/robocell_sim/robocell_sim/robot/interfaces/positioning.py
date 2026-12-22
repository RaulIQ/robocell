"""Selection of a reachable camera position."""

from collections.abc import Callable
from typing import Protocol

from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.robot.interfaces.space import Cell, Space, Steps

Projection = Callable[[float, float], Cell]
Goals = tuple[Cell, Cell]


class Positioning(Protocol):
    """Choose a viewpoint along the continuation of an observed track."""

    def choose(
        self, robot: Cell, last: Cell, *, direction: Point
    ) -> tuple[Cell, ...]:
        """Offer a viewpoint or a reachable frontier."""
        ...

    def eligible(self, point: Cell) -> bool:
        """Check separation from previously rejected positions."""
        ...

    def candidates(self, floor: Space, robot: Cell, goals: Goals) -> Steps:
        """Visit reachable viewpoints near the intended approach."""
        ...

    def select(
        self, floor: Space, robot: Cell, project: Projection
    ) -> tuple[Cell, ...]:
        """Rank viewpoints by travel time and corridor visibility."""
        ...

    def fallback(
        self, floor: Space, robot: Cell, goals: Goals
    ) -> tuple[Cell, ...]:
        """Approach the first unmapped goal through connected free space."""
        ...
