"""Motion and visibility on a discrete map."""

from collections.abc import Iterator
from math import inf
from typing import Protocol

Cell = tuple[int, int]
Steps = Iterator[tuple[Cell, int]]


class Space(Protocol):
    """Describe the free space around a robot."""

    def __contains__(self, point: Cell) -> bool:
        """Check the extent of the map."""
        ...

    def unknown(self, point: Cell) -> bool:
        """Identify unseen positions including those outside the map."""
        ...

    def adjacent(self, index: int) -> tuple[int, ...]:
        """Enumerate the four connected neighbors in walking order."""
        ...

    def reachable(
        self, start: Cell, limit: float = inf, *, frontiers: bool = False
    ) -> Steps:
        """Walk free cells by distance, optionally yielding only frontiers."""
        ...

    def clear(self, start: Cell, end: Cell, *, known: bool = False) -> bool:
        """Check whether the camera ray avoids known obstacles."""
        ...
