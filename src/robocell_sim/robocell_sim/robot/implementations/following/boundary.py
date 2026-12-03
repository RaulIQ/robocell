"""Reachable free-space boundaries toward an unknown navigation target."""

from collections import deque
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from math import dist
from typing import Protocol, final, override

Cell = tuple[int, int]
_OCCUPIED = 65


class _Selection(Protocol):
    """Select an intermediate cell toward a target."""

    def choose(self, robot: Cell, target: Cell) -> tuple[Cell, ...]:
        """Return at most one cell to offer as a goal."""
        ...


def walkable(cells: Sequence[int], index: int) -> bool:
    """Check whether a cell is known and safe for traversal."""
    return 0 <= cells[index] < _OCCUPIED


def adjacent(index: int, width: int, size: int) -> list[int]:
    """Return the four connected neighbors inside a flat grid."""
    x, y = index % width, index // width
    return [
        neighbor
        for neighbor, inside in (
            (index - 1, x > 0),
            (index + 1, x + 1 < width),
            (index - width, y > 0),
            (index + width, y + 1 < size // width),
        )
        if inside
    ]


def coordinate(index: int, width: int) -> Cell:
    """Convert a flat grid index back into cell coordinates."""
    return (index % width, index // width)


def inside(cells: Sequence[int], width: int, cell: Cell) -> bool:
    """Check whether cell coordinates lie inside a flat grid."""
    return 0 <= cell[0] < width and 0 <= cell[1] < len(cells) // width


def connected(
    cells: Sequence[int], width: int, robot: Cell, target: Cell,
    eligible: Callable[[Cell], bool],
) -> tuple[Cell, ...]:
    """Find a reachable approach or the nearest free cell bordering unknown space."""
    queue = deque([robot[1] * width + robot[0]])
    visited = set(queue)
    frontiers = []
    while queue:
        current = queue.popleft()
        neighbors = adjacent(current, width, len(cells))
        if walkable(cells, current):
            point = coordinate(current, width)
            if point == target:
                return (target,)
            if any(cells[neighbor] < 0 for neighbor in neighbors) and eligible(point):
                frontiers.append(point)
        for neighbor in neighbors:
            if neighbor not in visited and walkable(cells, neighbor):
                visited.add(neighbor)
                queue.append(neighbor)
    if inside(cells, width, target) and cells[target[1] * width + target[0]] >= 0:
        return ()
    return (min(frontiers, key=lambda point: dist(point, target)),) if frontiers else ()


@final
@dataclass(frozen=True)
class Boundary(_Selection):
    """Select the reachable frontier nearest to the requested target."""

    _cells: Sequence[int]
    _width: int
    _eligible: Callable[[Cell], bool] = lambda _: True

    @override
    def choose(self, robot: Cell, target: Cell) -> tuple[Cell, ...]:
        """Keep a known target or search connected free cells for a frontier."""
        if self._width <= 0 or len(self._cells) % self._width:
            error = "Boundary requires a rectangular nonempty grid"
            raise ValueError(error)
        if not inside(self._cells, self._width, robot):
            return ()
        return connected(self._cells, self._width, robot, target, self._eligible)
