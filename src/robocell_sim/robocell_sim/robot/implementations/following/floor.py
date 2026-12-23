"""Connected free space on the workshop floor."""

from collections import deque
from collections.abc import Sequence
from dataclasses import dataclass
from math import inf
from typing import final, override

from robocell_sim.robot.interfaces.space import Cell, Space, Steps

_OCCUPIED = 65


@final
@dataclass(frozen=True)
class Floor(Space):
    """Trace paths and camera rays across one occupancy grid."""

    _cells: Sequence[int]
    _width: int
    _barrier: frozenset[int] = frozenset()

    @override
    def __contains__(self, point: Cell) -> bool:
        x, y = point
        return 0 <= x < self._width and 0 <= y < len(self._cells) // self._width

    @override
    def unknown(self, point: Cell) -> bool:
        return (
            point not in self
            or self._cells[point[1] * self._width + point[0]] < 0
        )

    @override
    def adjacent(self, index: int) -> tuple[int, ...]:
        x = index % self._width
        neighbors = []
        if x > 0:
            neighbors.append(index - 1)
        if x + 1 < self._width:
            neighbors.append(index + 1)
        if index >= self._width:
            neighbors.append(index - self._width)
        if index // self._width + 1 < len(self._cells) // self._width:
            neighbors.append(index + self._width)
        return tuple(neighbors)

    @override
    def reachable(
        self, start: Cell, limit: float = inf, *, frontiers: bool = False
    ) -> Steps:
        seen = {start[1] * self._width + start[0]} if start in self else set()
        queue = deque((index, 0) for index in seen)
        seen.update(self._barrier)
        while queue:
            index, steps = queue.popleft()
            neighbors = self.adjacent(index)
            if 0 <= self._cells[index] < _OCCUPIED and (
                not frontiers
                or any(self._cells[cell] < 0 for cell in neighbors)
            ):
                yield (index % self._width, index // self._width), steps
            for neighbor in [
                cell
                for cell in (neighbors if steps < limit else ())
                if cell not in seen and 0 <= self._cells[cell] < _OCCUPIED
            ]:
                seen.add(neighbor)
                queue.append((neighbor, steps + 1))

    @override
    def clear(self, start: Cell, end: Cell, *, known: bool = False) -> bool:
        dx, dy = end[0] - start[0], end[1] - start[1]
        steps = max(abs(dx), abs(dy), 1)
        for step in range(steps + 1):
            x = round(start[0] + dx * step / steps)
            y = round(start[1] + dy * step / steps)
            if (known and self.unknown((x, y))) or (
                (x, y) in self and self._cells[y * self._width + x] >= _OCCUPIED
            ):
                return False
        return True
