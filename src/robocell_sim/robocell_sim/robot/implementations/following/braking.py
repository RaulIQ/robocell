"""Forward clearance for the simulated Waffle Pi during predictive travel."""

from dataclasses import dataclass
from math import ceil, hypot, sqrt
from typing import Protocol, final, override

from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.interfaces.recovering import Snapshot
from robocell_sim.robot.interfaces.space import Cell

_FRONT = 0.134
_SIDE = 0.141
_PADDING = 0.01
_BRAKING = 0.085
_BUDGET = 12_000


class _Braking(Protocol):
    """Check occupied cells in the current base frame."""

    def __call__(self) -> bool: ...
    def overlaps(self, point: Cell, margin: float) -> bool: ...


@final
@dataclass(frozen=True)
class Braking(_Braking):
    """Keep enough space ahead for a full-speed cancellation on every tick."""

    _mapping: Snapshot
    _release: float

    @override
    def __call__(self) -> bool:
        scene, robot, _ = self._mapping
        (cells, width, spacing, _), (_, _, cell, _), _ = scene
        margin = _PADDING + self._release + spacing / sqrt(2)
        radius = ceil(
            hypot(_FRONT + _BRAKING + margin, _SIDE + margin) / spacing
        )
        if (2 * radius + 1) ** 2 > _BUDGET:
            return True
        x, y = cell(robot)
        floor = Floor(cells, width)
        return any(
            self.overlaps((col, row), margin)
            for row in range(
                max(y - radius, 0), min(y + radius + 1, len(cells) // width)
            )
            for col in range(max(x - radius, 0), min(x + radius + 1, width))
            if not floor.clear((col, row), (col, row))
        )

    @override
    def overlaps(self, point: Cell, margin: float) -> bool:
        scene, _, base = self._mapping
        _, _, spacing, (x, y) = scene[0]
        ahead, side = base(
            (x + (point[0] + 0.5) * spacing, y + (point[1] + 0.5) * spacing)
        )
        return (
            -self._release <= ahead <= _FRONT + _BRAKING + margin
            and abs(side) <= _SIDE + margin
        )
