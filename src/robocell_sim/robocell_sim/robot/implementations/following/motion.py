"""Recent motion of the observed marker in odometry."""

from dataclasses import dataclass
from math import dist, hypot, isfinite
from typing import final, override

from robocell_sim.robot.implementations.detection.recent import OBSERVATION
from robocell_sim.robot.interfaces.estimating import Estimate, Estimating
from robocell_sim.robot.interfaces.searching import History, Point

_MIN_CAPTURES = 3
_MIN_SPAN = 250_000_000
_MIN_TRAVEL = 0.1
_MAX_ERROR = 0.03


@final
@dataclass(frozen=True)
class Motion(Estimating):
    """Estimate target velocity without extending the observed trail."""

    _history: History

    @override
    def __call__(self) -> Estimate:
        valid = tuple(
            (stamp, point)
            for stamp, point in self._history
            if stamp >= 0 and all(map(isfinite, point))
        )
        if not valid:
            return ()
        velocity = self.velocity() if valid == self._history else (0.0, 0.0)
        return *valid[-1], velocity, velocity != (0.0, 0.0)

    @override
    def recent(self) -> History:
        for index in reversed(range(len(self._history) - 1)):
            stamp, point = self._history[index]
            if not 0 < self._history[index + 1][0] - stamp <= OBSERVATION[-1]:
                break
            end, last = self._history[-1]
            if (
                len(self._history) - index >= _MIN_CAPTURES
                and end - stamp >= _MIN_SPAN
                and dist(point, last) >= _MIN_TRAVEL
            ):
                return self._history[index:]
        return ()

    @override
    def velocity(self) -> Point:
        samples = self.recent()
        if not samples:
            return 0.0, 0.0
        stamp, (x, y) = samples[-1]
        offsets = tuple(
            ((stamp - time) / 1e9, x - px, y - py) for time, (px, py) in samples
        )
        scale = sum(t * t for t, _, _ in offsets)
        vx = sum(t * dx for t, dx, _ in offsets) / scale
        vy = sum(t * dy for t, _, dy in offsets) / scale
        reliable = all(
            hypot(dx - vx * t, dy - vy * t) <= _MAX_ERROR
            for t, dx, dy in offsets
        )
        return (vx, vy) if reliable else (0.0, 0.0)
