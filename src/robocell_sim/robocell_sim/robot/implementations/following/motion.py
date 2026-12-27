"""Recent motion of the observed marker in odometry."""

from dataclasses import dataclass
from itertools import pairwise
from math import dist, hypot, isfinite
from statistics import fmean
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
    def continuous(self) -> History:
        start = 0
        for index in reversed(range(1, len(self._history))):
            gap = self._history[index][0] - self._history[index - 1][0]
            if not 0 < gap <= OBSERVATION[-1]:
                start = index
                break
        return self._history[start:]

    @override
    def recent(self) -> History:
        history = self.continuous()
        for index in reversed(range(len(history) - 1)):
            stamp, point = history[index]
            end, last = history[-1]
            if (
                len(history) - index >= _MIN_CAPTURES
                and end - stamp >= _MIN_SPAN
                and dist(point, last) >= _MIN_TRAVEL
            ):
                return history[index:]
        return ()

    @override
    def velocity(self) -> Point:
        samples = self.recent()
        if not samples:
            return 0.0, 0.0
        velocity = _Fit(samples)()
        if not any(velocity):
            end = self._history[-1][0]
            _, index = max(
                (dist(previous, current), i)
                for i, ((_, previous), (time, current)) in enumerate(
                    pairwise(self._history), 1
                )
                if end - time <= OBSERVATION[-1]
            )
            previous = _Fit(Motion(self._history[:index]).recent())()
            if _Shift(self._history[index - 1 :], previous)():
                velocity = previous
        return velocity


@final
@dataclass(frozen=True)
class _Fit:
    """Fit a constant velocity anchored to the last observed position."""

    _samples: History

    def __call__(self) -> Point:
        """Reject a fit that contradicts an individual capture."""
        if not self._samples:
            return 0.0, 0.0
        stamp, (x, y) = self._samples[-1]
        offsets = tuple(
            ((stamp - time) / 1e9, x - px, y - py)
            for time, (px, py) in self._samples
        )
        scale = sum(t * t for t, _, _ in offsets)
        vx = sum(t * dx for t, dx, _ in offsets) / scale
        vy = sum(t * dy for t, _, dy in offsets) / scale
        reliable = all(
            hypot(dx - vx * t, dy - vy * t) <= _MAX_ERROR
            for t, dx, dy in offsets
        )
        return (vx, vy) if reliable else (0.0, 0.0)


@final
@dataclass(frozen=True)
class _Shift:
    """Check whether motion continues after one abrupt observation offset."""

    _samples: History
    _velocity: Point

    def __call__(self) -> bool:
        """Require distinct forward travel around a persistent offset."""
        (start, (x, y)), (stamp, anchor) = self._samples[:2]
        vx, vy = self._velocity
        offsets = tuple(
            (
                px - x - vx * ((time - start) / 1e9),
                py - y - vy * ((time - start) / 1e9),
            )
            for time, (px, py) in self._samples[1:]
        )
        if not all(
            _MAX_ERROR < hypot(*point) < _MIN_TRAVEL for point in offsets
        ):
            return False
        shift = tuple(map(fmean, zip(*offsets, strict=True)))
        steps = (
            (bx - ax, by - ay)
            for (_, (ax, ay)), (_, (bx, by)) in pairwise(self._samples[1:])
        )
        return (
            0 < stamp - start < _MIN_SPAN
            and 0 < self._samples[-1][0] - stamp <= OBSERVATION[-1]
            and dist(anchor, self._samples[-1][1]) > _MAX_ERROR
            and all(dist(shift, point) <= _MAX_ERROR for point in offsets)
            and all(
                dist(a, b) <= _MAX_ERROR
                and dist(a, b) < hypot(dx, dy)
                and dx * vx + dy * vy > abs(dy * vx - dx * vy)
                for (a, b), (dx, dy) in zip(
                    pairwise(offsets), steps, strict=True
                )
            )
        )
