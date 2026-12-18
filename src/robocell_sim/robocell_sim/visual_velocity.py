"""Validate visual motion and adjust confidence in slipping wheels."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import isfinite
from typing import Protocol, Self, final, override

_LIFETIME = 0.65
_INLIERS = 20
_SPEED = 0.6
_VARIANCE = 0.005
_TRAVEL = 0.1
_TURN = 0.2
_STOPS = 2
_SKEW = 0.05


class _Motion(Protocol):
    """Velocity evidence for detecting wheel slip."""

    def trusted(self, age: float, inliers: int, *, lost: bool) -> bool: ...
    def stopped(self, visual: Self, *, noisy: bool = False) -> bool: ...
    def age(self, now: Self) -> float: ...
    def slip(
        self, history: Sequence[Self], evidence: Sequence[Self]
    ) -> tuple[Self, ...]: ...
    def variance(self, evidence: Sequence[Self]) -> float: ...


@final
@dataclass(frozen=True)
class Velocity(_Motion):
    """Longitudinal and angular motion measured at one sensor timestamp."""

    _stamp: float
    _forward: float
    _yaw: float
    _variance: float

    @override
    def trusted(self, age: float, inliers: int, *, lost: bool) -> bool:
        """Accept recent bounded motion after successful registration."""
        return (
            0 <= age <= _LIFETIME
            and not lost
            and inliers >= _INLIERS
            and isfinite(self._forward)
            and abs(self._forward) <= _SPEED
            and isfinite(self._yaw)
            and 0 < self._variance <= _VARIANCE
        )

    @override
    def stopped(self, visual: Self, *, noisy: bool = False) -> bool:
        """Detect wheel travel without corresponding visual motion."""
        limit = self._forward / 2 if noisy else 0.04
        return (
            self._forward >= _TRAVEL
            and abs(self._yaw) < _TURN
            and abs(visual._forward) < limit
            and abs(visual._yaw) < _TURN
        )

    @override
    def age(self, now: Self) -> float:
        """Measure the sample age on the sensor clock."""
        return now._stamp - self._stamp

    @override
    def slip(
        self, history: Sequence[Self], evidence: Sequence[Self]
    ) -> tuple[Self, ...]:
        """Pair a capture with the last wheel sample and retain stops."""
        wheels = [sample for sample in history if sample.age(self) >= 0]
        if not wheels or wheels[-1].age(self) >= _SKEW:
            return ()
        wheel = wheels[-1]
        recent = tuple(
            item for item in evidence if 0 <= item.age(self) <= _LIFETIME
        )
        stops: tuple[Self, ...] = ()
        if wheel.stopped(self):
            stops = (*recent[-1:], self)
        elif _Stops(recent)(wheel) and wheel.stopped(self, noisy=True):
            stops = recent
        return stops

    @override
    def variance(self, evidence: Sequence[Self]) -> float:
        """Restore wheel weight as soon as recent slip evidence expires."""
        if _Stops(evidence)(self):
            return max(self._variance, 1.0)
        return self._variance


@final
@dataclass(frozen=True)
class _Stops:
    """Consecutive stationary observations at the latest wheel time."""

    _evidence: Sequence[Velocity]

    def __call__(self, wheel: Velocity) -> bool:
        """Require two stops that still describe the current motion."""
        return len(self._evidence) == _STOPS and all(
            0 <= visual.age(wheel) <= _LIFETIME and wheel.stopped(visual)
            for visual in self._evidence
        )
