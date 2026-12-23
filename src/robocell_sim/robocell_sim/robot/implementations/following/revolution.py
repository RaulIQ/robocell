"""One physical turn within the original loss window."""

from dataclasses import dataclass
from math import isclose, remainder, tau
from typing import Protocol, Self, final, override

from robocell_sim.robot.implementations.detection.recent import OBSERVATION
from robocell_sim.robot.interfaces.predicting import Episode

SPEED = 1.0
ACCELERATION = 1.0
_DURATION = (tau / SPEED + SPEED / ACCELERATION) * 1_000_000_000


class _Turning(Protocol):
    """Measure physical progress and bound observation time."""

    def advance(self, stamp: int, yaw: float) -> Self: ...
    def possible(self, now: int, deadline: int) -> bool: ...
    def complete(self) -> bool: ...
    def expired(self, now: int, deadline: int) -> bool: ...
    def visible(self, stamp: int, now: int, owner: Episode) -> bool: ...


@final
@dataclass(frozen=True)
class Revolution(_Turning):
    """Accumulate signed yaw changes through wrap and retain the final angle."""

    _stamp: int
    _yaw: float
    _angle: float = 0.0
    _end: int = -1

    @override
    def advance(self, stamp: int, yaw: float) -> Self:
        """Ignore duplicate headings and count backtracking against progress."""
        if stamp <= self._stamp or self.complete():
            return self
        angle = self._angle + remainder(yaw - self._yaw, tau)
        end = stamp if angle >= tau or isclose(angle, tau) else -1
        return Revolution(stamp, yaw, angle, end)

    @override
    def complete(self) -> bool:
        """Require physical evidence for the entire sweep."""
        return self._end >= 0

    @override
    def possible(self, now: int, deadline: int) -> bool:
        """Budget cruise plus the two half-ramp losses at configured limits."""
        return deadline - now >= _DURATION and not self.expired(now, deadline)

    @override
    def expired(self, now: int, deadline: int) -> bool:
        """Allow one camera lifetime at rest within the original deadline."""
        return now >= deadline or now - self._stamp not in OBSERVATION

    @override
    def visible(self, stamp: int, now: int, owner: Episode) -> bool:
        """Keep only captures made during this loss and by the last angle."""
        return (
            owner[1] < stamp < owner[2]
            and not self.expired(now, owner[2])
            and now - stamp in OBSERVATION
            and (not self.complete() or stamp <= self._end)
        )
