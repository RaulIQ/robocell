"""Age limits for observations on a robot's clock."""

from dataclasses import dataclass
from typing import final

from robocell_sim.robot.interfaces.clock import Clock

OBSERVATION = range(-10_000_000, 500_000_001)
GOAL_LIMIT = 1_000_000_000 - 1


@final
@dataclass(frozen=True)
class Recent:
    """Accept acquisition timestamps within a bounded age in nanoseconds."""

    _clock: Clock
    _limit: int = OBSERVATION[-1]
    _skew: int = -OBSERVATION.start

    def __call__(self, stamp: int) -> bool:
        """Check that the observation is recent within the clock skew."""
        return -self._skew <= self._clock.now() - stamp <= self._limit
