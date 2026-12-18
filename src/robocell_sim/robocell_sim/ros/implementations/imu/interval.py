"""Stationary gyro calibration intervals."""

from dataclasses import dataclass
from typing import final

from robocell_sim.robot.implementations.imu.averaged import Averaged
from robocell_sim.robot.implementations.imu.zeroed import Zeroed
from robocell_sim.robot.interfaces.zero import Zero


@final
@dataclass(frozen=True)
class Interval:
    """Start an empty sample window under the specified motion limits."""

    _limits: tuple[float, int, float]

    def __call__(self) -> Zero:
        """Create the initial state of a stationary calibration interval."""
        return Zeroed(
            self._limits, (0.0, 0.0), Averaged((0, (0.0,) * 3, (0.0,) * 3))
        )
