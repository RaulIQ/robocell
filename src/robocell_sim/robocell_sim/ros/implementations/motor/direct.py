"""ROS velocity commands applied to simulated wheel shafts."""

import math
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol, final, override

from geometry_msgs.msg import Twist

from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.hardware.interfaces.shaft import Shaft
from robocell_sim.robot.interfaces.control import Command
from robocell_sim.robot.interfaces.kinematics import Kinematics
from robocell_sim.ros.implementations.latest import Latest

_TIMEOUT = 0.25


class _Motor(Report, Protocol):
    """React to commands on the next physics step."""

    def accept(self, message: Twist) -> None: ...
    def speeds(self) -> tuple[float, float]: ...


@final
@dataclass(frozen=True)
class Direct(_Motor):
    """Apply fresh body velocity commands with bounded wheel speeds."""

    _shafts: tuple[Shaft, Shaft]
    _drive: Kinematics
    _commands: Latest[Command]
    _clock: Callable[[], float] = time.monotonic

    @override
    def accept(self, message: Twist) -> None:
        """Record a velocity request on the drive clock."""
        self._commands.write(
            (message.linear.x, message.angular.z, self._clock())
        )

    @override
    def publish(self) -> None:
        left, right = self._shafts
        if left.paused() or right.paused():
            self._commands.clear()
        speeds = self.speeds()
        left.spin(speeds[0])
        right.spin(speeds[1])

    @override
    def speeds(self) -> tuple[float, float]:
        """Stop both shafts on a stale or invalid command."""
        linear, angular, stamp = next(
            iter(self._commands.read()), (0.0, 0.0, -math.inf)
        )
        wheels = (0.0, 0.0)
        if self._clock() - stamp < _TIMEOUT and all(
            math.isfinite(value) for value in (linear, angular)
        ):
            wheels = self._drive.wheels(linear, angular)
        if not all(math.isfinite(value) for value in wheels):
            wheels = (0.0, 0.0)
        return wheels
