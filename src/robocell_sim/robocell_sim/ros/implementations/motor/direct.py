"""ROS velocity commands applied to simulated wheel shafts."""

import math
import time
from collections import deque
from dataclasses import dataclass
from typing import final, override

from geometry_msgs.msg import Twist  # type: ignore[import-untyped]

from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.hardware.interfaces.shaft import Shaft
from robocell_sim.robot.interfaces.control import Command
from robocell_sim.robot.interfaces.kinematics import Kinematics

_TIMEOUT = 0.25


@final
@dataclass(frozen=True)
class Direct(Report):
    """Apply fresh body velocity commands with bounded wheel speeds."""

    _shafts: tuple[Shaft, Shaft]
    _drive: Kinematics
    _commands: deque[Command]

    def accept(self, message: Twist) -> None:
        self._commands.append(
            (message.linear.x, message.angular.z, time.monotonic())
        )

    @override
    def publish(self) -> None:
        left, right = self._shafts
        if left.paused() or right.paused():
            self._commands.clear()
        linear, angular, stamp = (
            self._commands[-1] if self._commands else (0.0, 0.0, -math.inf)
        )
        wheels = (0.0, 0.0)
        if time.monotonic() - stamp < _TIMEOUT and all(
            math.isfinite(value) for value in (linear, angular)
        ):
            wheels = self._drive.wheels(linear, angular)
        if not all(math.isfinite(value) for value in wheels):
            wheels = (0.0, 0.0)
        left.spin(wheels[0])
        right.spin(wheels[1])
