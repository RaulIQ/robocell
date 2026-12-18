"""Wheel commands and encoder feedback for the simulator."""

import queue
from collections.abc import Iterator
from dataclasses import dataclass
from threading import Event
from typing import TYPE_CHECKING, Protocol, final, override

import mujoco
from rclpy.node import Node

from robocell_sim.hardware.implementations.motor.actuated import Actuated
from robocell_sim.hardware.interfaces.gyro import Gyro
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.robot.interfaces.kinematics import Kinematics
from robocell_sim.robot.interfaces.odometry import Odometry
from robocell_sim.ros.implementations.command.manual import Twist
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.motor.direct import Direct
from robocell_sim.ros.implementations.motor.measured import Measured
from robocell_sim.ros.implementations.wiring.geared import Geared
from robocell_sim.ros.implementations.wiring.wired import Wired

if TYPE_CHECKING:
    from robocell_sim.ros.messages import Header

_NAMES = ("wheel_left_joint", "wheel_right_joint")


class _Wheels(Protocol):
    """Wheel motion and coupled odometry."""

    def readings(
        self, resolution: int, gyro: Gyro, odometry: Odometry
    ) -> Iterator[tuple[tuple[int, int], Odometry]]:
        """Subscribe to the joint encoders."""
        ...


@final
@dataclass(frozen=True)
class Wheels(_Wheels):
    """Wheel instruments attached to the simulator node."""

    _node: Node

    def __call__(
        self, data: mujoco.MjData, pause: Event, drive: Kinematics
    ) -> tuple[Report, Report]:
        """Bind velocity commands and joint reports to both shafts."""
        shafts = (
            Actuated(data, "wheel_left", _NAMES[0], pause),
            Actuated(data, "wheel_right", _NAMES[1], pause),
        )
        direct = Direct(shafts, drive, Latest())
        self._node.create_subscription(Twist, "/cmd_vel", direct.accept, 1)
        return direct, Measured(shafts, _NAMES, Wired(self._node).joints())

    @override
    def readings(
        self, resolution: int, gyro: Gyro, odometry: Odometry
    ) -> Iterator[tuple[tuple[int, int], Odometry]]:
        """Integrate all pending encoder pairs before displaying the pose."""
        counts: queue.SimpleQueue[tuple[int, int, float, Header]] = (
            queue.SimpleQueue()
        )
        Geared(self._node, _NAMES, resolution, "odom").count(counts)
        return iter(_Readings(counts, gyro, odometry))


@final
@dataclass(frozen=True)
class _Readings:
    """Latest totals and integrated odometry on every simulation frame."""

    _counts: queue.SimpleQueue[tuple[int, int, float, "Header"]]
    _gyro: Gyro
    _odometry: Odometry

    def __iter__(self) -> Iterator[tuple[tuple[int, int], Odometry]]:
        """Drain new counts without forgetting the preceding reading."""
        encoders = (0, 0)
        odometry = self._odometry
        while True:
            while not self._counts.empty():
                left, right, _, _ = self._counts.get_nowait()
                encoders = (left, right)
                odometry = odometry.read(left, right, self._gyro.angle())
            yield encoders, odometry
