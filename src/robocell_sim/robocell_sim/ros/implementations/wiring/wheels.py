"""Wheel commands and encoder feedback for the simulator."""

import queue
from collections import deque
from collections.abc import Callable
from threading import Event
from typing import TYPE_CHECKING

import mujoco
from rclpy.node import Node

from robocell_sim.hardware.implementations.motor.actuated import Actuated
from robocell_sim.hardware.interfaces.gyro import Gyro
from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.robot.interfaces.kinematics import Kinematics
from robocell_sim.robot.interfaces.odometry import Odometry
from robocell_sim.ros.implementations.command.manual import Twist
from robocell_sim.ros.implementations.motor.direct import Direct
from robocell_sim.ros.implementations.motor.measured import Measured
from robocell_sim.ros.implementations.wiring.geared import Geared
from robocell_sim.ros.implementations.wiring.wired import Wired

if TYPE_CHECKING:
    from robocell_sim.ros.messages import Header

_NAMES = ("wheel_left_joint", "wheel_right_joint")


def wheels(
    node: Node,
    data: mujoco.MjData,
    pause: Event,
    drive: Kinematics,
) -> tuple[Report, Report]:
    """Bind velocity commands and joint reports to the same pair of shafts."""
    shafts = (
        Actuated(data, "wheel_left", _NAMES[0], pause),
        Actuated(data, "wheel_right", _NAMES[1], pause),
    )
    direct = Direct(shafts, drive, deque(maxlen=1))
    node.create_subscription(Twist, "/cmd_vel", direct.accept, 1)
    return direct, Measured(shafts, _NAMES, Wired(node).joints())


def readings(
    node: Node, resolution: int, gyro: Gyro, odometry: Odometry
) -> Callable[[], tuple[tuple[int, int], Odometry]]:
    """Integrate all pending encoder pairs before displaying the next pose."""
    counts: queue.SimpleQueue[tuple[int, int, float, Header]] = (
        queue.SimpleQueue()
    )
    Geared(node, _NAMES, resolution, "odom").count(counts)
    encoders = (0, 0)

    def read() -> tuple[tuple[int, int], Odometry]:
        nonlocal odometry, encoders
        while not counts.empty():
            left, right, _, _ = counts.get_nowait()
            encoders = (left, right)
            odometry = odometry.read(left, right, gyro.angle())
        return encoders, odometry

    return read
