"""Outlet for IMU measurements in ROS 2."""

from typing import Protocol

from robocell_sim.ros.interfaces.topic import Topic


class Outlet(Protocol):
    """Outlet that opens the ROS topic for raw IMU readings.
    """

    def imu(self) -> Topic:
        """Topic of the angular rates and the accelerations of the board."""
        ...
