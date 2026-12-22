#!/usr/bin/env python3
"""Stationary gyro calibration between the raw IMU and the EKF."""

import logging
import math
import queue
from collections.abc import Callable
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from typing import final

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data

from robocell_sim.ros.implementations.clock.session import Session
from robocell_sim.ros.implementations.clock.timed import Timed
from robocell_sim.ros.implementations.imu.calibrated import (
    Calibrated,
    String,
)
from robocell_sim.ros.implementations.imu.interval import Interval
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.settings.declared import Declared
from robocell_sim.ros.interfaces.calibration import Calibration, Imu, JointState
from robocell_sim.ros.interfaces.settings import Settings

_MINIMUM = 2


@final
@dataclass(frozen=True)
class _Calibration:
    """Bind the stationary interval and its limits to the IMU output."""

    _node: Node
    _settings: Settings

    def __call__(self) -> Calibration:
        """Validate the calibration parameters before collecting samples."""
        limits = (
            self._settings.number("duration", 2.0),
            self._settings.whole("samples", 100),
            self._settings.number("deviation", 0.003),
        )
        thresholds = (
            self._settings.number("wheel_limit", 0.02),
            self._settings.number("timeout", 0.1),
        )
        names = (
            self._settings.text("left_joint", "wheel_left_joint"),
            self._settings.text("right_joint", "wheel_right_joint"),
        )
        if (
            not all(
                math.isfinite(value) and value > 0
                for value in (*limits, *thresholds)
            )
            or limits[1] < _MINIMUM
        ):
            error = (
                "Gyro calibration requires positive limits and "
                "at least two samples"
            )
            raise ValueError(error)
        status = self._node.create_publisher(
            String, "~/state", qos_profile_action_status_default
        )
        status.publish(String(data="calibrating"))
        return Calibrated(
            Timed(self._node),
            (limits, thresholds, names),
            (
                self._node.create_publisher(
                    Imu, "/imu/calibrated", qos_profile_sensor_data
                ),
                status,
                logging.getLogger("gyro"),
            ),
            Latest(((Interval(limits)(), "", -1, False),)),
        )


@final
@dataclass(frozen=True)
class _Samples:
    """Pair raw IMU readings with the latest wheel feedback."""

    _node: Node
    _readings: queue.SimpleQueue[Imu]
    _joints: queue.SimpleQueue[JointState]

    def __call__(
        self, calibration: Calibration, running: Callable[[], bool]
    ) -> None:
        """Process incoming measurements until shutdown."""
        self._node.create_subscription(
            Imu, "/imu", self._readings.put, qos_profile_sensor_data
        )
        self._node.create_subscription(
            JointState, "/joint_states", self._joints.put, 10
        )
        feedback = JointState()
        while running() and self._node.context.ok():
            rclpy.spin_once(self._node, timeout_sec=0.01)
            while not self._joints.empty():
                feedback = self._joints.get()
            while not self._readings.empty():
                calibration.read(self._readings.get(), feedback)


def main() -> None:
    """Calibrate the gyro while the node owns its ROS context."""
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
    with (
        suppress(KeyboardInterrupt, ExternalShutdownException),
        Session() as running,
        ExitStack() as resources,
    ):
        node = rclpy.create_node("gyro")
        resources.callback(node.destroy_node)
        calibration = _Calibration(node, Declared(node))()
        logging.getLogger("gyro").info(
            "Gyro calibration is waiting for a continuous stationary interval"
        )
        _Samples(node, queue.SimpleQueue(), queue.SimpleQueue())(
            calibration, running
        )


if __name__ == "__main__":
    main()
