"""The simulated cube as a Nav2 goal source."""

import math
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import final, override

from rclpy.publisher import Publisher
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose_stamped  # type: ignore[import-untyped]  # Jazzy ships this module without typing information
from tf2_ros import Buffer, TransformException  # type: ignore[import-untyped]  # Jazzy ships this module without typing information

from robocell_sim.hardware.interfaces.prop import Prop
from robocell_sim.ros.implementations.command.manual import Twist
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.pose.cube import Cube
from robocell_sim.ros.interfaces.target import Goal
from robocell_sim.ros.messages import PoseStamped

_TIMEOUT = 0.25


@final
@dataclass(frozen=True)
class Target(Goal):
    """Move the cube from fresh commands and publish its pose."""

    _cube: Prop
    _origin: tuple[float, float, float]
    _output: tuple[
        Buffer,
        str,
        Publisher,
        Callable[[Cube, tuple[float, float, float], float], None],
    ]
    _intent: Latest[tuple[float, float, float]]

    @override
    def accept(self, message: Twist) -> None:
        """Keep the latest bounded cube command with its arrival time."""
        linear, angular = message.linear.x, message.angular.z
        if math.isfinite(linear) and math.isfinite(angular):
            self._intent.write(
                (
                    max(-0.26, min(0.26, linear)),
                    max(-1.8, min(1.8, angular)),
                    time.monotonic(),
                )
            )

    @override
    def advance(self, elapsed: float) -> None:
        """Move on the simulation clock while commands remain fresh."""
        if commands := self._intent.read():
            linear, angular, moment = commands[-1]
            if time.monotonic() - moment < _TIMEOUT:
                self._cube.move((linear, angular), elapsed)

    @override
    def publish(self, moment: float, robot: tuple[float, float, float]) -> None:
        """Publish the test target without requiring SLAM in odometry mode."""
        display = self._output[-1]
        cube = Cube(self._cube.pose())
        display(cube, robot, moment)
        goal = cube.pose(self._origin)
        self.send(goal, moment)

    @override
    def send(self, goal: PoseStamped, moment: float) -> None:
        """Transform the goal into the selected navigation frame."""
        buffer, frame, topic, _ = self._output
        if frame != "odom":
            try:
                goal = do_transform_pose_stamped(
                    goal, buffer.lookup_transform(frame, "odom", Time())
                )
            except TransformException:
                return
        goal.header.stamp = Time(nanoseconds=round(moment * 1e9)).to_msg()
        topic.publish(goal)
