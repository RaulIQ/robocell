#!/usr/bin/env python3
"""Supply reliable visual velocity and adaptive wheel covariance to the EKF."""

from collections.abc import Callable, Mapping
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from typing import Protocol, TypeVar, final, override

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import try_shutdown
from rtabmap_msgs.msg import OdomInfo

from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.messages import Odometry
from robocell_sim.visual_velocity import Velocity

_LIMIT = 16
_Message = TypeVar("_Message")
_Output = Callable[[Odometry], None]
_History = tuple[Velocity, ...]


class _Relay(Protocol):
    """Match visual reports and forward sensor measurements."""

    def frame(self, message: Odometry) -> None: ...
    def tracking(self, message: OdomInfo) -> None: ...
    def fuse(self, moment: int) -> None: ...
    def retain(
        self,
        cache: Latest[Mapping[int, _Message]],
        moment: int,
        message: _Message,
    ) -> None: ...


@final
@dataclass(frozen=True)
class _Capture:
    """Longitudinal motion measured in the robot base frame."""

    _message: Odometry

    def __call__(self) -> Velocity:
        """Freeze the measurement before adjusting the covariance."""
        twist = self._message.twist
        return Velocity(
            Time.from_msg(self._message.header.stamp).nanoseconds / 1e9,
            twist.twist.linear.x,
            twist.twist.angular.z,
            twist.covariance[0],
        )


class _Weighting(Protocol):
    """Retain the wheel samples and consecutive visual stops."""

    def wheel(self, message: Odometry) -> None: ...
    def lost(self, moment: int) -> None: ...
    def newer(self, moment: int) -> bool: ...
    def visual(
        self, moment: int, message: Odometry, report: OdomInfo
    ) -> None: ...


@final
@dataclass(frozen=True)
class _Weight(_Weighting):
    """Adjust both covariances against the latest visual evidence."""

    _node: Node
    _history: Latest[_History]
    _evidence: Latest[tuple[int, _History]]
    _outputs: tuple[_Output, _Output]

    @override
    def wheel(self, message: Odometry) -> None:
        motion = _Capture(message)()
        (history,) = self._history.read()
        ((_, stops),) = self._evidence.read()
        self._history.write((*history[-49:], motion))
        message.twist.covariance[0] = motion.variance(stops)
        self._outputs[0](message)

    @override
    def newer(self, moment: int) -> bool:
        ((previous, _),) = self._evidence.read()
        return moment > previous

    @override
    def lost(self, moment: int) -> None:
        self._evidence.write((moment, ()))

    @override
    def visual(self, moment: int, message: Odometry, report: OdomInfo) -> None:
        motion = _Capture(message)()
        age = self._node.get_clock().now().nanoseconds - moment
        if message.child_frame_id != "base_footprint" or not motion.trusted(
            age / 1e9, report.inliers, lost=report.lost
        ):
            self.lost(moment)
            return
        ((_, evidence),) = self._evidence.read()
        self._evidence.write(
            (moment, motion.slip(self._history.read()[0], evidence))
        )
        message.twist.covariance[0] = max(message.twist.covariance[0], 0.0001)
        self._outputs[1](message)


@final
@dataclass(frozen=True)
class _Pairing(_Relay):
    """Keep unmatched observations until their counterpart arrives."""

    _weight: _Weighting
    _frames: Latest[Mapping[int, Odometry]]
    _reports: Latest[Mapping[int, OdomInfo]]

    @override
    def retain(
        self,
        cache: Latest[Mapping[int, _Message]],
        moment: int,
        message: _Message,
    ) -> None:
        entries = dict(cache.read()[0])
        entries[moment] = message
        if len(entries) > _LIMIT:
            del entries[min(entries)]
        cache.write(entries)
        self.fuse(moment)

    @override
    def frame(self, message: Odometry) -> None:
        self.retain(
            self._frames,
            Time.from_msg(message.header.stamp).nanoseconds,
            message,
        )

    @override
    def tracking(self, message: OdomInfo) -> None:
        moment = Time.from_msg(message.header.stamp).nanoseconds
        if message.lost and self._weight.newer(moment):
            self._weight.lost(moment)
            return
        self.retain(self._reports, moment, message)

    @override
    def fuse(self, moment: int) -> None:
        frames = dict(self._frames.read()[0])
        reports = dict(self._reports.read()[0])
        if (
            self._weight.newer(moment)
            and moment in frames
            and moment in reports
        ):
            self._weight.visual(moment, frames.pop(moment), reports.pop(moment))
            self._frames.write(frames)
            self._reports.write(reports)


@final
@dataclass(frozen=True)
class Fusion:
    """Connect wheel and RGB-D measurements on a single ROS event loop."""

    _node: Node

    def __call__(self) -> None:
        """Forward synchronized observations to the EKF."""
        node = self._node
        weight = _Weight(
            node,
            Latest(((),)),
            Latest(((-1, ()),)),
            (
                node.create_publisher(Odometry, "/fusion/wheel", 10).publish,
                node.create_publisher(Odometry, "/fusion/visual", 10).publish,
            ),
        )
        relay = _Pairing(weight, Latest(({},)), Latest(({},)))
        node.create_subscription(
            Odometry, "/wheel/odometry", weight.wheel, qos_profile_sensor_data
        )
        node.create_subscription(
            Odometry, "/visual/odometry", relay.frame, qos_profile_sensor_data
        )
        node.create_subscription(
            OdomInfo, "/odom_info", relay.tracking, qos_profile_sensor_data
        )


def main() -> None:
    """Run the visual and wheel velocity relay."""
    rclpy.init()
    node = rclpy.create_node("visual_fusion")
    with ExitStack() as resources:
        resources.callback(try_shutdown)
        resources.callback(node.destroy_node)
        Fusion(node)()
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)


if __name__ == "__main__":
    main()
