"""Instruments whose topics a ROS 2 node gears up."""

import math
import queue
from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, final, override

from nav_msgs.msg import Odometry  # type: ignore[import-untyped]  # ROS generates message modules without types
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header  # type: ignore[import-untyped]  # ROS generates message modules without types
from tf2_msgs.msg import TFMessage

from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.interfaces.instruments import Instruments
from robocell_sim.ros.interfaces.topic import Topic

if TYPE_CHECKING:
    from rclpy.impl.rcutils_logger import RcutilsLogger


@final
@dataclass(frozen=True)
class Geared(Instruments):
    """Instruments that open each topic as a publisher or subscriber of a node.

    The wheels name the left and the right joint in /joint_states, the
    resolution turns their angles into whole encoder counts, and the frame
    names where the odometry lies. Every call opens one more publisher or
    subscription, so the caller opens each topic once.
    """

    _node: Node
    _wheels: tuple[str, str]
    _resolution: int
    _frame: str

    @override
    def pose(self) -> Topic:
        return self._node.create_publisher(Odometry, "/wheel/odometry", 10)

    @override
    def transforms(self) -> Topic:
        return self._node.create_publisher(TFMessage, "/tf", 10)

    @override
    def count(
        self, inbox: queue.SimpleQueue[tuple[int, int, float, Header]]
    ) -> None:
        logger: Callable[[], RcutilsLogger] = self._node.get_logger
        self._node.create_subscription(
            JointState,
            "/joint_states",
            _Receive(
                self._wheels,
                self._resolution,
                (self._frame, inbox, logger().warning),
                Latest(),
            ),
            10,
        )


@final
@dataclass(frozen=True)
class _Receive:
    """Queue only wheel pairs that advance this subscription's odometry."""

    _wheels: tuple[str, str]
    _resolution: int
    _output: tuple[
        str,
        queue.SimpleQueue[tuple[int, int, float, Header]],
        Callable[..., None],
    ]
    _last: Latest[float]

    def __call__(self, message: JointState) -> None:
        """Reject unusable captures before either wheel estimate sees them."""
        frame, inbox, warn = self._output
        stamp = message.header.stamp
        moment = (stamp.sec * 10**9 + stamp.nanosec) * 1e-9
        previous = self._last.read()
        angles = (
            dict(zip(message.name, message.position, strict=True))
            if len(message.name) == len(message.position)
            else {}
        )
        if (
            stamp.sec < 0
            or stamp.nanosec >= 10**9
            or (previous and moment <= previous[0])
            or not all(
                wheel in angles
                and message.name.count(wheel) == 1
                and math.isfinite(angles[wheel] * self._resolution)
                for wheel in self._wheels
            )
        ):
            warn(
                "Ignoring invalid or out-of-order wheel data on /joint_states",
                throttle_duration_sec=2.0,
            )
            return
        inbox.put(
            (
                round(
                    angles[self._wheels[0]] * self._resolution / (2 * math.pi)
                ),
                round(
                    angles[self._wheels[1]] * self._resolution / (2 * math.pi)
                ),
                moment,
                Header(stamp=stamp, frame_id=frame),
            )
        )
        self._last.write(moment)
