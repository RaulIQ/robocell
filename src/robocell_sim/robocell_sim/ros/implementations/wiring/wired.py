"""Harness whose topics a ROS 2 node wires up."""

import queue
from dataclasses import dataclass
from typing import Literal, final, override

from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState

from robocell_sim.ros.interfaces.harness import Harness
from robocell_sim.ros.interfaces.topic import Topic


@final
@dataclass(frozen=True)
class Wired(Harness):
    """Harness that opens each topic as a publisher or subscription of one node.

    The node advertises and subscribes to the topics, so every call opens
    one more publisher or subscription and the caller opens each topic once.
    Subscriptions deliver messages only while the caller spins the node.
    """

    _node: Node

    @override
    def joints(self) -> Topic:
        return self._node.create_publisher(JointState, "/joint_states", 10)

    @override
    def picture(
        self, *, stream: Literal["rgb", "depth"] = "rgb", reliable: bool = False
    ) -> Topic:
        path = (
            "/camera/depth/image_raw"
            if stream == "depth"
            else "/camera/image_raw"
        )
        return self._node.create_publisher(
            Image, path, 5 if reliable else qos_profile_sensor_data
        )

    @override
    def calibration(self, *, stream: Literal["rgb", "depth"] = "rgb") -> Topic:
        prefix = "/camera/depth" if stream == "depth" else "/camera"
        return self._node.create_publisher(
            CameraInfo, f"{prefix}/camera_info", 10
        )

    @override
    def listen(self, inbox: queue.SimpleQueue[tuple[float, float]]) -> None:
        self._node.create_subscription(Twist, "/cmd_vel", _Receive(inbox), 10)


@final
@dataclass(frozen=True)
class _Receive:
    """Deliver incoming messages to the instrument queue."""

    _inbox: queue.SimpleQueue[tuple[float, float]]

    def __call__(self, message: Twist) -> None:
        """Queue the next reading."""
        self._inbox.put((message.linear.x, message.angular.z))
