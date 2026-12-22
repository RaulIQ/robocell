"""Continuous ROS callback processing on a background thread."""

from dataclasses import dataclass
from typing import Protocol, Self, final, override

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.utilities import try_shutdown

from robocell_sim.ros.implementations.clock.background import Background
from robocell_sim.ros.interfaces.lifetime import Lifetime


class _Callbacks(Protocol):
    """Run callbacks until the ROS context closes."""

    def spin(self) -> None: ...


@final
@dataclass(frozen=True)
class Spinning(_Callbacks):
    """Process ROS callbacks independently of a graphical interface."""

    _node: Node

    def __call__(self) -> Lifetime[Self]:
        """Monitor callbacks until the panel releases the node."""
        return Background(
            self.spin,
            try_shutdown,
            2,
            f"ROS spin thread for {self._node.get_name()} did not stop",
        )(self)

    @override
    def spin(self) -> None:
        """Ignore shutdown errors only after the ROS context closes."""
        try:
            rclpy.spin(self._node)
        except (ExternalShutdownException, rclpy_implementation.RCLError):
            if self._node.context.ok():
                raise
