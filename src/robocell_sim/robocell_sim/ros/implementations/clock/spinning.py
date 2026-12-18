"""Continuous ROS callback processing on a background thread."""

import threading
from collections.abc import Generator
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Protocol, Self, final, override

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.utilities import try_shutdown


class _Callbacks(Protocol):
    """Run callbacks until the ROS context closes."""

    def spin(self) -> None: ...
    def stop(self, thread: threading.Thread) -> None: ...


@final
@dataclass(frozen=True)
class Spinning(_Callbacks):
    """Process ROS callbacks independently of a graphical interface."""

    _node: Node

    @contextmanager
    def __call__(self) -> Generator[Self]:
        """Run one background loop until the panel releases the node."""
        thread = threading.Thread(target=self.spin, daemon=True)
        thread.start()
        try:
            yield self
        finally:
            self.stop(thread)

    @override
    def stop(self, thread: threading.Thread) -> None:
        """Shut down ROS and wait for the background loop to exit."""
        node = self._node.get_name()
        try_shutdown()
        thread.join(timeout=2)
        if thread.is_alive():
            message = f"ROS spin thread for {node} did not stop"
            raise RuntimeError(message)

    @override
    def spin(self) -> None:
        """Ignore shutdown errors only after the ROS context closes."""
        try:
            rclpy.spin(self._node)
        except (ExternalShutdownException, rclpy_implementation.RCLError):
            if self._node.context.ok():
                raise
