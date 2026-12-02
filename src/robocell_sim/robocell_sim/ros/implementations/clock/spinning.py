"""Continuous ROS callback processing on a background thread."""

from __future__ import annotations

import threading
from dataclasses import dataclass
from types import TracebackType
from typing import final

import rclpy
from rclpy._rclpy_pybind11 import RCLError  # type: ignore[import-untyped]
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.utilities import try_shutdown


@final
@dataclass(frozen=True)
class Spinning:
    """Process ROS callbacks independently of a graphical interface."""

    _node: Node
    _thread: threading.Thread

    def __init__(self, node: Node) -> None:
        object.__setattr__(self, "_node", node)
        object.__setattr__(
            self,
            "_thread",
            threading.Thread(target=self._spin, daemon=True),
        )

    def __enter__(self) -> Spinning:
        self._thread.start()
        return self

    def __exit__(
        self,
        exception: type[BaseException] | None,
        value: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        try_shutdown()
        self._thread.join(timeout=2)
        if self._thread.is_alive():
            raise RuntimeError("ROS spin thread did not stop")

    def _spin(self) -> None:
        try:
            rclpy.spin(self._node)
        except (ExternalShutdownException, RCLError):
            if self._node.context.ok():
                raise
