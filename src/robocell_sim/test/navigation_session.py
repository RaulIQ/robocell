"""Shared signatures of the ROS navigation test fixtures."""

from collections.abc import Callable
from typing import TYPE_CHECKING

from rclpy.task import Future
from robocell_sim.display.implementations.control.deferred import Deferred
from robocell_sim.ros.interfaces.navigation import Navigation
from robocell_sim.ros.messages import Buffer

if TYPE_CHECKING:
    from test.test_navigation import Nav2Stub

Goal = tuple[Future, list[Future]]
Session = tuple[
    Navigation, "Nav2Stub", dict[str, Callable[..., None]], Deferred, Buffer
]
