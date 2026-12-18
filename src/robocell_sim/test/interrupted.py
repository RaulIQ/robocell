"""Signal a running simulator while its last frame still needs ROS."""

import logging
import os
import runpy
import secrets
import signal
import sys
import time
from dataclasses import dataclass
from multiprocessing.synchronize import Event
from typing import final

import rclpy
from rclpy.node import Node
from robocell_sim.ros.interfaces.follow_request import String


@final
@dataclass(frozen=True)
class Interrupted:
    """An isolated simulator stopped during its final publication."""

    _number: int
    _published: Event

    def __call__(self) -> None:
        """Run the headless simulator in the spawned process."""
        logging.disable(logging.CRITICAL)
        os.environ["ROS_DOMAIN_ID"] = str(secrets.randbelow(102))
        sys.argv = ["main.py", "--headless", "--duration=2"]
        rclpy.spin_once = _Publication(self._number, self._published)
        runpy.run_module("robocell_sim.main", run_name="__main__")


@final
@dataclass(frozen=True)
class _Publication:
    """A topic publication still in progress when the signal arrives."""

    _number: int
    _published: Event

    def __call__(self, node: Node, **_options: object) -> None:
        """Finish a publication after the signal reaches the running loop."""
        topic = node.create_publisher(String, "/last_frame", 1)
        signal.raise_signal(self._number)
        time.sleep(0.1)
        topic.publish(String(data="last frame"))
        self._published.set()
