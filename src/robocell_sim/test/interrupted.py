"""Signal a running simulator while its last frame still needs ROS."""

import logging
import os
import runpy
import secrets
import signal
import sys
import time
from multiprocessing.synchronize import Event

import rclpy
from rclpy.node import Node
from robocell_sim.ros.interfaces.follow_request import String


def _run() -> None:
    logging.disable(logging.CRITICAL)
    os.environ["ROS_DOMAIN_ID"] = str(secrets.SystemRandom().randint(0, 101))
    sys.argv = ["main.py", "--headless", "--duration=2", "--scan-source=depth"]
    runpy.run_module("robocell_sim.main", run_name="__main__")


def interrupted(number: int, published: Event) -> None:
    """Finish a publication after the signal reaches the running loop."""

    def interrupt(node: Node, **_options: float) -> None:
        topic = node.create_publisher(String, "/last_frame", 1)
        signal.raise_signal(number)
        time.sleep(0.1)
        topic.publish(String(data="last frame"))
        published.set()

    rclpy.spin_once = interrupt
    _run()
