"""Signal handling for a simulator that owns its ROS context."""

import signal
from collections.abc import Callable, Generator
from contextlib import ExitStack, contextmanager
from types import FrameType

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import try_shutdown


@contextmanager
def session() -> Generator[Callable[[], bool]]:
    """Stop between frames and keep ROS alive until devices have closed."""
    running = True

    def stop(_number: int, _frame: FrameType | None) -> None:
        nonlocal running
        running = False

    with ExitStack() as resources:
        for number in (signal.SIGINT, signal.SIGTERM):
            resources.callback(
                signal.signal, number, signal.signal(number, stop)
            )
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        resources.callback(try_shutdown)
        yield lambda: running
