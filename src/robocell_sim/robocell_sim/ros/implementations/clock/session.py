"""Signal handling for a simulator that owns its ROS context."""

import signal
from collections.abc import Callable
from contextlib import ExitStack
from dataclasses import dataclass, field
from threading import Event
from typing import Protocol, final, override

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import try_shutdown


class _Activity(Protocol):
    """Watch for a stop signal."""

    def running(self) -> bool: ...


@final
@dataclass(frozen=True)
class Session(_Activity):
    """Stop between frames and keep ROS alive until devices have closed."""

    _resources: ExitStack = field(default_factory=ExitStack)
    _stopped: Event = field(default_factory=Event)

    def __call__(self, _number: int, _frame: object) -> None:
        """Request a stop on the next frame."""
        self._stopped.set()

    def __enter__(self) -> Callable[[], bool]:
        """Install both signals and start ROS as one operation."""
        with ExitStack() as startup:
            for number in (signal.SIGINT, signal.SIGTERM):
                startup.callback(
                    signal.signal, number, signal.signal(number, self)
                )
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            startup.callback(try_shutdown)
            self._resources.enter_context(startup.pop_all())
        return self.running

    @override
    def running(self) -> bool:
        """Continue until the first signal."""
        return not self._stopped.is_set()

    def __exit__(self, *_error: object) -> None:
        """Shut down ROS and restore the original signal handlers."""
        self._resources.close()
