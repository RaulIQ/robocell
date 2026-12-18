"""Bounded withdrawal of autonomous motion."""

import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import final

from rclpy.duration import Duration
from rclpy.publisher import Publisher

from robocell_sim.ros.interfaces.navigation import Navigation
from robocell_sim.ros.messages import Bool


@final
@dataclass(frozen=True)
class Shutdown:
    """Hold Stop until release or leave Nav2 locked at the surviving mux."""

    _commands: Navigation
    _dispatch: Callable[[], None]
    _lock: Publisher

    def __call__(self) -> None:
        """Wait briefly for confirmation before inhibiting the mux."""
        self._commands.stop()
        deadline = time.monotonic() + 1.0
        while (
            not self._commands.status().released()
            and time.monotonic() < deadline
        ):
            self._dispatch()
            self._commands.update()
            time.sleep(0.01)
        if not self._commands.status().released():
            self._lock.publish(Bool(data=True))
            self._lock.wait_for_all_acked(Duration(seconds=0.1))
