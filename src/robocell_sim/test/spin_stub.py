"""Delay Spin acceptance independently of travel."""

from collections.abc import Callable
from dataclasses import dataclass
from queue import SimpleQueue
from typing import Protocol, final, override

from nav2_msgs.action import Spin
from rclpy.task import Future
from robocell_sim.ros.interfaces.rotation import Rotation


class _Controlled(Rotation, Protocol):
    """Complete an outstanding goal request."""

    def reply(self, reply: object) -> None: ...


@final
@dataclass(frozen=True)
class SpinStub(_Controlled):
    """Report each angle and budget while delaying the action reply."""

    _record: Callable[[Spin.Goal], None]
    _pending: SimpleQueue[Future]

    @override
    def server_is_ready(self) -> bool:
        """Advertise a ready behavior server."""
        return True

    @override
    def send_goal_async(self, goal: Spin.Goal) -> Future:
        """Keep acceptance under test control."""
        self._record(goal)
        future = Future()
        self._pending.put(future)
        return future

    @override
    def reply(self, reply: object) -> None:
        """Release one delayed reply."""
        self._pending.get_nowait().set_result(reply)
