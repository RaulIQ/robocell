"""Topic that keeps its messages in memory."""

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any, final, override

from robocell_sim.ros.interfaces.topic import Diagnostic


@final
@dataclass(frozen=True)
class Kept(Diagnostic):
    """Topic that appends every message to a list instead of sending it.

    The list receives the messages in the order they were published, so a
    test reads what a ROS 2 subscriber would have received.
    """

    _messages: list[Any]
    _audience: Sequence[str] = ("test",)

    @override
    def get_subscription_count(self) -> int:
        return len(self._audience)

    @override
    def publish(self, message: object, /) -> None:
        self._messages.append(message)
