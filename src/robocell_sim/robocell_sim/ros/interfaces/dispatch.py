"""Typed callback delivery for ROS events."""

from collections.abc import Callable
from typing import Protocol, TypeVar

_T = TypeVar("_T")


class Dispatch(Protocol):
    """Deliver ROS events on the client's event loop."""

    def __call__(
        self, callback: Callable[[_T], None], /
    ) -> Callable[[_T], None]:
        """Adapt a callback to the client's execution context."""
        ...
