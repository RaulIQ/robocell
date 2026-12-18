"""Delivery of background events on the panel thread."""

from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from queue import Empty, SimpleQueue
from typing import Generic, Protocol, TypeVar, final, override

_T = TypeVar("_T")


class _Events(Protocol):
    """Callbacks received and processed by the panel thread."""

    def callback(self, callback: Callable[[_T], None]) -> Callable[[_T], None]:
        """Adapt a ROS callback to the panel thread."""
        ...

    def dispatch(self) -> None:
        """Process queued callbacks."""
        ...


@final
@dataclass(frozen=True)
class _Enqueued(Generic[_T]):
    """Pending event delivered without blocking the publishing thread."""

    _events: SimpleQueue[Callable[[], None]]
    _callback: Callable[[_T], None]

    def __call__(self, event: _T) -> None:
        """Bind the event to the deferred callback."""
        self._events.put(partial(self._callback, event))


@final
@dataclass(frozen=True)
class Deferred(_Events):
    """Queue callbacks for execution by the panel event loop."""

    _events: SimpleQueue[Callable[[], None]]

    @override
    def callback(self, callback: Callable[[_T], None]) -> Callable[[_T], None]:
        """Adapt a callback to enqueue its argument and return immediately."""
        return _Enqueued(self._events, callback)

    @override
    def dispatch(self) -> None:
        """Process a bounded batch so the window can still handle input."""
        for _ in range(64):
            try:
                callback = self._events.get_nowait()
            except Empty:
                return
            callback()
