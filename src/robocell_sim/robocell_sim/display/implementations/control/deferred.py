"""Delivery of background events on the panel thread."""

from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from queue import Empty, SimpleQueue
from typing import final


@final
@dataclass(frozen=True)
class Deferred:
    """Queue callbacks for execution by the panel event loop."""

    _events: SimpleQueue[Callable[[], None]]

    def callback[T](self, callback: Callable[[T], None]) -> Callable[[T], None]:
        """Adapt a callback to enqueue its argument and return immediately."""
        def enqueue(event: T) -> None:
            self._events.put(partial(callback, event))

        return enqueue

    def dispatch(self) -> None:
        """Process a bounded batch so the window can still handle input."""
        for _ in range(64):
            try:
                callback = self._events.get_nowait()
            except Empty:
                return
            callback()
