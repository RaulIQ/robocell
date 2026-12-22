"""Background work monitored by its owning event loop."""

import sys
from collections.abc import Callable
from dataclasses import dataclass
from queue import SimpleQueue
from threading import Thread
from typing import TypeVar, final, override

from robocell_sim.ros.interfaces.lifetime import Lifetime

_T = TypeVar("_T")


@final
@dataclass(frozen=True)
class _Task:
    """Transfer failures from a single invocation to the joining thread."""

    _operation: Callable[[], None]
    _errors: SimpleQueue[BaseException]

    def __call__(self) -> None:
        """Run the operation inside its exception boundary."""
        with self as operation:
            operation()

    def __enter__(self) -> Callable[[], None]:
        """Run this operation on the current thread."""
        return self._operation

    def __exit__(self, *_details: object) -> bool:
        """Deliver the original exception instead of invoking excepthook."""
        error = sys.exception()
        if error is None:
            return False
        self._errors.put(error)
        return True


@final
@dataclass(frozen=True)
class _Join:
    """Report a missed deadline or the original failure after shutdown."""

    _thread: Thread
    _errors: SimpleQueue[BaseException]
    _timeout: float
    _message: str

    def __call__(self) -> None:
        """Wait for resource release even if shutdown itself failed."""
        self._thread.join(timeout=self._timeout)
        if self._thread.is_alive():
            raise RuntimeError(self._message)
        if not self._errors.empty():
            raise self._errors.get_nowait()


@final
@dataclass(frozen=True)
class _Lifetime(Lifetime[_T]):
    """The resource and its thread share one lifetime."""

    _resource: _T
    _thread: Thread
    _stop: Callable[[], None]
    _join: _Join

    @override
    def __enter__(self) -> _T:
        self._thread.start()
        return self._resource

    @override
    def running(self) -> bool:
        return self._thread.is_alive()

    @override
    def __exit__(self, *_details: object) -> None:
        try:
            self._stop()
        finally:
            self._join()


@final
@dataclass(frozen=True)
class Background:
    """A monitored daemon with a bounded shutdown and a single owner."""

    _operation: Callable[[], None]
    _stop: Callable[[], None]
    _timeout: float
    _message: str

    def __call__(self, resource: _T) -> Lifetime[_T]:
        """Allocate one independent thread and outcome per run."""
        errors: SimpleQueue[BaseException] = SimpleQueue()
        thread = Thread(target=_Task(self._operation, errors), daemon=True)
        return _Lifetime(
            resource,
            thread,
            self._stop,
            _Join(thread, errors, self._timeout, self._message),
        )
