"""One event loop's latest observation."""

from collections import deque
from collections.abc import Iterator
from dataclasses import dataclass, field
from typing import Generic, Protocol, TypeVar, final, override

_T = TypeVar("_T")


class _Stream(Protocol[_T]):
    """Receive and replay the latest snapshot."""

    def append(self, value: tuple[_T, ...], /) -> None: ...

    def __iter__(self) -> Iterator[tuple[_T, ...]]: ...


class _Observation(Protocol[_T]):
    """Publish and inspect snapshots without exposing their storage."""

    def read(self) -> tuple[_T, ...]: ...

    def write(self, value: _T) -> None: ...

    def clear(self) -> None: ...


@final
@dataclass(frozen=True, eq=False)
class Latest(_Observation[_T], Generic[_T]):
    """Retain a single observation until replaced or withdrawn."""

    _initial: tuple[_T, ...] = ()
    _stream: _Stream[_T] = field(
        default_factory=lambda: deque[tuple[_T, ...]](maxlen=1)
    )

    @override
    def read(self) -> tuple[_T, ...]:
        """Take a snapshot without consuming the observation."""
        return next(iter(self._stream), self._initial)

    @override
    def write(self, value: _T) -> None:
        """Replace the previous observation."""
        self._stream.append((value,))

    @override
    def clear(self) -> None:
        """Withdraw the current observation, including its initial value."""
        self._stream.append(())
