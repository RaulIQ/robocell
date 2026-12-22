"""Mandatory state for one navigation event loop."""

from contextvars import Context, ContextVar
from dataclasses import dataclass, field
from typing import Generic, Protocol, TypeVar, final, override

_T = TypeVar("_T")


class _Sequence(Protocol[_T]):
    """Retain the latest transition from a required starting state."""

    def read(self) -> _T: ...
    def record(self, state: _T) -> None: ...


@final
@dataclass(frozen=True, eq=False)
class Current(_Sequence[_T], Generic[_T]):
    """Keep immutable decisions in the owner's context across ROS callbacks."""

    _initial: _T
    _context: Context = field(default_factory=Context, init=False)
    _state: ContextVar[_T] = field(
        default_factory=lambda: ContextVar("state"), init=False
    )

    @override
    def read(self) -> _T:
        """Observe the decision in force before the next event."""
        return self._context.get(self._state, self._initial)

    @override
    def record(self, state: _T) -> None:
        """Commit a transition before delivering any resulting callbacks."""
        self._context.run(self._state.set, state)
