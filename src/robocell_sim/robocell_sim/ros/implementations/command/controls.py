"""Inputs shared by Follow and Home on one navigation event loop."""

from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Protocol, final, override

from robocell_sim.ros.implementations.command.trace import Trace
from robocell_sim.ros.interfaces.follow_request import Dispatch


class _Inputs(Protocol):
    """Bind the ports used by a navigation client."""

    def ports(self) -> tuple[Callable[[], None], Dispatch, Trace]: ...


@final
@dataclass(frozen=True)
class Controls(_Inputs):
    """Manual stop, event delivery and optional measurements."""

    _stop: Callable[[], None]
    _dispatch: Dispatch
    _trace: Trace = field(default_factory=Trace)

    @override
    def ports(self) -> tuple[Callable[[], None], Dispatch, Trace]:
        """Connect the event loop, manual priority and measurements."""
        return self._stop, self._dispatch, self._trace
