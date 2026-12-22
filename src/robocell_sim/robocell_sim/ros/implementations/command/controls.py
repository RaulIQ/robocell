"""Inputs shared by Follow and Home on one navigation event loop."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import TypeVar, final, override

from robocell_sim.ros.interfaces.dispatch import Dispatch
from robocell_sim.ros.interfaces.inputs import Inputs

_T = TypeVar("_T")


@final
@dataclass(frozen=True)
class Controls(Inputs):
    """Manual priority and callback delivery for both navigation modes."""

    _stop: Callable[[], None]
    _dispatch: Dispatch

    @override
    def __call__(self, reply: Callable[[_T], None], /) -> Callable[[_T], None]:
        return self._dispatch(reply)

    @override
    def stop(self) -> None:
        self._stop()
