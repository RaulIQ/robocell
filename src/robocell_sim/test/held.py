"""Navigation with a fixed decision."""

from dataclasses import dataclass
from typing import Self, final, override

from robocell_algorithms.interfaces.coordinating import (
    Change,
    Coordinating,
    Decision,
    Status,
)
from robocell_algorithms.interfaces.returning import Event, Returning


@final
@dataclass(frozen=True)
class Held(Coordinating):
    """Keep control of navigation during a simulated pause."""

    _home: Returning

    @override
    def change(
        self, event: Change, *, fresh: bool, released: bool, now: int = 0
    ) -> tuple[Self, Decision]:
        return self, "hold"

    @override
    def goal(self, event: Event, label: str) -> Self:
        return self

    @override
    def status(self) -> Status:
        return self._home, "paused"
