"""Follow feedback recorded during a test."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import final, override

from robocell_sim.display.interfaces.follow_view import FollowView


@final
@dataclass(frozen=True)
class View(FollowView):
    """Capture follow button labels."""

    _record: Callable[[str], None]

    @override
    def button(self, text: str) -> None:
        self._record(text)

    @override
    def status(self, text: str) -> None:
        pass

    @override
    def enabled(self, *, value: bool) -> None:
        self._record("enabled" if value else "disabled")
