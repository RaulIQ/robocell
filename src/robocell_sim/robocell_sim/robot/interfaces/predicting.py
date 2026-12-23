"""One loss interval shared by planning, navigation and inspection."""

from typing import Protocol, Self

from robocell_sim.robot.interfaces.forecasting import Goal

Episode = tuple[bytes, int, int]
Directive = tuple[Episode, int, str, Goal]


class Reserving(Protocol):
    """Keep the planner's reservation until a matching release."""

    def accept(self, directive: Directive, request: bytes, now: int) -> Self:
        """Authorize only the current ordered decision."""
        ...

    def observe(self, stamp: int) -> Self:
        """Fence commands preceding a fresh observation."""
        ...

    def status(
        self, now: int, *, localized: bool = True
    ) -> tuple[Episode | tuple[()], str]:
        """Report reservation and capture deadline together."""
        ...

    def current(self, stamp: int) -> bool:
        """Reject regressions in the camera timeline."""
        ...

    def ordered(self, stamp: int, action: str) -> bool:
        """Permit only safety withdrawals at the same clock tick."""
        ...
