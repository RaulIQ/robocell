"""Navigation ownership shared by Follow, Search and Home."""

from typing import Literal, Protocol, Self

from robocell_sim.robot.interfaces.returning import Action, Event, Returning

Change = Literal[
    "follow", "home", "stop", "refresh", "recovering", "ready", "failed"
]
Decision = Action | Literal["follow", "stop"]
Status = tuple[Returning, str]


class Coordinating(Protocol):
    """Decide when an operator can transfer navigation between modes."""

    def change(
        self, event: Change, *, fresh: bool, released: bool, now: int = 0
    ) -> tuple[Self, Decision]:
        """Reconcile navigation intent with release of the previous goal."""
        ...

    def goal(self, event: Event, label: str) -> Self:
        """Record a Home action transition and its visible outcome."""
        ...

    def status(self) -> Status:
        """Report Home ownership and its latest visible event."""
        ...
