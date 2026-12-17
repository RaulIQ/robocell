"""Navigation ownership shared by Follow, Search and Home."""

from typing import Literal, Protocol

from robocell_sim.robot.interfaces.returning import Action, Event

Change = Literal["follow", "home", "stop", "refresh", "recovering", "ready", "failed"]
Decision = Action | Literal["follow", "stop"]


class Coordinating(Protocol):
    """Decide when an operator can transfer navigation between modes."""

    def change(
        self, event: Change, *, fresh: bool, released: bool, now: int = 0
    ) -> "Coordinating":
        """Reconcile navigation at the current simulation time in nanoseconds."""
        ...

    def goal(self, event: Event, label: str) -> "Coordinating":
        """Record a Home action transition and its visible outcome."""
        ...
