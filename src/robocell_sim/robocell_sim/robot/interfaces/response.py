"""Applying Nav2 responses to a pursuit."""

from typing import TYPE_CHECKING, Protocol

if TYPE_CHECKING:
    from robocell_sim.robot.interfaces.pursuing import (
        Event,
        Outcome,
        Pursuing,
        Stage,
    )


class Response(Protocol):
    """Apply action responses to the submitted goal."""

    def goal(self, stage: "Stage") -> "Pursuing":
        """Record the goal's action state."""
        ...

    def event(self, event: "Event", *, changed: bool = False) -> "Outcome":
        """Apply one action response to the submitted goal."""
        ...
