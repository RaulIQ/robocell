"""Shared operator inputs to a navigation session."""

from typing import Protocol

from robocell_sim.ros.interfaces.dispatch import Dispatch


class Inputs(Dispatch, Protocol):
    """Deliver action replies and withdraw manual motion on the same loop."""

    def stop(self) -> None:
        """Relinquish manual motion."""
        ...
