"""NavFn planning without robot motion."""

from typing import Protocol

from robocell_core.recovering import Plan, Ticket
from robocell_core.searching import Point
from robocell_core.space import Cell

from robocell_sim.ros.messages import OccupancyGrid

__all__ = ["Bounds", "Ends", "Plan", "Planning", "Ticket"]

Bounds = tuple[OccupancyGrid, frozenset[Cell]]
Ends = tuple[Point, Point]


class Planning(Protocol):
    """Poll a target path bound to one loss, revision and deadline."""

    def request(
        self, ticket: Ticket, bounds: Bounds, ends: Ends, deadline: int
    ) -> None:
        """Reserve a slot and ask for an explicit path through the map."""
        ...

    def result(self, ticket: Ticket, now: int) -> Plan:
        """Read a path only while the same request is current."""
        ...

    def cancel(self) -> None:
        """Invalidate the request and cancel even a late acceptance."""
        ...

    def released(self) -> bool:
        """Check that the server can accept the next request."""
        ...
