"""One observation, live map evidence and a bounded planning reservation."""

from collections.abc import Callable, Sequence
from typing import Protocol

from robocell_sim.robot.interfaces.forecasting import Goal, Prediction
from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.predicting import Episode
from robocell_sim.robot.interfaces.searching import Point, Trail
from robocell_sim.robot.interfaces.space import Cell

Terrain = tuple[Sequence[int], int, float, Point]
Projection = tuple[
    Callable[[Point], Point], float, Callable[[Point], Cell], Point
]
Route = tuple[str, Trail, Region]
Scene = tuple[Terrain, Projection, Route]
Snapshot = tuple[Scene, Point, Callable[[Point], Point]]
Ticket = tuple[bytes, int, int, int] | tuple[()]
Plan = tuple[Trail, str]
Version = tuple[int, Scene | tuple[()], Ticket, Plan]
Travel = tuple[int, Goal, Trail]
Loss = tuple[Episode, str, Version, Travel]
Decision = tuple[str, str, Goal, Prediction]


class Plans(Protocol):
    """Provide one cancellable path request on the current grid."""

    def request(
        self,
        ticket: Ticket,
        area: Region,
        ends: tuple[Point, Point],
        deadline: int,
    ) -> None:
        """Reserve a path to the selected waypoint."""
        ...

    def result(self, ticket: Ticket, now: int) -> Plan:
        """Accept only a matching path before expiry."""
        ...

    def cancel(self) -> None:
        """Withdraw outstanding planning work."""
        ...

    def released(self) -> bool:
        """Check that the server has terminated its previous request."""
        ...
