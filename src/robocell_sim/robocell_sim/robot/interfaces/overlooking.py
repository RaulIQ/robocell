"""Known observation positions for a partially mapped corridor."""

from typing import Protocol

from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.resolving import Cells, Choice, Reason
from robocell_sim.robot.interfaces.space import Cell


class Overlooking(Protocol):
    """Observe the capture or the next visible opening from known floor."""

    def reached(self) -> Region:
        """Trace one free component under the robot footprint."""
        ...

    def observe(
        self, trail: Cells, reached: Region, *, approach: bool = False
    ) -> Choice:
        """Keep enough separation to retry rejected viewpoints."""
        ...

    def focus(
        self,
        point: Cell,
        trail: Cells,
        reached: Region,
        *,
        shared: bool = False,
    ) -> Cells:
        """Face the last sighting or a view of all separate boundaries."""
        ...

    def approach(self, trail: Cells, reached: Region) -> Cells:
        """Stay before the entered arm when the capture lacks clearance."""
        ...

    def views(self, trail: Cells, reached: Region) -> tuple[Reason, Cells]:
        """Prefer the capture to a visible forward boundary."""
        ...
