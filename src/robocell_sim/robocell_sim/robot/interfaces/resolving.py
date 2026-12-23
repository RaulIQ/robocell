"""Prediction choices on the currently observed grid."""

from typing import Literal, Protocol

from robocell_sim.robot.interfaces.passages import (
    Candidates,
    Evidence,
    Region,
    Survey,
)
from robocell_sim.robot.interfaces.space import Cell

Cells = tuple[Cell, ...]
Reason = Evidence | Literal["ambiguous", "observation"]
Choice = tuple[Reason, Cells, Region]


class Resolving(Protocol):
    """Distinguish observed entries from headings toward a split."""

    def resolve(self, trail: Cells) -> Choice:
        """Choose a supported waypoint or views on a known frontier."""
        ...

    def survey(self, trail: Cells) -> Survey:
        """Trace the local passage from the last observed position."""
        ...

    def unresolved(self, past: Survey, trail: Cells, *, turn: bool) -> bool:
        """Check whether earlier alternatives are still possible."""
        ...

    def views(self, edges: Candidates, start: Cell) -> Choice:
        """Approach the nearest unresolved boundary on known floor."""
        ...

    def observe(self, start: Cell, reached: Region) -> Choice:
        """Find a view when the target reached a narrow edge."""
        ...
