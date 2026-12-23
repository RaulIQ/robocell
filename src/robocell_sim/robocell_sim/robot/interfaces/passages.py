"""Continuations supported by the observed occupancy grid."""

from collections.abc import Callable, Iterator, Mapping
from typing import Literal, Protocol

from robocell_sim.robot.interfaces.space import Cell, Space

Region = frozenset[Cell]
Candidate = tuple[tuple[Cell, ...], Region]
Candidates = tuple[Candidate, ...]
Evidence = Literal[
    "passage", "frontier", "closed", "blocked", "unknown", "limit"
]
Survey = tuple[Candidates, Candidates, Evidence, int]
Walk = tuple[Region, Mapping[Cell, int], int]


class Surveying(Protocol):
    """Bound the walk at the local entrance and the observation horizon."""

    def survey(self, start: Cell, trail: tuple[Cell, ...]) -> Survey:
        """Return passages, frontiers, evidence and visited cell count."""
        ...

    def walk(self, start: Cell, trail: tuple[Cell, ...]) -> Walk:
        """Return the entrance, free depths and visits including rejections."""
        ...

    def edges(
        self, floor: Space, depths: Mapping[Cell, int]
    ) -> tuple[Candidates, bool]:
        """Group known cells on the boundary of unseen space."""
        ...

    def side(
        self,
        corridor: Callable[[float, float], Cell],
        step: float,
        depth: float,
    ) -> Iterator[Cell]:
        """Trace the local boundary to the first obstacle on one side."""
        ...

    def entrance(self, start: Cell, trail: tuple[Cell, ...]) -> Region:
        """Locate the cross-section just behind the last sighting."""
        ...
