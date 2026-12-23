"""Connectivity of reachable passage cross-sections."""

from collections.abc import Iterator
from typing import Protocol

from robocell_sim.robot.interfaces.passages import Candidate, Candidates, Region
from robocell_sim.robot.interfaces.space import Cell


class Sections(Protocol):
    """Separate persistent arms from narrow or shallow openings."""

    def arms(self) -> Candidates:
        """Find the first split that stays separated through the horizon."""
        ...

    def splits(self, region: Region) -> Iterator[int]:
        """Inspect the start and separated depth bands for persistent arms."""
        ...

    def groups(self, cells: Region | set[Cell]) -> Iterator[Region]:
        """Partition the supplied cells into connected components."""
        ...

    def branch(self, group: Region, earlier: Region) -> Candidate:
        """Extend each arm back across preceding free layers."""
        ...

    def wide(self) -> Region:
        """Retain centres with sufficient space to pass."""
        ...
