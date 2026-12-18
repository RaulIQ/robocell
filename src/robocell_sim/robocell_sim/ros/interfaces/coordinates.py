"""A change of reference frame on the ground plane."""

from typing import Protocol

from robocell_sim.robot.interfaces.searching import Point


class Coordinates(Protocol):
    """Relate positions and headings in two reference frames."""

    def forward(self, point: Point) -> Point:
        """Express a source point in the destination frame."""
        ...

    def inverse(self, point: Point) -> Point:
        """Restore a point to the source frame."""
        ...

    def yaw(self) -> float:
        """Rotation about the vertical axis in radians."""
        ...
