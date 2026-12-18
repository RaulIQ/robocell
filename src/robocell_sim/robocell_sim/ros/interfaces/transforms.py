"""Frame lookup for map-guided navigation."""

from typing import Protocol

from rclpy.time import Time

from robocell_sim.ros.messages import TransformStamped


class Transforms(Protocol):
    """Provide the frame lookup needed by map-guided goals."""

    def lookup_transform(
        self, target_frame: str, source_frame: str, time: Time
    ) -> TransformStamped:
        """Return a coordinate transform at the requested time."""
        ...
