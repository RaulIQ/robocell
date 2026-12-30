"""Follow decisions exposed to the navigation client."""

from typing import Protocol

from robocell_algorithms.interfaces.pursuing import Pursuing

from robocell_sim.ros.messages import PoseStamped

Snapshot = tuple[Pursuing, str, tuple[PoseStamped, ...], int]


class Following(Protocol):
    """Describe pursuit progress independently of the ROS goal handle."""

    def snapshot(self) -> Snapshot:
        """Report pursuit, event and timestamped observation."""
        ...
