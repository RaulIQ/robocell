"""The input and outputs of camera target tracking."""

from typing import Protocol

from robocell_algorithms.interfaces.detection import Rendering
from robocell_algorithms.interfaces.target_observation import Reading

from robocell_sim.ros.messages import CameraInfo, Image, PoseStamped


class Preview(Protocol):
    """Process observations and report the outcome beside the image."""

    def measure(
        self, image: Image, depth: Image, calibration: CameraInfo
    ) -> None:
        """Read a fresh synchronized frame."""
        ...

    def reject(self, image: Image, reason: str) -> None:
        """Report why the unaltered image could not be used."""
        ...

    def show(self, image: Image, reading: Reading, render: Rendering) -> None:
        """Submit the position and render a preview on demand."""
        ...

    def pose(
        self, image: Image, source: str, position: tuple[float, float, float]
    ) -> PoseStamped:
        """Locate the marker in the camera frame."""
        ...
