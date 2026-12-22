"""Home action measurements for interactive and headless clients."""

from typing import Protocol

from robocell_sim.ros.messages import PoseStamped


class Measurements(Protocol):
    """Observe the lifecycle of the Home action."""

    def sent(self, pose: PoseStamped) -> None:
        """Record the submitted destination."""
        ...

    def completed(self, status: int) -> None:
        """Record the terminal action status."""
        ...

    def rejected(self) -> None:
        """Record a refusal to start Home."""
        ...
