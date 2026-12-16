"""Follow decisions exposed to the navigation client."""

from typing import Protocol

from robocell_sim.robot.interfaces.pursuing import Pursuing


class Following(Protocol):
    """Describe pursuit progress independently of the ROS goal handle."""

    @property
    def pursuit(self) -> Pursuing: ...

    @property
    def event(self) -> str: ...
