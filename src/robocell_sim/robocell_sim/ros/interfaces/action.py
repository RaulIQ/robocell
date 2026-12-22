"""Nav2 destinations shared by Home, Follow and Search."""

from typing import Literal, Protocol

from robocell_sim.ros.interfaces.replies import Replies
from robocell_sim.ros.messages import PoseStamped

Mode = Literal["home", "follow", "search"]


class Action(Protocol):
    """Submit or cancel a destination on one navigation event loop."""

    def ready(self) -> bool:
        """Check the Nav2 endpoint before dispatch."""
        ...

    def send(self, pose: PoseStamped, mode: Mode, replies: Replies) -> None:
        """Bind Nav2 responses to this destination."""
        ...

    def cancel(self) -> None:
        """Request cancellation of the accepted goal."""
        ...
