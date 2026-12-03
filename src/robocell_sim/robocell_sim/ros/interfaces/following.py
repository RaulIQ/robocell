"""Navigation callbacks and the control panel status contract."""

from __future__ import annotations

from typing import TYPE_CHECKING, Protocol

if TYPE_CHECKING:
    from rclpy.action.client import ClientGoalHandle
    from rclpy.task import Future

    from robocell_sim.ros.messages import PoseStamped


class Following(Protocol):
    """Submit and track a Nav2 action for the selected target."""

    def transition(self) -> None:
        """Apply the operator's latest request."""
        ...

    def start(self) -> None:
        """Submit a fresh target goal when the server is ready."""
        ...

    def accepted(self, future: Future, pose: PoseStamped, search: bool) -> None:
        """Handle the goal acknowledgement."""
        ...

    def cancelled(self, future: Future, goal: ClientGoalHandle, search: bool) -> None:
        """Handle the goal cancellation response."""
        ...

    def finished(self, future: Future, pose: PoseStamped, search: bool) -> None:
        """Clear the completed goal and update follow state."""
        ...
