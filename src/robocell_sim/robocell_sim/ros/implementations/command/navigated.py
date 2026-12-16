"""Nav2 action lifecycle for an operator-requested target pursuit."""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, final, override

from action_msgs.msg import GoalStatus  # type: ignore[import-untyped]  # Jazzy ships this module without typing information
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose  # type: ignore[import-untyped]  # Jazzy ships this module without typing information
from rclpy.action.client import ClientGoalHandle

from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.ros.interfaces.following import Following
from robocell_sim.ros.messages import Header, PoseStamped

if TYPE_CHECKING:
    from collections.abc import Callable

    from rclpy.task import Future

    from robocell_sim.display.interfaces.follow_view import FollowView
    from robocell_sim.ros.interfaces.navigation import Endpoint

State = tuple[
    list[tuple[PoseStamped, float]], list[tuple[ClientGoalHandle, bool]], list[Pursuit]
]


def button(view: FollowView, pursuit: Pursuit) -> None:
    """Label the operator's next action."""
    view.button("Cancel follow" if pursuit.requested() else "Follow cube")


def pending(
    pursuit: list[Pursuit], view: FollowView, stop: Callable[[], None]
) -> None:
    """Release manual intent while the server accepts the goal."""
    stop()
    pursuit[0] = pursuit[0].goal("pending")
    view.enabled(value=True)
    view.status("Starting follow")


def watch(goal: ClientGoalHandle, callback: Callable[[Future], None]) -> None:
    """Subscribe to the result of an accepted navigation action."""
    result: Callable[[], Future] = goal.get_result_async
    complete: Callable[[Callable[[Future], None]], None] = (
        result().add_done_callback
    )
    complete(callback)


def active(state: State, view: FollowView, goal: ClientGoalHandle, search: bool) -> None:
    """Record the accepted action and update the panel."""
    _, goals, pursuit = state
    goals.append((goal, search))
    pursuit[0] = pursuit[0].goal("viewpoint" if search else "active")
    button(view, pursuit[0])
    view.status("Searching for target" if search else "Following cube")


@final
@dataclass(frozen=True)
class Navigated(Following):
    """Start, cancel and complete navigation for the selected target."""

    _navigation: Endpoint
    _state: State
    _view: FollowView
    _controls: tuple[
        Callable[[], None],
        Callable[[str], None],
        Callable[[Callable[[Future], None]], Callable[[Future], None]],
        Callable[[PoseStamped], None],
    ]

    @override
    def transition(self) -> None:
        _, goals, pursuit = self._state
        if pursuit[0].stopping():
            self._controls[0]()
        if pursuit[0].decision() == "cancel" and goals:
            pursuit[0] = pursuit[0].goal("pending")
            self._view.enabled(value=pursuit[0].requested())
            self._view.status(
                "Target lost · waiting"
                if pursuit[0].requested()
                else "Canceling follow"
            )
            goal, search = goals[0]
            goal.cancel_goal_async().add_done_callback(  # type: ignore[no-untyped-call]  # Jazzy action client lacks annotations
                self._controls[2](lambda future: self.cancelled(future, goal, search))
            )
        elif pursuit[0].decision() == "start":
            self.start()

    @override
    def start(self) -> None:
        target, _, pursuit = self._state
        if not target or not self._navigation.server_is_ready():
            self._view.status("Waiting for Nav2 and the cube pose")
            return
        pose, arrival = target[-1]
        if time.monotonic() - arrival >= 1.0:
            self._controls[1]("stale")
            return
        search = pursuit[0].searching()
        pending(pursuit, self._view, self._controls[0])
        self._navigation.send_goal_async(
            NavigateToPose.Goal(
                pose=PoseStamped(header=Header(frame_id=pose.header.frame_id), pose=pose.pose)
                if search else pose,
                behavior_tree=(
                    f"{get_package_share_directory('robocell_sim')}/config/search.xml"
                    if search else ""
                ),
            )
        ).add_done_callback(  # type: ignore[no-untyped-call]  # Jazzy action client lacks annotations
            self._controls[2](lambda future: self.accepted(future, pose, search))
        )

    @override
    def accepted(self, future: Future, pose: PoseStamped, search: bool) -> None:
        pursuit = self._state[2]
        self._view.enabled(value=True)
        goal = future.result()  # type: ignore[no-untyped-call]  # Jazzy future lacks annotations
        if goal is None or not goal.accepted:
            pursuit[0] = pursuit[0].goal("arrived" if search else "idle")
            self._view.status("Nav2 rejected the cube goal")
            return
        active(self._state, self._view, goal, search)
        watch(goal, self._controls[2](lambda future: self.finished(future, pose, search)))
        self.transition()

    @override
    def cancelled(self, future: Future, goal: ClientGoalHandle, search: bool) -> None:
        _, goals, pursuit = self._state
        response = future.result()  # type: ignore[no-untyped-call]  # Jazzy future lacks annotations
        if goals and goals[0][0] is goal and (response is None or not response.goals_canceling):
            pursuit[0] = pursuit[0].goal("viewpoint" if search else "active")
            self._view.enabled(value=True)
            self._view.status("Nav2 did not cancel the goal")

    @override
    def finished(self, future: Future, pose: PoseStamped, search: bool) -> None:
        target, goals, pursuit = self._state
        goals.clear()
        self._view.enabled(value=True)
        button(self._view, pursuit[0])
        response = future.result()  # type: ignore[no-untyped-call]  # Jazzy future lacks annotations
        if (
            search and pursuit[0].searching() and target
            and response is not None
            and response.status in {GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED}
        ):
            pursuit[0] = pursuit[0].goal("blocked")
            self._controls[3](pose)
            self._view.status(
                "Trying another viewpoint" if response.status == GoalStatus.STATUS_SUCCEEDED
                else "Search route blocked"
            )
            return
        pursuit[0] = pursuit[0].goal("arrived" if search else "idle")
        self._view.status(
            "Follow canceled"
            if response is not None
            and response.status == GoalStatus.STATUS_CANCELED
            else "Follow ended"
        )
        self.transition()
