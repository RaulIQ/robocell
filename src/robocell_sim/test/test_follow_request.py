"""Tests for operator cancellation of target following."""

from dataclasses import dataclass
from typing import final

import pytest
from action_msgs.msg import GoalStatus
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.interfaces.pursuing import Decision, Stage
from robocell_sim.ros.implementations.command.requested import Requested
from robocell_sim.ros.messages import PoseStamped
from std_msgs.msg import String


@final
@dataclass(frozen=True)
class View:
    """Capture follow button labels."""

    labels: list[str]

    def button(self, text: str) -> None:
        self.labels.append(text)

    def status(self, text: str) -> None:
        pass

    def enabled(self, *, value: bool) -> None:
        pass


@pytest.mark.parametrize(
    ("stage", "immediate"),
    [("active", "cancel"), ("pending", "wait"), ("idle", "wait")],
)
def test_stop_cannot_restart_follow_when_the_cube_reappears(
    stage: Stage, immediate: Decision
) -> None:
    """Stop clears intent even if Nav2 has yet to accept the goal."""
    pursuit = [Pursuit(_intent="follow", _stage=stage, _visible=stage != "idle")]
    view = View([])
    decisions: list[Decision] = []
    request = Requested(
        [], pursuit, view, lambda: decisions.append(pursuit[0].decision())
    )
    request.stop()
    request.stop()
    if stage == "pending":
        pursuit[0] = pursuit[0].goal("active")
        decisions.append(pursuit[0].decision())
    pursuit[0] = pursuit[0].goal("idle")
    request.observe(PoseStamped())
    expected = (
        [immediate, "cancel", "wait"] if stage == "pending" else [immediate, "wait"]
    )
    assert_that(
        (decisions, view.labels),
        equal_to((expected, ["Follow cube"])),
        "Stop did not cancel Follow or a new sighting restarted it",
    )


def test_expired_search_cannot_restart_from_a_delayed_viewpoint() -> None:
    pursuit = [Pursuit(_intent="follow", _stage="viewpoint", _visible=True).sight(visible=True).seek()]
    request = Requested([], pursuit, View([]), lambda: None)
    request.status(String(data="search expired"))
    request.search(PoseStamped())
    assert_that(
        pursuit[0].goal("idle").decision(),
        equal_to("wait"),
        "a delayed viewpoint relaunched an expired search",
    )


@pytest.mark.parametrize("cancel", [Requested.stop, Requested.toggle])
def test_operator_cancellation_cannot_leave_a_search_goal_active(cancel) -> None:
    pursuit = [Pursuit(_intent="follow", _stage="idle", _visible=False)]
    request = Requested([], pursuit, View([]), lambda: None)
    request.observe(PoseStamped())
    request.search(PoseStamped())
    pursuit[0] = pursuit[0].goal("viewpoint")
    cancel(request)
    request.search(PoseStamped())
    assert_that(
        (pursuit[0].decision(), pursuit[0].goal("idle").decision()),
        equal_to(("cancel", "wait")),
        "operator cancellation left a viewpoint active or restarted the search",
    )


@pytest.mark.parametrize("status", [GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED])
def test_a_completed_search_without_a_sighting_waits_for_a_different_viewpoint(status: int) -> None:
    from nav2_msgs.action import NavigateToPose
    from rclpy.task import Future
    from robocell_sim.ros.implementations.command.navigated import Navigated

    pursuit = [Pursuit(_intent="follow", _stage="viewpoint", _visible=True, _search="active")]
    target = []
    view = View([])
    request = Requested(target, pursuit, view, lambda: None)
    blocked = PoseStamped()
    refreshed = PoseStamped()
    refreshed.header.stamp.sec = 1
    request.search(refreshed)
    failures = []
    action = Navigated(None, (target, [], pursuit), view, (lambda: None, request.lose, lambda fn: fn, failures.append))
    result = Future()
    result.set_result(NavigateToPose.Impl.GetResultService.Response(status=status))
    action.finished(result, blocked, search=True)
    request.search(blocked)
    waiting = pursuit[0].decision()
    alternate = PoseStamped()
    alternate.pose.position.x = 0.4
    request.search(alternate)
    assert_that(
        (failures, waiting, pursuit[0].decision()), equal_to(([blocked], "wait", "start")),
        "navigation did not report the failed viewpoint or resume with an alternative",
    )
