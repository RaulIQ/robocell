"""Operator cancellation and delayed observations."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.interfaces.pursuing import Decision, Stage
from robocell_sim.ros.implementations.command.requested import Requested
from robocell_sim.ros.messages import PoseStamped


@pytest.mark.parametrize(
    ("stage", "immediate"),
    [("active", "cancel"), ("pending", "wait"), ("idle", "wait")],
)
def test_stop_cannot_restart_follow_when_the_cube_reappears(
    stage: Stage, immediate: Decision
) -> None:
    """Stop cannot restart follow when the cube reappears."""
    request = Requested(
        Pursuit(_intent="follow", _stage=stage, _visible=stage != "idle")
    )
    stopped = request.toggle()
    result = (stopped.snapshot()[0].response().goal("idle"), "ended", False)
    ended = stopped.goal(result).offer(PoseStamped(), search=False)
    assert_that(
        (
            stopped.snapshot()[0].status().decision(),
            ended.snapshot()[0].status().decision(),
        ),
        equal_to((immediate, "wait")),
        "Stop did not cancel Follow or a new sighting restarted it",
    )


def test_losing_the_target_cannot_erase_the_latest_timestamp() -> None:
    """Losing the target cannot erase the latest timestamp."""
    request = Requested(
        Pursuit(_intent="follow", _stage="idle", _visible=False)
    )
    observed = PoseStamped()
    observed.header.stamp.sec = 11
    lost = request.offer(observed, search=False).lose("lost")
    assert_that(
        lost.offer(PoseStamped(), search=True),
        equal_to(lost),
        "the last sighting did not survive a late viewpoint",
    )


def test_operator_cancellation_cannot_leave_a_search_goal_active() -> None:
    """Operator cancellation cannot leave a search goal active."""
    request = Requested(
        Pursuit(_intent="follow", _stage="idle", _visible=False)
    )
    visible = request.offer(PoseStamped(), search=False)
    offered = visible.offer(PoseStamped(), search=True)
    search = offered.goal(
        offered.snapshot()[0]
        .response()
        .event("sent")[0]
        .response()
        .event("accepted")
    )
    canceled = search.toggle().offer(PoseStamped(), search=True)
    assert_that(
        (
            canceled.snapshot()[0].status().decision(),
            canceled.snapshot()[0].response().goal("idle").status().decision(),
        ),
        equal_to(("cancel", "wait")),
        "cancellation did not stop the viewpoint search",
    )
