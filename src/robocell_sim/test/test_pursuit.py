"""Tests for safe following transitions around target loss and cancellation."""

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.interfaces.pursuing import Stage


@pytest.mark.parametrize(
    ("stage", "released"),
    [
        ("idle", True),
        ("pending", False),
        ("active", False),
        ("viewpoint", False),
        ("arrived", True),
        ("blocked", True),
    ],
)
def test_stopping_releases_navigation_only_after_the_goal_ends(
    stage: Stage, released: bool,
) -> None:
    pursuit = Pursuit(_intent="follow", _stage=stage, _visible=True)
    withdrawn = pursuit.toggle()
    assert_that(
        (withdrawn.stopping(), withdrawn.released()),
        equal_to((not released, released)),
        "Home did not respect the remaining navigation goal",
    )


def test_follow_waiting_for_a_target_cannot_release_navigation() -> None:
    assert_that(
        Pursuit(_intent="follow", _stage="idle", _visible=False).released(),
        equal_to(False),
        "Follow relinquished navigation while waiting for a target",
    )


def test_pursuit_resumes_only_with_a_fresh_observation_after_target_loss() -> (
    None
):
    """Loss cancels the active goal and a fresh sighting supplies a new one."""
    lost = Pursuit(_intent="follow", _stage="active", _visible=True).sight(
        visible=False
    )
    assert_that(
        (lost.decision(), lost.goal("idle").sight(visible=True).decision()),
        equal_to(("cancel", "start")),
        "following did not restart after a fresh observation",
    )


def test_pursuit_doesnt_resume_after_manual_cancellation() -> None:
    """An operator cancellation wins over later target observations."""
    assert_that(
        Pursuit(_intent="follow", _stage="active", _visible=True)
        .toggle()
        .goal("idle")
        .sight(visible=True)
        .decision(),
        equal_to("wait"),
        "following did not stay idle after manual cancellation",
    )


def test_pursuit_doesnt_start_duplicates_while_nav2_accepts_a_goal() -> None:
    """Repeated observations cannot submit duplicate goals during startup."""
    assert_that(
        Pursuit(_intent="stop", _stage="idle", _visible=False)
        .toggle()
        .sight(visible=True)
        .goal("pending")
        .decision(),
        equal_to("wait"),
        "following did not wait for Nav2 to accept the pending goal",
    )


def test_cancelled_search_cannot_restart_without_a_new_sighting() -> None:
    pursuit = Pursuit(_intent="follow", _stage="active", _visible=True)
    assert_that(
        pursuit.sight(visible=True).seek().toggle().toggle().seek().goal("idle").decision(),
        equal_to("wait"),
        "an old search resumed after cancellation",
    )


def test_reacquisition_replaces_an_active_search_with_a_follow_goal() -> None:
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    found = pursuit.sight(visible=True).seek().goal("viewpoint").sight(visible=True)
    assert_that(
        (found.decision(), found.goal("arrived").decision()),
        equal_to(("cancel", "start")),
        "reacquisition left the viewpoint active or failed to start following",
    )


def test_reaching_the_viewpoint_cannot_start_the_same_search_again() -> None:
    pursuit = Pursuit(_intent="follow", _stage="idle", _visible=False)
    assert_that(
        pursuit.sight(visible=True).seek().goal("arrived").seek().decision(),
        equal_to("wait"),
        "reaching the viewpoint relaunched the completed action",
    )
