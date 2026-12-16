"""Presentation of shared navigation decisions."""

from hamcrest import assert_that, equal_to
from robocell_sim.display.implementations.control.follow_view import present
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.implementations.following.returning import Return
from robocell_sim.ros.interfaces.navigation import Status

from test.labels import View


def test_home_disables_follow_and_offers_cancellation() -> None:
    follow = View([])
    home = View([])
    present(
        Status(
            Pursuit(_intent="stop", _stage="idle", _visible=False),
            "ready",
            Return().event("request"),
            "waiting",
        ),
        follow,
        home,
        available=True,
    )
    assert_that(
        (follow.labels, home.labels),
        equal_to((["Follow cube", "disabled"], ["Cancel home", "enabled"])),
        "Home did not keep exclusive control of the panel",
    )
