"""Presentation of shared navigation decisions."""

from hamcrest import assert_that, equal_to
from robocell_sim.display.implementations.control.feedback import Feedback
from robocell_sim.robot.implementations.following.pursuit import Pursuit
from robocell_sim.robot.implementations.following.returning import Return
from robocell_sim.ros.interfaces.navigation import Status

from test.labels import View


def test_home_disables_follow_and_offers_cancellation() -> None:
    """Home disables follow and offers cancellation."""
    follow: list[str] = []
    home: list[str] = []
    Feedback(View(follow.append), (View(home.append),))(
        Status(
            Pursuit(_intent="stop", _stage="idle", _visible=False).status(),
            "ready",
            (Return().event("request"), "waiting"),
            _released=True,
        ),
        available=True,
    )
    assert_that(
        (follow, home),
        equal_to((["Follow cube", "disabled"], ["Cancel home", "enabled"])),
        "Home did not keep exclusive control of the panel",
    )
