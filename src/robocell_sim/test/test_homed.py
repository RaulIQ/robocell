"""Tests for returning to the initial pose through the current SLAM map."""

from dataclasses import dataclass
from typing import final, override

from geometry_msgs.msg import TransformStamped  # type: ignore[import-untyped]
from hamcrest import assert_that, equal_to
from robocell_sim.display.interfaces.follow_view import FollowView
from robocell_sim.ros.implementations.command.homed import (
    HOME_CONTROLLER,
    HOME_TREE,
    Homed,
)
from robocell_sim.ros.messages import Buffer, Header, PoseStamped


@final
@dataclass(frozen=True)
class View(FollowView):
    """Retain status messages for assertions."""

    texts: list[str]

    @override
    def status(self, text: str) -> None:
        self.texts.append(text)

    @override
    def button(self, text: str) -> None:
        """Accept button text."""

    @override
    def enabled(self, *, value: bool) -> None:
        """Accept the enabled state."""


def test_homed_keeps_the_goal_anchored_in_the_slam_map() -> None:
    """Keep the spawn pose from before the localization correction."""
    buffer = Buffer()
    transform = TransformStamped(
        header=Header(frame_id="map"), child_frame_id="odom"
    )
    transform.transform.translation.x = 1.0
    transform.transform.translation.y = 2.0
    transform.transform.rotation.w = 1.0
    buffer.set_transform_static(transform, "test")
    poses: list[PoseStamped] = []
    home = Homed(buffer, poses.append, View([]), [])
    home.observe()
    transform.transform.translation.x = -3.2
    transform.transform.translation.y = 5.4
    buffer.set_transform_static(transform, "test")
    home.observe()
    home.home()
    assert_that(
        (
            poses[0].header.frame_id,
            poses[0].pose.position.x,
            poses[0].pose.position.y,
        ),
        equal_to(("map", 1.0, 2.0)),
        "the home goal did not retain the spawn position",
    )


def test_home_uses_its_own_controller_without_target_scoring() -> None:
    """Home cannot let ArUco override its navigation goal."""
    assert_that(
        (HOME_CONTROLLER, HOME_TREE.endswith("/config/home.xml")),
        equal_to(("HomePath", True)),
        "the home action did not select the independent controller",
    )


def test_homed_waits_for_a_map_transform() -> None:
    """A map-less robot cannot be given a misleading home goal."""
    poses: list[PoseStamped] = []
    Homed(Buffer(), poses.append, View([]), []).home()
    assert_that(
        poses,
        equal_to([]),
        "the home goal was sent without a map transform",
    )
