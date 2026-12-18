"""Tests for waiting on camera observations before retrying navigation."""

from pathlib import Path

import yaml
from defusedxml import ElementTree
from hamcrest import assert_that, equal_to


def test_follow_waits_before_retrying_an_unreachable_goal() -> None:
    """A failed path halts the controller before a bounded wait and retry."""
    tree = ElementTree.parse(Path(__file__).parents[1] / "config/follow.xml")
    recovery = tree.findall("./BehaviorTree/RecoveryNode")[0]
    assert_that(
        (
            recovery.get("number_of_retries"),
            [child.tag for child in recovery],
            recovery.findall("Wait")[0].get("wait_duration"),
        ),
        equal_to(("120", ["PipelineSequence", "Wait"], "1.0")),
        "following did not wait before retrying an unavailable path",
    )


def test_follow_uses_the_waiting_tree() -> None:
    """The follow launch selects the tree that can await new observations."""
    launch = ElementTree.parse(
        Path(__file__).parents[1] / "launch/follow.launch.xml"
    )
    assert_that(
        launch.findall("./arg[@name='follow_tree']")[0].get("default"),
        equal_to("$(find-pkg-share robocell_sim)/config/follow.xml"),
        "the follow launch did not select its waiting behavior",
    )


def test_follow_holds_the_same_pose_as_the_controller() -> None:
    """Stop inside the position and yaw tolerances."""
    config = Path(__file__).parents[1] / "config"
    tree = ElementTree.parse(config / "follow.xml")
    guard = tree.findall(".//KeepRunningUntilFailure/Fallback/AtFollowPose")[0]
    checker = yaml.safe_load((config / "follow.yaml").read_text())[
        "controller_server"
    ]["ros__parameters"]["goal_checker"]
    assert_that(
        (float(guard.attrib["distance"]), float(guard.attrib["angle"])),
        equal_to((checker["xy_goal_tolerance"], checker["yaw_goal_tolerance"])),
        "holding the path did not use both controller tolerances",
    )


def test_follow_uses_the_selected_controller_with_camera_by_default() -> None:
    """Follow uses the selected controller and defaults to camera steering."""
    tree = ElementTree.parse(Path(__file__).parents[1] / "config/follow.xml")
    selection = tree.findall(".//ControllerSelector")
    assert_that(
        [
            (
                node.get("topic_name"),
                node.get("default_controller"),
                node.get("selected_controller")
                == tree.findall(".//FollowPath")[0].get("controller_id"),
            )
            for node in selection
        ],
        equal_to([("/follow/controller", "FollowPath", True)]),
        "Follow did not route bend and straight goals to the selected "
        "controller",
    )
