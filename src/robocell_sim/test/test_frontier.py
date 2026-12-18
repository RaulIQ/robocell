"""Tests for goals selected against the current occupancy map."""

from collections import deque
from copy import deepcopy
from dataclasses import dataclass
from math import atan2, pi, sqrt
from typing import final, override

import pytest
from hamcrest import assert_that, close_to, contains_exactly, equal_to
from nav_msgs.msg import OccupancyGrid  # type: ignore[import-untyped]
from rclpy.time import Time
from robocell_sim.robot.implementations.following.approached import Approached
from robocell_sim.robot.implementations.following.traced import Traced
from robocell_sim.ros.implementations.pose.frontier import Frontiers
from robocell_sim.ros.implementations.pose.goal import Goal
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError
from robocell_sim.ros.interfaces.transforms import Transforms
from robocell_sim.ros.messages import PoseStamped, TransformStamped


@final
@dataclass(frozen=True)
class Frame(Transforms):
    """Provide a fixed transform between map and odometry."""

    _transform: TransformStamped

    @override
    def lookup_transform(
        self, target_frame: str, source_frame: str, time: Time
    ) -> TransformStamped:
        """Return the supplied transform for metric map coordinates."""
        result = deepcopy(self._transform)
        result.header.frame_id = target_frame
        result.child_frame_id = source_frame
        result.header.stamp = time.to_msg()
        return result


def grid(cells: tuple[int, ...], width: int) -> OccupancyGrid:
    """Create a one-meter grid with integer cell centers."""
    message = OccupancyGrid()
    message.header.frame_id = "map"
    message.info.resolution = 1.0
    message.info.width = width
    message.info.height = len(cells) // width
    message.info.origin.position.x = -0.5
    message.info.origin.position.y = -0.5
    message.data = list(cells)
    return message


def observation(x: float) -> PoseStamped:
    """Place an observed cube in the odometry frame."""
    message = PoseStamped()
    message.header.frame_id = "odom"
    message.pose.position.x = x
    return message


def planned(maps: deque[OccupancyGrid]) -> Goal:
    """Plan a one-meter approach on maps aligned with odometry."""
    return Goal(
        Frontiers(
            maps,
            Frame(TransformStamped()),
            Approached(1.0),
            list[bool]().append,
        )
    )


def test_the_robot_faces_the_cube_from_the_selected_frontier() -> None:
    """The selected frontier changes the arrival bearing."""
    maps = deque([grid((0, 99, -1, -1, 0, 0, 0, -1), 4)])
    goal = planned(maps)
    pose = goal(observation(3.0), (0.0, 0.0)).pose
    yaw = 2 * atan2(pose.orientation.z, pose.orientation.w)
    assert_that(
        (pose.position.x, pose.position.y, yaw),
        contains_exactly(2.0, 1.0, close_to(-pi / 4, 1e-8)),
        "the frontier pose did not face the observed cube",
    )


def test_the_frontier_faces_the_cube_in_odometry_on_a_rotated_map() -> None:
    """The map axes are a quarter turn from the observation frame."""
    maps = deque([grid((0, 99, -1, -1, 0, 0, 0, -1), 4)])
    transform = TransformStamped()
    transform.transform.rotation.z = sqrt(0.5)
    transform.transform.rotation.w = sqrt(0.5)
    goal = Goal(
        Frontiers(maps, Frame(transform), Approached(1.0), list[bool]().append)
    )
    target = observation(0.0)
    target.pose.position.y = -3.0
    rotation = goal(target, (0.0, 0.0)).pose.orientation
    assert_that(
        2 * atan2(rotation.z, rotation.w),
        close_to(-3 * pi / 4, 1e-8),
        "the frontier bearing did not use the odometry frame",
    )


def test_a_reachable_approach_keeps_the_direct_pose() -> None:
    """The map preserves the precise stand-off position and bearing."""
    maps = deque([grid((0, 0, 0, -1), 4)])
    direct = Approached(1.0)
    goal = Goal(
        Frontiers(maps, Frame(TransformStamped()), direct, list[bool]().append)
    )
    target = observation(3.2)
    target.pose.position.y = 0.41
    assert_that(
        goal(target, (0.0, 0.0)),
        equal_to(Goal(direct)(target, (0.0, 0.0))),
        "the reachable goal did not retain the direct pose",
    )


def test_frontier_goal_stays_on_the_reachable_side_of_unknown_space() -> None:
    """An unknown cube produces a goal on the connected map frontier."""
    maps = deque([grid((0, 0, 0, -1, -1, 0, 99, 99, -1, 0), 5)])
    goal = planned(maps)
    assert_that(
        goal(observation(4.0), (0.0, 0.0)).pose.position.x,
        equal_to(2.0),
        "the unknown target did not produce a reachable frontier goal",
    )


def test_frontier_goal_keeps_a_reachable_approach_to_an_unknown_cube() -> None:
    """A reachable stand-off point allows following an unmapped cube."""
    maps = deque([grid((0, 0, 0, -1), 4)])
    goal = planned(maps)
    assert_that(
        goal(observation(3.2), (0.0, 0.0)).pose.position.x,
        equal_to(2.2),
        "the planner did not approach the unknown cube",
    )


def test_frontier_goal_rejects_a_disconnected_target() -> None:
    """An isolated frontier cannot be offered to Nav2."""
    maps = deque([grid((0, 99, 0, -1), 4)])
    goal = planned(maps)
    with pytest.raises(UnreachableError):
        goal(observation(3.0), (0.0, 0.0))


def test_frontier_goal_checks_approach_even_when_cube_is_known() -> None:
    """A mapped cube can still have an unmapped stand-off point."""
    maps = deque([grid((0, 0, -1, 0), 4)])
    goal = planned(maps)
    assert_that(
        goal(observation(3.0), (0.0, 0.0)).pose.position.x,
        equal_to(1.0),
        "the planner did not stop at the frontier",
    )


def test_frontier_goal_switches_when_the_map_connects_the_approach() -> None:
    """A map update restores following without a new cube observation."""
    maps = deque([grid((0, 0, -1, -1), 4)])
    goal = planned(maps)
    target = observation(3.2)
    boundary = goal(target, (0.0, 0.0)).pose.position.x
    maps.append(grid((0, 0, 0, -1), 4))
    assert_that(
        (boundary, goal(target, (0.0, 0.0)).pose.position.x),
        equal_to((1.0, 2.2)),
        "newly mapped free space did not restore the ordinary approach",
    )


def test_a_trail_bend_cannot_be_reported_as_a_frontier() -> None:
    """A turn in mapped space keeps ordinary following active."""
    modes: list[bool] = []
    trail = ((1.0, 0.0), (1.5, 0.0), (2.0, 0.0), (2.0, 0.5))
    target = observation(2.0)
    target.pose.position.y = 0.5
    goal = Goal(
        Frontiers(
            deque([grid((0, 0, 0, 0), 4)]),
            Frame(TransformStamped()),
            lambda point, robot: Traced(trail, 1.0)(point, robot)[0],
            modes.append,
        )
    )
    goal(target, (0.0, 0.0))
    assert_that(
        modes,
        equal_to([False]),
        "the planner did not distinguish a reachable bend from a frontier",
    )


def test_only_map_substitution_reports_a_frontier() -> None:
    """Only an alternative chosen from the map is a frontier."""
    maps = deque([grid((0, 0, -1, -1), 4)])
    modes: list[bool] = []
    goal = Goal(
        Frontiers(
            maps, Frame(TransformStamped()), Approached(1.0), modes.append
        )
    )
    target = observation(3.2)
    goal(target, (0.0, 0.0))
    maps.append(grid((0, 0, 0, -1), 4))
    goal(target, (0.0, 0.0))
    assert_that(
        modes,
        equal_to([True, False]),
        "the planner did not report both choices",
    )
