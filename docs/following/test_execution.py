"""Tests for placing and observing scenario evidence in one frame."""

from geometry_msgs.msg import Twist  # type: ignore[import-untyped]
from hamcrest import assert_that, close_to, equal_to
from nav_msgs.msg import OccupancyGrid, Odometry  # type: ignore[import-untyped]

from docs.following.execution import align, collector, exposed, launch, save_map, world
from docs.following.metrics import Pose, Sample, State
from docs.following.scenarios import collision_return, expansion


def test_world_restores_the_simulated_target_to_mujoco_coordinates() -> None:
    """The target's odometry pose converts back to its world position."""
    pose = world(0.43, -0.37, 0.2)
    assert_that(
        (pose.x, pose.y),
        (close_to(-1.67, 1e-12), close_to(-2.87, 1e-12)),
        "the target evidence did not use the common world frame",
    )


def test_align_removes_startup_and_rebases_evidence_time() -> None:
    """Scenario timing starts after prop command discovery, not process startup."""
    state = State(Pose(0.0, 0.0, 0.0), Pose(0.0, 1.0, 0.0), Pose(2.0, 2.0, 0.0))
    samples, events = align(
        [
            Sample(0.4, state, 0.0, (0.0, 0.0)),
            Sample(1.4, state, 0.0, (0.0, 0.0)),
        ],
        {"detection": [0.5, 1.2]},
        1.0,
    )
    assert_that(
        (
            [round(sample.moment, 12) for sample in samples],
            {
                name: [round(moment, 12) for moment in moments]
                for name, moments in events.items()
            },
        ),
        equal_to(([0.4], {"detection": [0.2]})),
        "startup discovery leaked into the scenario timeline",
    )


def test_slam_launch_uses_only_the_depth_camera() -> None:
    """Map expansion never re-enables the RPLIDAR scan path."""
    commandline = launch(expansion(), 174, False, slam=True)
    assert_that(
        (
            "scan_source:=depth" in commandline,
            any("scan_source:=lidar" in argument for argument in commandline),
        ),
        equal_to((True, False)),
        "the SLAM scenario did not preserve depth-only sensing",
    )


def test_save_map_preserves_the_occupancy_image(tmp_path) -> None:
    """The final SLAM grid is visible as an image and JSON metadata."""
    grid = OccupancyGrid()
    grid.info.resolution = 0.5
    grid.info.width = 2
    grid.info.height = 1
    grid.data = [0, 100]
    save_map(tmp_path, grid)
    assert_that(
        (tmp_path / "map_expansion.png").is_file(),
        equal_to(True),
        "the final occupancy map was not saved",
    )


def test_exposed_rejects_an_obstacle_outside_the_camera_corridor() -> None:
    """A lateral obstacle does not start the navigation reaction timer."""
    state = State(Pose(0.0, 0.0, 0.0), Pose(0.0, 2.0, 0.0), Pose(0.5, 1.0, 0.0))
    assert_that(
        exposed(state),
        equal_to(False),
        "an obstacle outside the camera corridor triggered a reaction",
    )


def test_collision_launch_enables_rtabmap_recovery() -> None:
    """The combined collision and Home run uses experimental RGB-D recovery."""
    assert_that(
        launch(collision_return(), 174, False, slam=True).count("recover:=true"),
        equal_to(1),
        "the collision scenario did not enable RTAB-Map recovery",
    )


def test_collector_retains_map_error_when_a_command_arrives() -> None:
    """Command sampling cannot discard the latest localization evidence."""
    evidence = collector(collision_return())
    evidence.localization(0.4)
    evidence.robot(Odometry())
    evidence.command(Twist())
    assert_that(
        evidence._samples[-1].map_error,
        equal_to(0.4),
        "a velocity command discarded the latest map-pose error",
    )
