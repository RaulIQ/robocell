"""Tests for placing and observing scenario evidence in one frame."""

from hamcrest import assert_that, close_to, equal_to

from docs.following.execution import align, exposed, world
from docs.following.metrics import Pose, Sample, State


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


def test_exposed_rejects_an_obstacle_outside_the_camera_corridor() -> None:
    """A lateral obstacle does not start the navigation reaction timer."""
    state = State(Pose(0.0, 0.0, 0.0), Pose(0.0, 2.0, 0.0), Pose(0.5, 1.0, 0.0))
    assert_that(
        exposed(state),
        equal_to(False),
        "an obstacle outside the camera corridor triggered a reaction",
    )
