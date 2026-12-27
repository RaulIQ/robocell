"""Tests for placing and observing scenario evidence in one frame."""

import math

import pytest
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist  # type: ignore[import-untyped]
from hamcrest import assert_that, close_to, equal_to
from nav_msgs.msg import OccupancyGrid, Odometry  # type: ignore[import-untyped]
from rclpy.clock import Clock
from robocell_sim.ros.messages import Buffer
from std_msgs.msg import String

from docs.following.execution import (
    Audit,
    align,
    collector,
    exposed,
    launch,
    map_correction,
    obstacle_origin,
    save_map,
    world,
)
from docs.following.metrics import Pose, Sample, State
from docs.following.scenarios import (
    collision_return,
    command,
    corridor,
    expansion,
    scenarios,
    target_origin,
    trials,
)


def test_world_restores_the_simulated_target_to_mujoco_coordinates() -> None:
    """The target's odometry pose converts back to its world position."""
    pose = world(0.43, -0.37, 0.2)
    assert_that(
        (pose.x, pose.y),
        (close_to(-1.67, 1e-12), close_to(-2.87, 1e-12)),
        "the target evidence did not use the common world frame",
    )


def test_localization_trace_reads_the_current_map_correction() -> None:
    """Match evidence carries the same map transform used by recovery."""
    buffer = Buffer()
    transform = TransformStamped()
    transform.header.frame_id = "map"
    transform.child_frame_id = "odom"
    transform.transform.translation.x = 1.25
    transform.transform.translation.y = -0.75
    transform.transform.rotation.w = 1.0
    buffer.set_transform_static(transform, "test")
    assert_that(
        map_correction(buffer),
        equal_to((1.25, -0.75, 0.0)),
        "localization trace did not read the current map correction",
    )


def test_align_removes_startup_and_rebases_evidence_time() -> None:
    """Scenario timing starts after prop command discovery, not process startup."""
    state = State(Pose(0.0, 0.0, 0.0), Pose(0.0, 1.0, 0.0), Pose(2.0, 2.0, 0.0))
    samples, events = align(
        [
            Sample(0.4, state, 0.0, (0.0, 0.0)),
            Sample(1.4, state, 0.0, (0.0, 0.0)),
        ],
        {"detection": [0.5, 1.2], "recovery_cells": [140.0]},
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
        equal_to(([0.4], {"detection": [0.2], "recovery_cells": [140.0]})),
        "startup discovery leaked into the scenario timeline",
    )


def test_slam_launch_uses_only_the_depth_camera() -> None:
    """The launch no longer has a sensor selection switch."""
    commandline = launch(expansion(), 174, False, slam=True)
    assert_that(
        any(argument.startswith("scan_source:=") for argument in commandline),
        equal_to(obj=False),
        "the scenario still requested a separate scan source",
    )


def test_costmap_evidence_cannot_be_mistaken_for_a_sensor_map() -> None:
    trace = []
    audit = Audit(collector(expansion()), trace, lambda: 0.0, Clock())
    audit.mapping(OccupancyGrid(data=[-1, 100]), "costmap")
    assert_that(trace[0]["event"], equal_to("costmap"), "The planner grid lost its source")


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


def test_collision_launch_can_disable_recovery() -> None:
    """The collision fixture can isolate recovery from database reuse."""
    assert_that(
        launch(
            collision_return(), 174, False, slam=True, recovery=False
        ).count("recover:=false"),
        equal_to(1),
        "the collision scenario did not allow disabled RTAB-Map recovery",
    )


def test_fresh_mapping_selects_clouds_without_the_recovery_node() -> None:
    """The autonomous mapping fixture matches the fresh container profile."""
    assert_that(
        launch(collision_return(), 175, False, slam=True, recovery=False).count(
            "depth_cloud:=true"
        ),
        equal_to(1),
        "fresh mapping required the recovery node to select depth clouds",
    )


def test_collision_launch_can_select_the_landmark_experiment() -> None:
    """The same collision fixture can run with and without added landmarks."""
    assert_that(
        (
            launch(
                collision_return(), 174, False, slam=True, landmarks=True
            ).count("landmarks:=true"),
            launch(collision_return(), 174, False, slam=True).count(
                "landmarks:=false"
            ),
        ),
        equal_to((1, 1)),
        "the collision scenario did not expose the landmark experiment",
    )


def test_collector_retains_map_error_when_a_command_arrives() -> None:
    """Command sampling cannot discard the latest localization evidence."""
    evidence = collector(collision_return())
    evidence.localization(0.4, 0.95)
    evidence.robot(Odometry())
    evidence.command(Twist())
    assert_that(
        evidence._samples[-1].map_error,
        equal_to(0.4),
        "a velocity command discarded the latest map-pose error",
    )


def test_collision_fixture_requests_recovery_at_impact() -> None:
    """The scenario supplies the impact trigger independently of wheel slip."""
    assert_that(
        launch(collision_return(), 174, False, slam=True).count("detect_slip:=false"),
        equal_to(1),
        "the collision scenario depended on automatic slip detection",
    )


def test_saved_planar_maps_keep_their_registration_geometry(tmp_path) -> None:
    """An existing database keeps its planar scans during recovery."""
    database = tmp_path / "session.db"
    database.touch()
    assert_that(
        "depth_cloud:=true" in launch(
            collision_return(), 175, False, slam=True, database=database
        ),
        equal_to(False),
        "reusing a saved planar map switched its scan geometry",
    )


def test_headless_corridor_uses_the_interactive_workshop_camera_profile() -> None:
    assert_that(
        "interactive_rgbd:=true" in launch(corridor(), 201, False, slam=True),
        equal_to(True),
        "the corridor ran with a different camera cadence from the operator's workshop",
    )


@pytest.mark.parametrize("fusion", [False, True])
@pytest.mark.parametrize("interactive", [False, True])
def test_pallet_drives_use_the_workshop_camera_with_and_without_fusion(
    fusion: bool, interactive: bool
) -> None:
    """Keep the same camera cadence for both sides of the drift comparison."""
    assert_that(
        launch(
            collision_return(), 175, False, slam=True, recovery=False,
            depth_cloud=True, visual_fusion=fusion, interactive=interactive,
        ).count("interactive_rgbd:=true"),
        equal_to(1),
        "the headless pallet drive did not use the workshop camera exactly once",
    )


def test_loss_obscures_the_moving_cube_without_driving_through_it() -> None:
    """The obstacle must cross the camera ray and clear it again."""
    scenario = scenarios()[2]
    cube, lane, _ = target_origin(scenario)
    obstacle = obstacle_origin(scenario)
    x, y = obstacle.x, obstacle.y
    clearance = []
    hidden = []
    for tick in range(int(scenario.duration * 10)):
        target, motion = command(scenario, tick / 10)
        cube += target[0] / 10
        x += motion[0] * math.cos(obstacle.yaw) / 10
        y += motion[0] * math.sin(obstacle.yaw) / 10
        clearance.append(math.hypot(x - cube, y - lane))
        hidden.append(-2.1 < x < cube and abs(y - lane) < 0.1)
    assert_that(
        (min(clearance) > 0.3, hidden[0], any(hidden), hidden[-1]),
        equal_to((True, False, True, False)),
        "the obstacle overlapped the cube or failed to hide and reveal it",
    )


def test_planner_decisions_cannot_turn_a_trail_bend_into_a_frontier() -> None:
    evidence = collector(expansion())
    for mode in ("trail", "frontier", "direct"):
        evidence.goal(String(data=mode))
    assert_that(
        (len(evidence._events["frontier_goal"]), len(evidence._events["direct_goal"])),
        equal_to((1, 1)),
        "a trail bend counted as a direct goal or frontier",
    )


def test_scoring_retains_the_home_verdict_without_running_ros(tmp_path) -> None:
    from action_msgs.msg import GoalStatus

    from docs.following.execution import Recording, score

    scenario = collision_return()
    recording = Recording(collector(scenario))
    recording.localization.results.append((GoalStatus.STATUS_SUCCEEDED, 0.41))
    result = score(
        scenario, tmp_path, recording, beginning=2.7, completed=True,
        recovery=False, visual_fusion=False,
    )
    assert_that(
        "Nav2 reported Home success outside the 0.25 m tolerance" in result.outcome["failures"],
        equal_to(True),
        "scoring ignored a Home success outside the physical tolerance",
    )


def test_standing_at_the_target_cannot_prove_a_direct_approach() -> None:
    evidence = collector(expansion())
    evidence.target(PoseStamped())
    evidence.goal(String(data="direct"))
    assert_that(
        evidence._events["direct_goal"],
        equal_to([]),
        "a stationary goal within the stand-off distance counted as an approach",
    )


def test_occlusion_trials_use_only_the_requested_workshop() -> None:
    assert_that(
        [
            arg for arg in launch(trials()[0], 284, False, slam=True)
            if arg.startswith(("fixture:=", "corridor:=", "search_timeout:="))
        ],
        equal_to(["fixture:=bends", "search_timeout:=16.0"]),
        "the test did not preserve the production deadline in the selected workshop",
    )


def test_contact_trace_preserves_the_physical_obstacle_name() -> None:
    trace = []
    evidence = collector(trials()[0])
    Audit(evidence, trace, lambda: 0.0, Clock()).contact(String(data="screen"))
    assert_that(
        (trace[0]["data"], len(evidence._events["contact"])),
        equal_to(("screen", 1)),
        "the physical contact did not reach both the trace and the safety check",
    )


def test_spawn_relative_truth_preserves_the_cube_on_the_offset_layout() -> None:
    from docs.following.scenarios import robot_origin

    scenario = next(s for s in trials() if s.name == "offset_hidden")
    evidence = collector(scenario)
    message = PoseStamped()
    message.pose.position.x = 1.0
    message.pose.position.y = 0.46
    evidence.target(message, robot_origin(scenario))
    assert_that(
        evidence._state[0].target,
        equal_to(Pose(-1.1, -2.2, 0)),
        "the shifted odometry frame displaced the physical target",
    )


def test_predictive_launch_keeps_the_search_control_unchanged() -> None:
    options = launch(trials()[0], 284, False, slam=True, predictive=True)
    options.remove("predictive:=true")
    assert_that(
        options,
        equal_to(launch(trials()[0], 284, False, slam=True)),
        "predictive recovery changed the paired fixture",
    )


def test_predictive_can_launch_with_an_externally_supplied_map() -> None:
    assert_that(
        [
            option for option in launch(
                trials()[0], 284, False, slam=True, predictive=True,
                full_map=True, visual_fusion=True,
            )
            if option.startswith(("slam:=", "predictive:=", "full_map:=", "visual_fusion:="))
        ],
        equal_to(["predictive:=true", "full_map:=true", "slam:=true", "visual_fusion:=false"]),
        "The fixed map did not retain map-based prediction with wheel odometry",
    )


@pytest.mark.parametrize("full_map", [False, True])
def test_controlled_loss_redirects_actual_marker_observations(full_map: bool) -> None:
    from docs.following.scenarios import single_bend_outage

    assert_that(
        "target_observation:=/validation/target" in launch(
            single_bend_outage(), 284, False, slam=True, predictive=True,
            full_map=full_map,
        ),
        equal_to(True),
        "The controlled loss did not use the detector output",
    )


def test_travel_starts_the_operator_cancel_clock_only_for_a_goal() -> None:
    evidence = collector(trials()[0])
    audit = Audit(evidence, [], lambda: 0.0, Clock())
    for data in ('{"action":"hold"}', '{"action":"travel","goal":[1,2,3]}'):
        audit.prediction(String(data=data))
    assert_that(
        evidence._events["search"],
        equal_to([evidence.moment()]),
        "predictive travel did not trigger the operator cancellation timer",
    )


def test_execution_wakes_the_operator_monitor_only_for_a_running_turn() -> None:
    from action_msgs.msg import GoalStatus, GoalStatusArray

    trace: list[dict[str, object]] = []
    evidence = collector(trials()[0])
    audit = Audit(evidence, trace, lambda: 0.0, Clock())
    for status in (1, 2, 5):
        audit.spin(GoalStatusArray(status_list=[GoalStatus(status=status)]))
    assert_that(
        len(evidence._events["spin_executing"]), equal_to(1),
        "a pending or terminal action triggered the operator monitor",
    )


def test_operator_uses_the_recorded_spin_and_stamps_one_stop_on_the_simulation_clock() -> None:
    from action_msgs.msg import GoalStatus, GoalStatusArray

    from docs.following.execution import Recording
    from docs.following.scenarios import rotations

    recording = Recording(collector(next(s for s in rotations() if s.name == "spin_cancel")))
    audit = Audit(recording.evidence, recording.trace, lambda: 0.0, Clock())
    audit.spin(GoalStatusArray(status_list=[GoalStatus(status=2)]))
    start = recording.trace[-1]["receipt_ns"] / 1e9
    calls: list[str] = []
    for index, angle in enumerate((0.3, 0.32, 0.38, 0.45), 1):
        recording.trace.append({
            "event": "pose", "time": start + 0.1 * index, "odom_from_base": [0, 0, angle],
        })
        recording.interrupt(lambda: calls.append("stop"), 3480000000 + index * 100000000)
    assert_that(
        (calls, recording.evidence._events["cancel"]), equal_to((["stop"], [3.78])),
        "the operator did not record exactly one command at the threshold crossing",
    )
