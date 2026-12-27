"""Tests for safety and following metrics derived from recorded evidence."""

from dataclasses import replace
from math import pi

from hamcrest import assert_that, close_to, equal_to, has_item, is_not

from docs.following.metrics import (
    Pose,
    Sample,
    State,
    gates,
    hidden,
    measure,
    odometry,
    passage,
    reaction,
    stopping,
    tracking,
)
from docs.following.scenarios import (
    LIMITS,
    Limits,
    Scenario,
    collision_return,
    corridor,
)


def test_home_counts_seven_featureless_frames_between_velocities() -> None:
    """Reproduce the seed 175 gap during the last turn at Home."""
    reports = {
        48.280: (False, 43, 44),
        48.382: (True, 0, 31),
        **dict.fromkeys(
            (48.450, 48.586, 48.654, 48.756, 48.858, 48.960, 49.062),
            (True, 0, 0),
        ),
        49.164: (True, 0, 2),
        49.232: (False, 0, 24),
        49.334: (True, 17, 24),
        49.436: (False, 0, 72),
        49.538: (False, 49, 119),
    }
    scores = odometry(
        reports,
        {48.280, 49.538},
        1.68,
        {"home_goal": [48.1], "home_result": [49.8]},
    )
    assert_that(
        (
            round(scores["home_visual_gap_s"], 3),
            round(scores["home_visual_gap_start_s"], 3),
            round(scores["home_visual_gap_end_s"], 3),
            scores["home_visual_gap_reports"],
            scores["home_visual_gap_zero_features"],
        ),
        equal_to((1.258, 46.6, 47.858, 12, 7)),
        "Home did not retain the capture times and feature counts",
    )


def test_home_excludes_reports_before_dispatch_and_at_the_result() -> None:
    """Count the dispatch frame and exclude the result frame."""
    scores = odometry(
        {37.8: (False, 81, 92), 38.1: (True, 0, 0), 40.2: (False, 42, 75)},
        {37.8, 40.2},
        1.53,
        {"home_goal": [38.1], "home_result": [40.2]},
    )
    assert_that(
        (
            scores["home_visual_reports"],
            scores["home_visual_gap_zero_features"],
        ),
        equal_to((1, 1)),
        "Home did not count the dispatch frame alone",
    )


def test_unfinished_home_cannot_claim_a_measured_gap() -> None:
    """Home requires both the start and end of its observation window."""
    assert_that(
        "home_visual_gap_s"
        in odometry({}, set(), 1.83, {"home_goal": [37.9], "home_result": []}),
        is_not(True),
        "Unfinished Home did not omit the visual gap",
    )


def test_earlier_delays_cannot_hide_a_gap_in_the_pallet_retreat() -> None:
    """A retreat has its own tracking window."""
    assert_that(
        odometry(
            {
                14.5: (False, 32, 54),
                16.4: (False, 61, 93),
                16.8: (False, 47, 52),
            },
            {14.5, 16.4, 16.8},
            2.0,
            {},
        )["retreat_visual_gap_s"],
        close_to(1.9, 1e-9),
        "Retreat did not exclude delays before reversal",
    )


def test_velocity_coverage_requires_a_matching_tracking_report() -> None:
    """A velocity requires a successful report at the same instant."""
    assert_that(
        tracking(
            {3.15: (False, 67, 82), 3.27: (True, 0, 7), 3.43: (False, 29, 55)},
            {3.15, 3.27, 3.44},
            3.1,
            3.5,
        )["visual_coverage"],
        close_to(1 / 3, 1e-9),
        "Coverage did not exclude lost or unmatched velocities",
    )


def test_visual_gaps_include_the_untracked_end_of_the_drive() -> None:
    """The final interval ends at the phase boundary."""
    assert_that(
        tracking(
            {2.7: (False, 35, 91), 2.9: (False, 54, 72), 4.7: (False, 75, 96)},
            {4.7, 2.9, 2.7},
            2.5,
            4.1,
        )["visual_gap_s"],
        close_to(1.2, 1e-9),
        "Coverage did not include the gap after the final velocity",
    )


def test_missing_reports_leave_the_whole_drive_untracked() -> None:
    """An empty interval has no velocity coverage."""
    assert_that(
        tracking({}, set(), 4.13, 6.58)["visual_gap_s"],
        close_to(2.45, 1e-9),
        "a drive without reports did not expose a continuous gap",
    )


def test_inlier_statistics_include_failed_registrations_during_the_drive() -> (
    None
):
    """The median includes lost frames but excludes other phases."""
    assert_that(
        tracking(
            {
                1.8: (False, 134, 168),
                2.3: (True, 0, 0),
                2.4: (False, 48, 77),
                3.0: (False, 56, 80),
            },
            {2.4},
            2.0,
            3.0,
        )["visual_median_inliers"],
        equal_to(24.0),
        "The median did not include all in-window inlier counts",
    )


def sample(moment: float, speed: float, separation: float = 1.0) -> Sample:
    """Create one irregular evidence sample."""
    return Sample(
        moment,
        State(
            Pose(0.0, 0.0, 0.0), Pose(0.0, separation, 0.0), Pose(2.0, 2.0, 0.0)
        ),
        speed,
        (speed, 0.0),
    )


def test_metrics_measure_the_median_steady_following_distance() -> None:
    """A transient distance outside the window does not change the result."""
    scenario = Scenario("moving_stop", 24.0, (), (1.0, 3.0))
    samples = [
        sample(0.0, 0.1, 3.0),
        sample(1.0, 0.1, 0.93),
        sample(2.0, 0.1, 1.07),
        sample(3.0, 0.0, 0.97),
    ]
    assert_that(
        measure(scenario, samples, {})["distance_m"],
        close_to(0.97, 1e-12),
        "the steady following distance was not the final median",
    )


def test_stopping_includes_the_detection_stale_interval() -> None:
    """Stopping latency starts at the last valid camera observation."""
    samples = [sample(1.0, 0.2), sample(1.4, 0.1), sample(1.8, 0.0)]
    assert_that(
        stopping(samples, [0.7, 1.0], [1.5]),
        close_to(0.8, 1e-12),
        "Stopping time did not include the stale observation interval",
    )


def test_metrics_measure_recovery_from_a_fresh_observation_to_motion() -> None:
    """Recovery ends only when the robot really moves again."""
    scenario = Scenario("loss_recovery", 30.0, (), None)
    events = {"detection": [1.0, 3.2], "loss": [1.5]}
    samples = [sample(3.1, 0.0), sample(3.3, 0.0), sample(4.1, 0.04)]
    assert_that(
        measure(scenario, samples, events)["recovery_s"],
        close_to(0.9, 1e-12),
        "the recovery metric did not wait for physical motion",
    )


def test_reaction_includes_braking_already_started_when_obstacle_appears() -> (
    None
):
    """Early braking counts as an immediate reaction."""
    samples = [sample(1.0, 0.18), sample(2.0, 0.06), sample(3.0, 0.07)]
    assert_that(
        reaction(samples, [3.0]),
        close_to(0.0, 1e-12),
        "The reaction did not account for ongoing braking",
    )


def test_unreachable_requires_a_stop_without_requiring_target_loss() -> None:
    """A visible target can be unreachable without any contact."""
    scenario = Scenario("unreachable", 32.0, (), None)
    assert_that(
        gates(
            scenario,
            {"contacts": 0.0, "stopped": 1.0},
            Limits((0.7, 1.3), 1.0, 1.5, 3.0),
        ),
        equal_to([]),
        "The robot could not stop without losing sight of the target",
    )


def test_map_expansion_requires_map_growth_and_normal_following() -> None:
    """The robot follows normally while the background map grows."""
    scenario = Scenario("map_expansion", 40.0, (), (30.0, 38.0))
    assert_that(
        gates(
            scenario,
            {
                "contacts": 0.0,
                "distance_m": 1.0,
                "map_growth_cells": 42.0,
                "frontier_goals": 1.0,
                "direct_goals": 1.0,
            },
            Limits((0.7, 1.3), 1.0, 1.5, 3.0),
        ),
        equal_to([]),
        "Map expansion did not accept complete evidence",
    )


def test_map_expansion_rejects_direct_goals_without_a_frontier() -> None:
    """Map growth cannot substitute for an intermediate frontier goal."""
    scenario = Scenario("map_expansion", 40.0, (), (30.0, 38.0))
    assert_that(
        gates(
            scenario,
            {
                "contacts": 0.0,
                "distance_m": 1.0,
                "map_growth_cells": 42.0,
                "frontier_goals": 0.0,
                "direct_goals": 1.0,
            },
            LIMITS,
        ),
        equal_to(["map expansion did not use a reachable frontier goal"]),
        "Map expansion did not reject a missing frontier",
    )


def test_home_return_records_a_temporary_localization_error() -> None:
    """A later correction cannot hide a position error during the turn."""
    samples = [
        sample(0.1, 0.0),
        replace(sample(17.37, 0.0), map_error=0.263),
        replace(sample(38.12, 0.0), map_error=0.007),
    ]
    assert_that(
        measure(Scenario("home_return", 45.0, (), None), samples, {}).get(
            "peak_map_error_m"
        ),
        equal_to(0.263),
        "The report did not retain the peak localization error",
    )


def test_home_return_requires_arrival_and_map_growth() -> None:
    """The robot must reach its start while the background map grows."""
    scenario = Scenario("home_return", 35.0, (), None)
    assert_that(
        gates(
            scenario,
            {"contacts": 0.0, "home_error_m": 0.2, "map_growth_cells": 30.0},
            Limits((0.7, 1.3), 1.0, 1.5, 3.0),
        ),
        equal_to([]),
        "Home did not accept a return with map growth",
    )


def test_gates_reject_any_robot_contact() -> None:
    """A scenario cannot pass after touching an obstacle."""
    scenario = Scenario("moving_stop", 24.0, (), (1.0, 3.0))
    failures = gates(
        scenario,
        {"distance_m": 1.0, "contacts": 1.0},
        Limits((0.7, 1.3), 1.0, 1.5, 3.0),
    )
    assert_that(
        failures,
        equal_to(["robot contacts: 1, expected 0"]),
        "The gates did not reject a robot contact",
    )


def test_collision_return_requires_pose_recovery_and_actual_home_arrival() -> (
    None
):
    """A growing map alone cannot hide an uncorrected collision drift."""
    scenario = collision_return()
    metrics = measure(
        scenario,
        [
            Sample(10.0, sample(10.0, 0.0).state, 0.0, (0.26, 0.0), 0.8, 0.88),
            Sample(28.0, sample(28.0, 0.0).state, 0.0, (0.0, 0.0), 0.12),
        ],
        {
            "contact": [8.0],
            "pallet": [8.0],
            "recovering": [8.5],
            "recovered": [24.0],
            "home_goal": [36.0],
            "free_cells": [100.0, 180.0, 240.0],
            "recovery_cells": [180.0],
        },
    )
    metrics["home_error_m"] = 0.1
    assert_that(
        gates(scenario, metrics, LIMITS),
        equal_to([]),
        "The robot could not return after pose recovery",
    )


def test_collision_return_requires_new_map_cells_after_recovery() -> None:
    """Earlier map growth cannot substitute for resumed mapping."""
    metrics = measure(
        collision_return(),
        [
            Sample(10.0, sample(10.0, 0.0).state, 0.0, (0.26, 0.0), 0.8, 0.88),
            Sample(28.0, sample(28.0, 0.0).state, 0.0, (0.0, 0.0), 0.12),
        ],
        {
            "contact": [8.0],
            "pallet": [8.0],
            "recovering": [8.5],
            "recovered": [24.0],
            "home_goal": [36.0],
            "free_cells": [100.0, 240.0, 235.0],
            "recovery_cells": [240.0],
        },
    )
    metrics["home_error_m"] = 0.1
    assert_that(
        gates(collision_return(), metrics, LIMITS),
        equal_to(["map did not grow after localization recovery"]),
        "the collision scenario did not reject a shrinking map after recovery",
    )


def test_mapping_drift_requires_correction_without_a_recovery_signal() -> None:
    """Continuous SLAM proves correction and map growth without mode changes."""
    assert_that(
        gates(
            collision_return(),
            {
                "pallet_contacts": 23.0,
                "impact_error_m": 0.97,
                "recovered_error_m": 0.047,
                "home_error_m": 0.11,
                "home_start_m": 0.53,
                "map_growth_cells": 371.0,
                "mapping_growth_cells": 83.0,
                "mapping_matches": 3.0,
            },
            LIMITS,
            recovery=False,
        ),
        equal_to([]),
        "Continuous mapping could not recover without an external signal",
    )


def test_mapping_drift_cannot_pass_without_map_matches() -> None:
    """An accurate final pose alone cannot demonstrate a map correction."""
    assert_that(
        gates(collision_return(), {}, LIMITS, recovery=False),
        has_item("mapping did not accept a match after impact and before Home"),
        "Continuous mapping did not require a match after impact",
    )


def test_mapping_drift_cannot_pass_without_continued_map_growth() -> None:
    """A map built before the correction cannot prove continued mapping."""
    assert_that(
        gates(
            collision_return(),
            {"map_growth_cells": 800.0},
            LIMITS,
            recovery=False,
        ),
        has_item("map did not grow after the corrected Home pose"),
        "Continuous mapping did not require growth after correction",
    )


def test_mapping_drift_cannot_use_an_explicit_recovery() -> None:
    """The autonomous mapping run cannot be rescued by the recovery service."""
    assert_that(
        gates(
            collision_return(), {"recovery_events": 1.0}, LIMITS, recovery=False
        ),
        has_item("continuous mapping received a recovery notification"),
        "Continuous mapping did not reject an explicit recovery",
    )


def test_mapping_evidence_excludes_matches_outside_the_impact_interval() -> (
    None
):
    """Only matches between impact and Home support correction."""
    metrics = measure(
        collision_return(),
        [],
        {
            "pallet": [8.26],
            "match": [4.1, 23.7, 29.8, 39.2],
            "home_goal": [36.0],
            "free_cells": [100.0, 180.0, 267.0],
            "home_cells": [180.0],
        },
    )
    assert_that(
        (metrics["mapping_matches"], metrics["mapping_growth_cells"]),
        equal_to((2.0, 87.0)),
        "Mapping did not limit matches and growth to the impact window",
    )


def test_collision_return_measures_pose_when_home_is_sent() -> None:
    """A late recovery must be measured before the actual return starts."""
    state = sample(10.0, 0.0).state
    metrics = measure(
        collision_return(),
        [
            Sample(29.0, state, 0.0, (0.0, 0.0), 0.98),
            Sample(37.8, state, 0.0, (0.0, 0.0), 0.023),
            Sample(39.1, state, 0.0, (0.0, 0.0), 0.50),
        ],
        {"home_goal": [38.0]},
    )
    assert_that(
        metrics["recovered_error_m"],
        close_to(0.023, 1e-12),
        "Recovery did not use the last measurement before Home",
    )


def test_recovery_cannot_start_during_the_approach_to_the_pallet() -> None:
    """Replay the early trigger observed while chassis and wheels agreed."""
    scenario = collision_return()
    metrics = measure(
        scenario,
        [],
        {"contact": [13.26], "pallet": [13.26], "recovering": [13.01]},
    )
    assert_that(
        gates(scenario, metrics, LIMITS),
        has_item("recovery started before pallet contact"),
        "The collision gate did not reject recovery before impact",
    )


def test_a_wall_contact_cannot_stand_in_for_the_pallet() -> None:
    """Only the named obstacle establishes the time of impact."""
    scenario = collision_return()
    assert_that(
        gates(scenario, measure(scenario, [], {"contact": [8.1]}), LIMITS),
        has_item("collision scenario did not hit the pallet"),
        "The gate did not distinguish the pallet from another obstacle",
    )


def test_missing_drift_samples_cannot_prove_impact() -> None:
    """The collision must produce a measured odometry discrepancy."""
    scenario = collision_return()
    assert_that(
        gates(scenario, measure(scenario, [], {}), LIMITS),
        has_item("collision did not produce at least 0.30 m of drift"),
        "The gate did not require an impact measurement",
    )


def test_a_collision_requires_a_recovery_notification() -> None:
    """A physical impact alone cannot establish automatic recovery."""
    scenario = collision_return()
    assert_that(
        gates(scenario, measure(scenario, [], {"pallet": [8.26]}), LIMITS),
        has_item("collision did not trigger recovery"),
        "The gate did not require a recovery signal",
    )


def test_visual_odometry_can_reduce_drift_below_the_impact_threshold() -> None:
    """Measure impact using wheel drift before visual fusion."""
    assert_that(
        "collision did not produce at least 0.30 m of drift"
        in gates(
            collision_return(),
            {
                "pallet_contacts": 1.0,
                "impact_error_m": 0.13,
                "wheel_impact_error_m": 0.9,
            },
            LIMITS,
            recovery=False,
        ),
        is_not(True),
        "The gate did not use raw wheel drift before fusion",
    )


def test_home_cannot_pass_by_starting_within_the_arrival_radius() -> None:
    """The successful action must return from outside the destination."""
    assert_that(
        gates(collision_return(), {"home_start_m": 0.12}, LIMITS),
        has_item("Home started inside the arrival radius"),
        "Home did not reject a start within the arrival radius",
    )


def test_slam_can_compensate_wheel_drift_during_the_impact() -> None:
    """A correct map estimate can coexist with a large odometry error."""
    measured = Sample(11.3, sample(11.3, 0).state, 0.0, (0.26, 0.0), 0.02, 0.83)
    assert_that(
        measure(collision_return(), [measured], {"pallet": [8.2]})[
            "impact_error_m"
        ],
        equal_to(0.83),
        "SLAM did not preserve the raw wheel drift measurement",
    )


def test_home_permission_requires_accurate_localization_from_release() -> None:
    """A later correction cannot justify an earlier permission to drive Home."""
    state = sample(0, 0).state
    metrics = measure(
        collision_return(),
        [
            Sample(24.1, state, 0.0, (0.0, 0.0), 0.95),
            Sample(35.9, state, 0.0, (0.0, 0.0), 0.02),
        ],
        {"recovered": [24.0], "home_goal": [36.0]},
    )
    assert_that(
        gates(collision_return(), metrics, LIMITS),
        has_item("Home permission preceded stable localization"),
        "Home did not reject an inaccurate pose at release",
    )


def test_corner_follow_cannot_pass_without_a_search_and_fresh_detection() -> (
    None
):
    """An accurate final distance alone cannot prove reacquisition."""
    assert_that(
        gates(
            Scenario("corner_reacquisition", 42.0, (), (36.0, 41.0)),
            {"contacts": 0.0, "distance_m": 1.0},
            LIMITS,
        ),
        has_item("the robot did not reacquire the target from a new viewpoint"),
        "The gate did not require a search and fresh sighting",
    )


def test_corner_cancellation_cannot_pass_without_a_stopped_robot() -> None:
    """Cancellation must end motion."""
    assert_that(
        gates(
            Scenario("corner_cancel", 24.0, (), None), {"contacts": 0.0}, LIMITS
        ),
        has_item("operator cancellation did not stop the search"),
        "The gate did not require a stop after cancellation",
    )


def test_a_search_retry_cannot_pass_after_the_original_deadline() -> None:
    """A failed goal leaves the original search deadline intact."""
    scenario = Scenario("blocked_search", 45.0, (), None)
    events = {
        "detection": [5.0],
        "search": [5.8],
        "controller_abort": [6.0],
        "blocked": [7.0],
        "retry": [21.1],
    }
    assert_that(
        gates(scenario, measure(scenario, [], events), LIMITS),
        has_item(
            "Nav2 did not accept a replacement search goal before the deadline"
        ),
        "The gate did not apply the original deadline to the retry",
    )


def test_a_robot_returning_through_the_entry_cannot_complete_the_corridor() -> (
    None
):
    """A complete passage requires all four crossings in order."""
    poses = [
        Pose(2.4, 3.8, 0),
        Pose(0, 5.55, 0),
        Pose(2.4, 3.5, 0),
        Pose(2.4, 2.4, 0),
    ]
    assert_that(
        passage(poses),
        equal_to(2),
        "The corridor did not reject the wrong exit",
    )


def test_a_robot_on_the_near_side_of_the_bend_cannot_see_through_the_wall() -> (
    None
):
    """The inner wall intersects this camera line of sight."""
    state = State(
        Pose(2.15, 4.85, 2.3), Pose(0.7, 5.52, round(pi, 2)), Pose(0, 0, 0)
    )
    assert_that(
        hidden(state), is_not(False), "the inner wall did not occlude the cube"
    )


def test_the_occlusion_fixture_cannot_pass_only_on_a_clear_trip() -> None:
    """An occlusion trial requires a real occlusion."""
    metrics = {
        "contacts": 0.0,
        "distance_m": 1.06,
        "tracking_at_exit": 1.0,
        "robot_crossings": 4.0,
        "cube_crossings": 4.0,
        "wall_losses": 0.0,
        "wall_reacquisitions": 0.0,
    }
    assert_that(
        gates(corridor(occlusion=True), metrics, LIMITS),
        equal_to(["the inner wall did not hide the tracked cube"]),
        "The trial did not require a wall occlusion",
    )


def test_repeated_losses_count_once_before_the_next_frame() -> None:
    """Repeated loss notifications describe one occlusion."""
    state = State(
        Pose(2.15, 4.85, 2.3), Pose(0.7, 5.52, round(pi, 2)), Pose(0, 0, 0)
    )
    metrics = measure(
        corridor(occlusion=True),
        [Sample(7.5, state, 0.1, (0.1, 0.0))],
        {"detection": [5.1, 9.2], "loss": [6.0, 6.5], "observed_goal": [9.3]},
    )
    assert_that(
        (metrics["wall_losses"], metrics["wall_reacquisitions"]),
        equal_to((1, 1)),
        "Repeated loss messages did not count as one occlusion",
    )


def test_a_reacquired_marker_doesnt_start_the_next_search_timeout() -> None:
    """The next timeout starts at the first uninterrupted loss."""
    state = State(Pose(-0.5, -2.5, 0), Pose(-0.2, -1.7, 0), Pose(0, 0, 0))
    metrics = measure(
        Scenario("corner_timeout", 24.0, (), None),
        [
            Sample(12.6, state, 0.1, (0.1, 0.0)),
            Sample(15.1, state, 0, (0.0, 0.0)),
        ],
        {
            "loss": [8.1, 12.4],
            "detection": [8.5, 11.9],
            "expired": [13.95],
            "search": [12.6, 13.2],
        },
    )
    assert_that(
        metrics.get("stopped_by_deadline"),
        equal_to(1.0),
        "The deadline did not follow the uninterrupted search",
    )


def test_recovery_accepts_the_exact_fractional_deadline() -> None:
    """Compare durations with the full floating point limit."""
    assert_that(
        gates(
            Scenario("loss_recovery", 30.0, (), None),
            {"contacts": 0.0, "stop_s": 0.98, "recovery_s": 1.375},
            Limits((0.7, 1.3), 1.1, 0.98, 1.375),
        ),
        equal_to([]),
        "The recovery gate did not preserve the fractional deadline",
    )
