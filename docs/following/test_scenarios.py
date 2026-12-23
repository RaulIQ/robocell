"""Tests for the bounded deterministic following scenarios."""

from collections import deque
from dataclasses import replace

from hamcrest import assert_that, equal_to

from docs.following.scenarios import (
    collision_return,
    command,
    corridor_command,
    expansion,
    home_return,
    late_partition,
    manual,
    middle_partition,
    short_partition,
    scenarios,
    target_origin,
    trials,
)


def test_scenarios_cover_only_the_four_acceptance_behaviors() -> None:
    """The minimal suite combines target motion, stopping and reappearance."""
    assert_that(
        [(scenario.name, scenario.duration) for scenario in scenarios()],
        equal_to(
            [
                ("moving_stop", 24.0),
                ("crossing_obstacle", 26.0),
                ("loss_recovery", 30.0),
                ("unreachable", 32.0),
            ]
        ),
        "the minimal suite did not retain exactly four bounded scenarios",
    )


def test_expansion_moves_the_target_beyond_the_initial_map() -> None:
    """The cube starts beyond the initial map and moves toward the robot."""
    assert_that(
        (target_origin(expansion()), command(expansion(), 1.0)),
        equal_to(((1.5, -2.5, 0.0), ((-0.12, 0.0), (0.0, 0.0)))),
        "the expansion fixture did not force continued map growth",
    )


def test_home_return_drives_away_before_requesting_home() -> None:
    """The home fixture first leaves the initial area for twelve seconds."""
    assert_that(
        (home_return().duration, command(home_return(), 0.0)),
        equal_to((45.0, ((0.18, 0.0), (0.0, 0.0)))),
        "the home fixture did not leave the initial area first",
    )


def test_scenarios_begin_without_startup_rotation() -> None:
    """A configured visible spawn replaces timing-sensitive setup commands."""
    assert_that(
        [command(scenario, 0.0) for scenario in scenarios()],
        equal_to(
            [
                ((0.1, 0.0), (0.0, 0.0)),
                ((0.06, 0.0), (0.0, 0.0)),
                ((0.0, 0.0), (0.0, 0.0)),
                ((0.18, 0.0), (0.0, 0.0)),
            ]
        ),
        "the scenarios retained a timing-sensitive opening rotation",
    )


def test_collision_return_hits_the_pallet_then_faces_mapped_features() -> None:
    """The fixture induces wheel slip before stopping for relocalization."""
    assert_that(
        (manual(collision_return(), 9.0), manual(collision_return(), 20.0)),
        equal_to(((0.26, 0.0), (0.0, 0.0))),
        "the collision fixture did not provide impact and recovery phases",
    )


def test_recovery_revisits_the_mapped_turn_from_a_second_heading() -> None:
    """A second view allows independent confirmation on a fresh sparse map."""
    assert_that(
        manual(collision_return(), 22.0)[1] > 0,
        equal_to(True),
        "recovery did not revisit the mapped turn",
    )


def test_home_starts_after_driving_outside_its_arrival_radius() -> None:
    """The return must cover physical distance after the recovery survey."""
    assert_that(
        manual(collision_return(), 33.0)[0] > 0,
        equal_to(True),
        "the robot stayed inside the Home arrival radius",
    )


def test_collision_maps_separated_viewpoints_before_impact() -> None:
    """The graph must contain more than a stationary view of the start."""
    assert_that(
        (manual(collision_return(), 1.0), manual(collision_return(), 3.0)),
        equal_to(((0.16, 0.0), (-0.16, 0.0))),
        "the collision fixture did not map two separated viewpoints",
    )


def test_the_cube_uses_the_next_legs_speed_after_reaching_a_waypoint() -> None:
    route = deque([(0.62, 1.18, 0.11), (1.45, 1.18, 0.24)])
    assert_that(corridor_command(route, 0.62, 1.18, 0.0), equal_to((0.24, 0.0)),
                "the cube kept the approach speed when it entered the next leg")


def test_the_three_junction_choices_use_the_same_geometry() -> None:
    assert_that(
        [s.fixture for s in trials() if s.name.startswith("tee_")],
        equal_to(["junction", "junction", "junction"]),
        "the three choices did not share one T junction",
    )


def test_longer_screen_does_not_change_any_target_commands() -> None:
    catalog = {s.name: s for s in trials()}
    assert_that(
        [catalog[f"screen_{arm}"] for arm in ("left", "right", "hidden")],
        equal_to([
            replace(catalog[f"tee_{arm}"], name=f"screen_{arm}", fixture="screened")
            for arm in ("left", "right", "hidden")
        ]),
        "the extended screen did not retain the three original commands",
    )


def test_the_recessed_junction_replays_all_three_commands_on_one_layout() -> None:
    catalog = {s.name: s for s in trials()}
    assert_that(
        [catalog[f"recessed_{arm}"] for arm in ("left", "right", "hidden")],
        equal_to([
            replace(catalog[f"tee_{arm}"], name=f"recessed_{arm}", fixture="recessed")
            for arm in ("left", "right", "hidden")
        ]),
        "the recessed T did not retain the three original commands",
    )


def test_supplemental_rotations_reuse_the_original_commands_in_a_separate_set() -> None:
    from docs.following.scenarios import rotations

    original = {s.name: s for s in trials()}
    assert_that(
        (len(original), rotations()),
        equal_to((23, tuple(
            replace(original["scan_" + source], name="spin_" + name, fixture="forked")
            for name, source in (
                ("absent", "absent"), ("return", "return"), ("late", "late"), ("cancel", "absent")
            )
        ))),
        "the separate rotation set did not preserve the original trials and commands",
    )


def test_shorter_partitions_keep_the_original_cube_commands() -> None:
    original = next(s for s in trials() if s.name == "partitioned")
    assert_that(
        (short_partition(), middle_partition(), late_partition()),
        equal_to(tuple(
            replace(original, name=name, fixture=name)
            for name in ("short_partition", "middle_partition", "late_partition")
        )),
        "the shorter partitions changed the original route or duration",
    )
