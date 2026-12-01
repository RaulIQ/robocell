"""Tests for the bounded deterministic following scenarios."""

from hamcrest import assert_that, equal_to

from docs.following.scenarios import (
    collision_return,
    command,
    expansion,
    home_return,
    manual,
    scenarios,
    target_origin,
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
