"""Public contract for both Recovery-v0 environments."""

import os
from collections.abc import Iterator
from typing import TYPE_CHECKING

import pytest
from hamcrest import assert_that, equal_to, is_not

if TYPE_CHECKING or pytest.importorskip("gymnasium"):
    import gymnasium as gym
    import numpy as np
    from gymnasium.utils.env_checker import check_env

    from examples.recovery import Environment, Observation, Recovery, Transition


@pytest.fixture
def environment() -> Iterator[Environment]:
    identifier = os.environ.get(
        "RECOVERY_ID",
        "robocell_sim.environment:RoboCell-Recovery-v0",
    )
    with gym.make(identifier) as episode:
        yield episode


def test_the_registered_environment_passes_gymnasium(
    environment: Environment,
) -> None:
    check_env(environment.unwrapped)
    observation, _ = environment.reset(seed=284)
    assert_that(
        observation in environment.observation_space,
        is_not(False),
        "The initial observation did not fit the public space",
    )


def test_the_first_sighting_is_not_a_recovery(environment: Environment) -> None:
    view, info = environment.reset(seed=284)
    assert_that(
        (view["time"][0], view["frame"][0], view["id"][0], info),
        equal_to(
            (
                0,
                2,
                0,
                {"lost": False, "recovered": False, "following": False},
            ),
        ),
        "The first detection did not start a fresh episode",
    )


@pytest.mark.parametrize(
    "values",
    [
        [0, 0.81],
        [-0.23, 0],
        [0.23, 0],
        [0, -0.81],
        [np.nan, 0],
        [0, np.inf],
        [0],
        [[0, 0]],
    ],
)
def test_invalid_velocities_are_rejected(
    environment: Environment,
    values: object,
) -> None:
    environment.reset(seed=284)
    with pytest.raises(ValueError, match="velocities"):
        environment.step(np.array(values, np.float32))


def test_the_velocity_dtype_is_part_of_the_contract(
    environment: Environment,
) -> None:
    environment.reset(seed=284)
    with pytest.raises(ValueError, match="velocities"):
        environment.step(np.zeros(2, np.float64))


@pytest.mark.parametrize(
    "options",
    [
        {"limit": 81},
        {"limit": 0},
        {"limit": True},
        {"limit": 2.5},
        {"swap": 1},
        {"unknown": 4},
    ],
)
def test_invalid_options_cannot_start_an_episode(
    environment: Environment,
    options: dict[str, object],
) -> None:
    with pytest.raises(ValueError, match="limit"):
        environment.reset(seed=284, options=options)


def test_both_velocity_limits_are_inclusive(environment: Environment) -> None:
    environment.reset(seed=284)
    limit = np.array([0.22, 0.8], np.float32)
    first, *_ = environment.step(limit)
    second, *_ = environment.step(-limit)
    assert_that(
        (first["time"][0], second["time"][0]),
        equal_to((np.float32(0.1), np.float32(0.2))),
        "Boundary commands did not each advance one step",
    )


def test_a_reset_discards_the_partial_episode(environment: Environment) -> None:
    first, _ = environment.reset(seed=284)
    environment.step(np.array([0.12, -0.1], np.float32))
    again, _ = environment.reset(seed=284)
    assert_that(
        [key for key in first if not np.array_equal(first[key], again[key])],
        equal_to([]),
        "Reset did not reproduce the initial observation",
    )


def schema(view: Observation) -> dict[str, tuple[tuple[int, ...], str]]:
    return {key: (v.shape, v.dtype.name) for key, v in view.items()}


def test_only_public_channels_reach_the_policy(
    environment: Environment,
) -> None:
    view, _ = environment.reset(seed=284)
    assert_that(
        schema(view),
        equal_to(
            {
                "time": ((1,), "float32"),
                "age": ((1,), "float32"),
                "pose": ((3,), "float32"),
                "position": ((2,), "float32"),
                "map": ((80, 80), "int8"),
                "frame": ((1,), "int8"),
                "id": ((1,), "int32"),
            },
        ),
        "Observation keys, shapes or dtypes did not match Recovery-v0",
    )


def valid(view: Observation, step: int) -> bool:
    detection = view["frame"][0] == 2
    return bool(
        abs(view["time"][0] - step / 10) < 1e-6
        and (view["frame"][0] == 0) == (step % 2 == 1)
        and abs(view["age"][0] - step % 2 / 10) < 1e-6
        and (view["id"][0] in {0, 1}) == detection
        and (detection or not view["position"].any())
        and np.isin(view["map"], [-1, 0, 100]).all()
        and -1 in view["map"]
    )


def test_public_masks_remain_valid_during_loss(
    environment: Environment,
) -> None:
    environment.reset(seed=284)
    assert_that(
        [
            tick
            for tick, (v, *_) in enumerate(Recovery(environment), 1)
            if v not in environment.observation_space or not valid(v, tick)
        ],
        equal_to([]),
        "The public samples did not respect timing, map or detection masks",
    )


def events(run: tuple[Transition, ...]) -> tuple[int, ...]:
    return tuple(
        next((i for i, step in enumerate(run, 1) if step[4][key]), -1)
        for key in ("lost", "recovered", "following")
    )


def test_following_requires_a_second_fresh_sighting_after_recovery(
    environment: Environment,
) -> None:
    environment.reset(seed=284)
    run = tuple(Recovery(environment))
    lost, recovered, following = events(run)
    assert_that(
        (
            0 < lost < recovered < following,
            run[lost - 3][0]["frame"][0],
            run[lost - 1][0]["frame"][0],
            run[recovered - 1][0]["id"][0],
            run[following - 1][0]["id"][0],
            [(i, r) for i, (_, r, *_) in enumerate(run, 1) if r],
            run[-1][2:4],
        ),
        equal_to((True, 1, 1, 0, 0, [(recovered, 1)], (True, False))),
        "Loss, recovery reward or following did not match fresh detections",
    )


@pytest.mark.parametrize(
    ("swap", "limit", "markers"),
    [(False, 32, {0}), (True, 80, {0, 1})],
)
def test_another_id_cannot_prevent_timeout(
    environment: Environment,
    *,
    swap: bool,
    limit: int,
    markers: set[int],
) -> None:
    environment.reset(seed=284, options={"swap": swap, "limit": limit})
    run = tuple(Recovery(environment))
    assert_that(
        (
            len(run),
            {v["id"][0] for v, *_ in run if v["frame"][0] == 2},
            sum(float(r) for _, r, *_ in run),
            run[-1][2:],
        ),
        equal_to(
            (
                limit,
                markers,
                0,
                (
                    False,
                    True,
                    {"lost": True, "recovered": False, "following": False},
                ),
            ),
        ),
        "A missing or different marker did not time out without reward",
    )


def test_stationary_reacquisition_does_not_count_as_following(
    environment: Environment,
) -> None:
    environment.reset(seed=284)
    run = [environment.step(np.zeros(2, np.float32)) for _ in range(80)]
    assert_that(
        (sum(float(r) for _, r, *_ in run), run[-1][2:4]),
        equal_to((1, (False, True))),
        "Stationary reacquisition did not remain separate from following",
    )


def consistent(left: Observation, right: Observation) -> bool:
    pose = np.abs(left["pose"] - right["pose"])
    visible = left["id"][0] == right["id"][0] == 0
    delta = left["position"] - right["position"]
    return bool(
        abs(left["time"][0] - right["time"][0]) < 1e-6
        and np.all(pose <= [0.005, 0.005, 0.01])
        and (not visible or np.linalg.norm(delta) <= 0.05)
    )


def test_two_episodes_reproduce_motion_and_recovery(
    environment: Environment,
) -> None:
    environment.reset(seed=284)
    first = tuple(Recovery(environment))
    environment.reset(seed=284)
    second = tuple(Recovery(environment))
    environment.close()
    environment.close()
    assert_that(
        (
            first[-1][2:],
            all(
                abs(a - b) <= 2
                for a, b in zip(events(first), events(second), strict=True)
            ),
            all(
                consistent(left[0], right[0])
                for left, right in zip(first, second, strict=False)
            ),
        ),
        equal_to((second[-1][2:], True, True)),
        "Two seeded episodes did not agree within the declared tolerances",
    )


def test_blind_motion_does_not_count_as_following(
    environment: Environment,
) -> None:
    environment.reset(seed=284)
    commands = (
        [(0, 0)] * 46
        + [(0, 0.8)] * 13
        + [(0.16, 0)] * 4
        + [(0, 0)] * 5
        + [(0, -0.8)] * 12
    )
    rewards = []
    for command in commands:
        _, reward, done, timeout, info = environment.step(
            np.array(command, np.float32),
        )
        rewards.append(float(reward))
        if done or timeout:
            break
    assert_that(
        (sum(rewards), info["following"], done, timeout),
        equal_to((1, False, False, True)),
        "Travel during a second loss was not excluded from following",
    )
