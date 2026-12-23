"""Verify the geometry of the complete-map prediction experiment."""

from itertools import product
from math import ceil

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.junction import Junction
from robocell_sim.ros.implementations.pose.grid import Grid

from docs.following.full_map import occupancy
from docs.following.metrics import Pose, State
from docs.following.occlusion import Occlusion
from docs.following.scenarios import (
    robot_origin,
    single_bend,
    single_bend_outage,
    trials,
)


@pytest.mark.parametrize("name", ["bends_1", "partitioned"])
def test_complete_map_contains_the_route_before_motion(name: str) -> None:
    scenario = next(s for s in trials() if s.name == name)
    message = occupancy(scenario)
    grid = Grid(message)
    x, y, _ = robot_origin(scenario)
    assert_that(
        (
            set(message.data),
            grid.occupancy(grid.cell((0.0, 0.0))),
            tuple(
                grid.occupancy(grid.cell((u - x, v - y)))
                for u, v, _ in scenario.route
            ),
            grid.occupancy(grid.cell((1.2 - x, -2.5 - y))),
        ),
        equal_to(({0, 100}, "0", ("0",) * len(scenario.route), "100")),
        "The fixed map did not preserve the known route and physical wall",
    )


@pytest.mark.parametrize("name", ["single_bend", "double_bend_outage"])
def test_complete_bend_maps_have_one_forward_passage(name: str) -> None:
    from docs.following.scenarios import double_bend_outage

    scenario = next(
        s for s in (single_bend(), double_bend_outage()) if s.name == name
    )
    message = occupancy(scenario)
    grid = Grid(message)
    reason, points, _ = Junction(
        message.data,
        message.info.width,
        message.info.resolution,
        grid.cell((0.0, 0.0)),
    ).resolve(tuple(map(grid.cell, ((1.1, 0.3), (1.55, 0.3)))))
    assert_that(
        (reason, len(points), all(grid.center(p)[1] > 0.8 for p in points)),
        equal_to(("passage", 1, True)),
        "The complete turn did not retain a single forward continuation",
    )


def test_the_screen_hides_the_marker_beside_a_robot_width_route() -> None:
    scenario = single_bend()
    trial = Occlusion.workshop(scenario)
    message = occupancy(scenario)
    grid = Grid(message)
    radius = ceil(0.19 / message.info.resolution)
    x, y = grid.cell((0.0, 0.30))
    end, _ = grid.cell((2.2, 0.30))
    origin = Pose(-2.1, -2.5, 0)
    assert_that(
        (
            trial.hidden(State(origin, Pose(-1.1, -2.2, 0), origin)),
            trial.hidden(
                State(
                    Pose(-2.051, -2.497, 0.085), Pose(-0.533, -2.2, 0), origin
                )
            ),
            all(
                grid.occupancy((u, v)) == "0"
                for u, v in product(
                    range(x - radius, end + radius + 1),
                    range(y - radius, y + radius + 1),
                )
            ),
        ),
        equal_to((False, True, True)),
        "The screen did not hide the marker beside a clear robot footprint",
    )


def test_controlled_loss_requires_evidence_of_a_suppressed_capture() -> None:
    detections = [2.35, 10.45]
    trace = [{"event": "capture_suppressed", "time": 3.2}]
    trial = Occlusion(single_bend_outage(), ())
    assert_that(
        (trial.gaps(detections, [], trace), trial.gaps(detections, [])),
        equal_to(([(2.35, 10.45)], [])),
        "The controlled episode did not require a recorded suppressed capture",
    )
