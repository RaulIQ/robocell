"""Exercise target paths on the passage selected for one grid."""

import base64
import zlib
from array import array

import pytest
from hamcrest import assert_that, equal_to
from robocell_sim.robot.implementations.following.clearance import Clearance
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.implementations.following.junction import Junction
from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.ros.implementations.pose.admitted import Admitted
from robocell_sim.ros.implementations.pose.grid import Grid
from robocell_sim.ros.interfaces.planning import Ends, Plan
from robocell_sim.ros.messages import OccupancyGrid

from test.mapping import grid


def plan(message: OccupancyGrid, area: Region, ends: Ends) -> Plan:
    """Ask for a path before the original deadline."""
    service = Admitted()
    ticket = b"trial", 13, 1, 3
    service.request(ticket, (message, area), ends, 29)
    return service.result(ticket, 17)


def recorded() -> OccupancyGrid:
    """Replay the 4.480 s grid and sighting from the live single bend."""
    cells = array(
        "b",
        zlib.decompress(
            base64.b64decode(
                "eJzt1NEKgCAMheEe1vd/hbUuBNOmZ8cFQfsFL78URyJZ9vMOXQGKVrfZtzCpOJpC"
                "rizKDZkUIckzRUjWqQIpyjJfMJCKGwbCmlAAVnRh1MK6QSvKc0tjRBkMoFALoVALo"
                "XrL0CFKxj8gTUHX5qkB26E6bZNqtX1KAqmqxVCXBk072DepLHu5E2XnhLg="
            )
        ),
    )
    message = grid(tuple(cells), 75)
    message.info.resolution = 0.05
    message.info.origin.position.x = -0.5249999761581421
    message.info.origin.position.y = -0.8749998807907104
    return message


def test_the_live_passage_detours_around_the_excluded_free_cell() -> None:
    """Require both endpoints and the full detour to survive validation."""
    message = recorded()
    terrain = Grid(message)
    spacing = message.info.resolution
    _, points, area = Junction(message.data, 75, spacing, (17, 18)).resolve(
        tuple((x, 23) for x in range(33, 42))
    )
    space = Clearance(Floor(message.data, 75), terrain.cell, spacing, area)
    start = (1.5630659596138494, 0.2974466940065151)
    end = terrain.center(points[0])
    path, reason = plan(message, area, (start, end))
    assert_that(
        (
            terrain.occupancy((46, 25)),
            (46, 25) in area,
            space.contains(
                (terrain.center((45, 24)), terrain.center((46, 25)))
            ),
            points,
            reason,
            path[:1],
            path[-1:],
            space.contains(path),
        ),
        equal_to(
            ("0", False, False, ((58, 26),), "planned", (start,), (end,), True)
        ),
        "The recorded unsafe segment did not yield an admissible detour",
    )


@pytest.mark.parametrize(
    ("wall", "gap"), [(100, 0), (-1, 0), (100, 1), (-1, 2)]
)
def test_a_sealed_or_narrow_crossing_cannot_supply_a_path(
    wall: int, gap: int
) -> None:
    """Close the only crossing with an obstacle or unseen space."""
    barrier = 6
    cells = tuple(
        wall if x == barrier and y >= gap else 0
        for y in range(11)
        for x in range(13)
    )
    area = frozenset((i % 13, i // 13) for i in range(len(cells)))
    assert_that(
        plan(grid(cells, 13), area, ((2.0, 7.0), (9.0, 7.0))),
        equal_to(((), "disconnected")),
        "The barrier did not block the target path",
    )


@pytest.mark.parametrize("obstacle", [0, 100, -1])
def test_the_selected_u_passage_cannot_be_shortcut(obstacle: int) -> None:
    """Follow a U around a wall, an unknown strip or an excluded arm."""
    barrier, opening = 6, 3
    cells = tuple(
        obstacle if x == barrier and y > opening else 0
        for y in range(11)
        for x in range(13)
    )
    area = frozenset(
        (i % 13, i // 13)
        for i in range(len(cells))
        if i % 13 != barrier or i // 13 <= opening
    )
    path, reason = plan(grid(cells, 13), area, ((2.0, 7.0), (9.0, 7.0)))
    assert_that(
        (reason, any(y <= opening for _, y in path)),
        equal_to(("planned", True)),
        "The target did not take the supported detour",
    )


def test_a_new_grid_rechecks_the_start_before_any_costmap_publication() -> None:
    """A raw map alone can permit or forbid the target start."""
    service = Admitted()
    area = frozenset((x, y) for x in range(10) for y in range(8))
    results = []
    for revision, label in enumerate((100, 0, 100)):
        message = grid((0,) * 80, 10)
        message.data[32] = label
        ticket = b"map", 17, revision, revision
        service.request(ticket, (message, area), ((2.0, 3.0), (7.0, 3.0)), 31)
        results.append(service.result(ticket, 21)[1])
    assert_that(
        results,
        equal_to(["disconnected", "planned", "disconnected"]),
        "The start cell did not follow the occupancy changes",
    )


def test_a_stopped_replaced_or_expired_path_cannot_be_read() -> None:
    """Check the ticket and clock even for a completed local walk."""
    service = Admitted()
    area = frozenset((x, y) for x in range(10) for y in range(8))
    bounds = grid((0,) * 80, 10), area
    ticket = b"map", 17, 1, 1
    service.request(ticket, bounds, ((2.0, 3.0), (7.0, 3.0)), 31)
    expired = service.result(ticket, 31)
    replaced = service.result((b"map", 19, 1, 1), 23)
    service.cancel()
    assert_that(
        (expired, replaced, service.result(ticket, 23)),
        equal_to((((), "obsolete"),) * 3),
        "The obsolete answer did not stay withdrawn",
    )
