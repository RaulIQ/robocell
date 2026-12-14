"""Choose a free viewpoint facing the corridor where the target disappeared."""

from collections import deque
from collections.abc import Sequence
from math import atan2, ceil, dist, hypot

from robocell_sim.robot.implementations.following.boundary import (
    Boundary, Cell, adjacent, coordinate, inside, walkable,
)


def settled(
    previous: tuple[float, float], last: tuple[float, float], distance: float,
) -> bool:
    """Hold position for a nearly stationary target centered in the robot frame."""
    return (
        dist(previous, last) < 0.1
        and hypot(*last) <= distance + 0.12
        and abs(atan2(last[1], last[0])) <= 0.25
    )


def clear(cells: Sequence[int], width: int, start: Cell, end: Cell) -> bool:
    """Check that the map contains no known obstruction along a camera ray."""
    steps = max(abs(end[0] - start[0]), abs(end[1] - start[1]), 1)
    for step in range(steps + 1):
        x = round(start[0] + (end[0] - start[0]) * step / steps)
        y = round(start[1] + (end[1] - start[1]) * step / steps)
        if 0 <= x < width and 0 <= y < len(cells) // width and cells[y * width + x] >= 65:
            return False
    return True


def viewpoint(
    cells: Sequence[int], width: int, spacing: float, robot: Cell, previous: Cell, last: Cell,
    failed: Sequence[Cell] = (),
) -> tuple[Cell, ...]:
    """Rank connected viewpoints by corridor visibility and walking distance."""
    if width <= 0 or spacing <= 0 or not inside(cells, width, robot):
        return ()
    dx, dy = last[0] - previous[0], last[1] - previous[1]
    if hypot(dx, dy) * spacing < 0.1:
        dx, dy = last[0] - robot[0], last[1] - robot[1]
    length = hypot(dx, dy) * spacing
    if length == 0:
        return ()

    def eligible(point: Cell) -> bool:
        return all(dist(point, blocked) * spacing > 0.2 for blocked in failed)

    def project(meters: float, lateral: float = 0.0) -> Cell:
        return (
            round(last[0] + (meters * dx - lateral * dy) / length),
            round(last[1] + (meters * dy + lateral * dx) / length),
        )

    approach = project(-0.65)
    preferred = last if failed else approach
    corridor = [
        project(meters, lateral)
        for meters in (0.0, 0.35, 0.7, 1.05)
        for lateral in (-0.25, 0.0, 0.25)
    ]
    clearance = ceil(0.19 / spacing)
    first = robot[1] * width + robot[0]
    queue = deque([(first, 0)])
    seen = {first}
    options: list[tuple[float, Cell]] = []
    stride = max(1, round(0.12 / spacing))
    while queue:
        index, steps = queue.popleft()
        x, y = point = coordinate(index, width)
        if (
            x % stride == 0 and y % stride == 0
            and min(dist(point, approach), dist(point, preferred)) * spacing < 0.9
            and dist(point, robot) * spacing > 0.18
            and eligible(point)
            and walkable(cells, index)
            and all(clear(cells, width, point, (x + ox, y + oy))
                    for ox in (-clearance, 0, clearance) for oy in (-clearance, 0, clearance))
        ):
            visible = sum(clear(cells, width, point, target) for target in corridor)
            travel = steps * spacing / 0.22
            score = dist(point, preferred) * spacing + 0.04 * travel - 1.6 * visible / len(corridor)
            if visible:
                options.append((score, point))
        if steps * spacing < 3.0:
            for neighbor in adjacent(index, width, len(cells)):
                if neighbor not in seen and walkable(cells, neighbor):
                    seen.add(neighbor)
                    queue.append((neighbor, steps + 1))
    if options:
        return (min(options)[1],)
    for target in (preferred, approach):
        if not inside(cells, width, target) or cells[target[1] * width + target[0]] < 0:
            return Boundary(cells, width, eligible).choose(robot, target)
    return ()
