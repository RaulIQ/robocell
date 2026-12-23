"""Observed branch evidence at a mapped junction."""

from collections.abc import Sequence
from dataclasses import dataclass
from functools import partial
from itertools import islice
from math import ceil, dist
from typing import final, override

from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.implementations.following.passages import Passages
from robocell_sim.robot.implementations.following.waypoint import Waypoint
from robocell_sim.robot.interfaces.passages import Candidates, Region, Survey
from robocell_sim.robot.interfaces.resolving import Cells, Choice, Resolving
from robocell_sim.robot.interfaces.space import Cell

_STEP = 0.1
_ENTRY = 0.2


@final
@dataclass(frozen=True)
class Junction(Resolving):
    """Restrict the forecast to a supported continuation."""

    _cells: Sequence[int]
    _width: int
    _spacing: float
    _robot: Cell

    @override
    def resolve(self, trail: Cells) -> Choice:
        if not trail or dist(trail[0], trail[-1]) * self._spacing < _STEP:
            return "unknown", (), frozenset()
        arms, edges, reason, _ = self.survey(trail)
        decision: Choice = reason, (), frozenset()
        if len(arms) > 1:
            decision = "ambiguous", (), frozenset()
        elif edges or reason == "unknown":
            decision = self.views(edges, trail[-1])
        elif arms:
            goal = Waypoint(arms[0][1], self._spacing).choose(
                arms[0][0], frontier=False
            )
            decision = (
                ("passage", goal, arms[0][1])
                if goal
                else ("blocked", (), frozenset())
            )
        return decision

    @override
    def survey(self, trail: Cells) -> Survey:
        passages = Passages(self._cells, self._width, self._spacing)
        current = passages.survey(trail[-1], (trail[0],))
        previous = next(
            (
                point
                for point in trail[1:]
                if dist(point, trail[0]) * self._spacing >= _STEP
            ),
            trail[-1],
        )
        if previous != trail[-1] and len(current[0]) == 1:
            past = passages.survey(previous, (trail[0],))
            if len(past[0]) > 1 and not self.entered(past[0], trail):
                current = past
        return current

    @override
    def entered(self, arms: Candidates, trail: Cells) -> bool:
        last = trail[-1]
        areas = [area for _, area in arms if last in area]
        if len(areas) != 1:
            return False
        others = frozenset().union(
            *(area for _, area in arms if last not in area)
        )
        return min(
            dist(last, p) for p in others
        ) * self._spacing >= _ENTRY and any(
            p in areas[0]
            and p not in others
            and dist(last, p) * self._spacing >= _STEP
            for p in trail
        )

    @override
    def views(self, edges: Candidates, start: Cell) -> Choice:
        floor = Floor(self._cells, self._width)
        if floor.unknown(self._robot) or not floor.clear(
            self._robot, self._robot
        ):
            return "unknown", (), frozenset()
        walk = floor.reachable(self._robot, ceil(6.0 / self._spacing))
        reached = frozenset(cell for cell, _ in islice(walk, 12000))
        area = edges[0][1] if edges else frozenset()
        waypoint = Waypoint(area, self._spacing)
        choices = {
            point
            for tips, _ in edges
            for point in waypoint.choose(tips, frontier=True)
            if point in reached
        }
        return (
            ("frontier", tuple(sorted(choices, key=partial(dist, start))), area)
            if choices
            else self.observe(start, reached)
        )

    @override
    def observe(self, start: Cell, reached: Region) -> Choice:
        floor = Floor(self._cells, self._width)
        goal = Waypoint(reached, self._spacing).choose((start,), frontier=True)
        return (
            ("observation", goal, reached)
            if goal
            and dist(goal[0], start) < dist(self._robot, start)
            and floor.clear(goal[0], start)
            else ("unknown", (), frozenset())
        )
