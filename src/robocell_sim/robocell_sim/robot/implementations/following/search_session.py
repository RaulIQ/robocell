"""The lifecycle of one requested search."""

from dataclasses import dataclass, replace
from typing import Literal, Self, final, override

from robocell_sim.robot.implementations.following.approached import Approached
from robocell_sim.robot.implementations.following.settled import Settled
from robocell_sim.robot.implementations.following.traced import Traced
from robocell_sim.robot.interfaces.searching import Point, Searching
from robocell_sim.robot.interfaces.seeking import Action, Locate, Seeking, View


@final
@dataclass(frozen=True)
class Session(Seeking):
    """Keep a single search attempt tied to the last target capture."""

    _search: Searching
    _request: tuple[bytes, int] = (b"", 0)
    _cache: tuple[tuple[int, Point], ...] = ()
    _attempt: tuple[tuple[int, View], ...] = ()

    @override
    def enable(self, request: bytes, cutoff: int) -> Self:
        if request == self._request[0]:
            return self
        search = self._search.stop()
        if any(request) and self._cache and self._cache[0][0] >= cutoff:
            search = search.remember(*self._cache[0])
        return replace(
            self, _search=search, _request=(request, cutoff), _attempt=()
        )

    @override
    def remember(
        self, stamp: int, point: Point, *, strict: bool = False
    ) -> Self:
        if (self._cache and stamp <= self._cache[0][0]) or (
            strict and self._search.advance(stamp, mapped=False)[1] == "expire"
        ):
            return self
        search = self._search
        request, cutoff = self._request
        if any(request) and stamp >= cutoff:
            search = search.remember(stamp, point)
        return replace(
            self, _search=search, _cache=((stamp, point),), _attempt=()
        )

    @override
    def reject(self, stamp: int, point: Point) -> Self:
        if self._attempt:
            started, view = self._attempt[0]
            if stamp >= started and point == view[0]:
                return replace(
                    self,
                    _search=self._search.reject(stamp, point),
                    _attempt=(),
                )
        return self

    @override
    def advance(
        self,
        now: int,
        distance: float,
        locate: Locate,
        *,
        mapped: bool | Literal["predictive"],
    ) -> tuple[Self, Action]:
        search, decision = self._search.advance(now, mapped=bool(mapped))
        if decision == "expire":
            return (
                replace(self, _search=search, _request=(b"", 0), _attempt=()),
                ("expire", self._request[0], self._cache[0][0]),
            )
        attempt = self._attempt
        event: Action = ("follow" if decision == "follow" else "wait",)
        if decision == "viewpoint" and mapped == "predictive":
            event = ("predict", self._request[0], search.track())
        elif decision == "viewpoint":
            attempt = attempt or _View(distance, locate)(now, self._search)
            if attempt:
                event = ("viewpoint", attempt[0][1])
        return replace(self, _attempt=attempt), event

    @override
    def approach(
        self, distance: float, target: Point, robot: Point
    ) -> tuple[Point, str]:
        history, trail, _ = self._search.track()
        points = Traced(trail, distance)(target, robot)
        if points:
            return points[0], "trail"
        direct = Approached(distance, history)
        return direct(target, robot), "direct"


@final
@dataclass(frozen=True)
class _View:
    """Preserve the original one-viewpoint search policy."""

    _distance: float
    _locate: Locate

    def __call__(
        self, now: int, search: Searching
    ) -> tuple[tuple[int, View], ...]:
        history, _, rejected = search.track()
        previous, last, choose = self._locate(history[0][1], history[-1][1])
        return (
            ()
            if Settled(self._distance)(previous, last)
            else ((now, choose(rejected)),)
        )
