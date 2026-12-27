"""Progress from one camera capture through successive mapped passages."""

from dataclasses import dataclass
from math import atan2, ceil, cos, dist, remainder, sin, tau
from typing import Protocol, final, override

from robocell_sim.robot.implementations.following.braking import Braking
from robocell_sim.robot.implementations.following.clearance import Clearance
from robocell_sim.robot.implementations.following.continuation import (
    Continuation,
)
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.implementations.following.inspection import Inspection
from robocell_sim.robot.implementations.following.lookout import Lookout
from robocell_sim.robot.implementations.following.motion import Motion
from robocell_sim.robot.implementations.following.settled import Settled
from robocell_sim.robot.implementations.following.waypoint import Waypoint
from robocell_sim.robot.interfaces.estimating import Estimate
from robocell_sim.robot.interfaces.forecasting import Goal, Prediction
from robocell_sim.robot.interfaces.predicting import Episode
from robocell_sim.robot.interfaces.recovering import (
    Decision,
    Loss,
    Plan,
    Plans,
    Scene,
    Snapshot,
    Travel,
    Version,
)
from robocell_sim.robot.interfaces.searching import (
    History,
    Point,
    Track,
    Trail,
)

_CHANGE = 0.01


class _Recovery(Protocol):
    """Keep reservation changes, rejected views and expiry on one timeline."""

    def permit(self, owner: bytes, capture: int) -> Loss: ...
    def reject(self, stamp: int, point: Point) -> Loss: ...
    def stop(self, *, released: bool) -> tuple[Loss, Decision]: ...
    def ending(self, episode: Episode, now: int) -> bool: ...
    def update(
        self,
        plans: Plans,
        track: Track,
        mapping: Snapshot | tuple[()],
        timing: tuple[int, float],
    ) -> tuple[Loss, Decision]: ...


@final
@dataclass(frozen=True)
class Recovery(_Recovery):
    """Resume a loss only from its own reservation and unmodified capture."""

    _loss: Loss

    @override
    def permit(self, owner: bytes, capture: int) -> Loss:
        episode, status, version, travel = self._loss
        if status == "claim" and episode[:2] == (owner, capture):
            status = "active"
        return episode, status, version, travel

    @override
    def reject(self, stamp: int, point: Point) -> Loss:
        episode, status, version, (start, goal, rejected) = self._loss
        if goal and start <= stamp and point == goal[0]:
            return (
                episode,
                status,
                (version[0], (), version[2], ((), "rejected")),
                (stamp, (), (*rejected, point)),
            )
        return self._loss

    @override
    def stop(self, *, released: bool) -> tuple[Loss, Decision]:
        episode, _, version, travel = self._loss
        reason = "release" if released else "canceling"
        return (episode, "stopping", version, travel), (
            reason,
            reason if released else "hold",
            (),
            (),
        )

    @override
    def ending(self, episode: Episode, now: int) -> bool:
        return (
            now >= episode[2]
            or self._loss[0] != episode
            or self._loss[1] == "stopping"
        )

    @override
    def update(
        self,
        plans: Plans,
        track: Track,
        mapping: Snapshot | tuple[()],
        timing: tuple[int, float],
    ) -> tuple[Loss, Decision]:
        episode, status, version, travel = self._loss
        step = _Step(plans, episode, timing, travel)
        motion = Motion(track[0])()
        if status != "active" or not mapping:
            reason = status if status != "active" else "transform"
        elif (
            not motion
            or not motion[3]
            or _Centered(timing[1])(mapping, track[0])
        ):
            reason = "stationary"
        else:
            return step.survey(version, mapping, motion, track)
        return step.hold(version, reason)


@final
@dataclass(frozen=True)
class _Centered:
    """Keep the original stand-off test in the robot frame."""

    _distance: float

    def __call__(self, mapping: Snapshot, history: History) -> bool:
        scene, _, base = mapping
        forward = scene[1][0]
        return Settled(self._distance)(
            base(forward(history[0][1])), base(forward(history[-1][1]))
        )


class _Transition(Protocol):
    """Invalidate a route before a replacement can use the planner."""

    def survey(
        self,
        version: Version,
        mapping: Snapshot,
        motion: Estimate,
        track: Track,
    ) -> tuple[Loss, Decision]: ...
    def hold(self, version: Version, reason: str) -> tuple[Loss, Decision]: ...
    def renew(self, version: Version, scene: Scene) -> Version: ...
    def advance(
        self,
        version: Version,
        choice: "_Choice",
        model: Continuation,
        points: Trail,
    ) -> tuple[Loss, Decision]: ...
    def request(
        self, version: Version, start: Point, end: Point
    ) -> Version: ...


@final
@dataclass(frozen=True)
class _Step(_Transition):
    """Keep one planning slot and a single scan request for the entire loss."""

    _plans: Plans
    _episode: Episode
    _timing: tuple[int, float]
    _travel: Travel

    @override
    def survey(
        self,
        version: Version,
        mapping: Snapshot,
        motion: Estimate,
        track: Track,
    ) -> tuple[Loss, Decision]:
        scene, robot, _ = mapping
        renewed = self.renew(version, scene)
        reason, points, _ = scene[2]
        release = _CHANGE if version[3][1] == "braking" else 0.0
        if (points or reason == "unknown") and Braking(mapping, release)():
            reason, points = "braking", ()
        survey = _Survey(mapping, self._travel, self._timing, track)
        if not points or not motion:
            return survey(self.hold(renewed, reason))
        choice = _Choice(
            renewed[1] or scene,
            robot,
            self._travel,
            Motion(track[0]).continuous()[0][1],
        )
        return survey(
            self.advance(
                renewed,
                choice,
                choice.model(motion, track[1], self._timing[1]),
                points,
            )
        )

    @override
    def hold(self, version: Version, reason: str) -> tuple[Loss, Decision]:
        self._plans.cancel()
        status = "claim" if reason == "claim" else "active"
        action = "claim" if status == "claim" else "hold"
        if reason in {"ambiguous", "scan_pending", "waiting"}:
            status = "scan_pending"
            if self._plans.released():
                action = "scan" if reason != "waiting" else "hold"
                status = "waiting"
        snapshot = () if reason == "transform" else version[1]
        updated: Version = version[0], snapshot, version[2], ((), reason)
        return (
            self._episode,
            status,
            updated,
            (self._timing[0], (), self._travel[2]),
        ), (reason, action, (), ())

    @override
    def renew(self, version: Version, scene: Scene) -> Version:
        revision, previous, ticket, plan = version
        aligned = previous and _Aligned(previous)(scene)
        if (
            aligned
            and previous
            and previous[0] == scene[0]
            and previous[2] == scene[2]
        ):
            return version
        if aligned and previous and _Retained(plan)(previous, scene):
            scene = scene[0], previous[1], scene[2]
        elif previous and (path := _Continuation(plan)(previous, scene)):
            plan = path, "planned"
        else:
            self._plans.cancel()
            plan = (), "new"
        return (
            revision + 1,
            scene,
            (
                self._episode[0],
                self._episode[1],
                ticket[2] if ticket else 0,
                revision + 1,
            ),
            plan,
        )

    @override
    def advance(
        self,
        version: Version,
        choice: "_Choice",
        model: Continuation,
        points: Trail,
    ) -> tuple[Loss, Decision]:
        mode, origin = choice.intent()
        candidates = points if mode == "passage" else model.candidates(points)
        if not candidates:
            return self.hold(version, "rejected")
        previous = version[2]
        if mode not in {"observation", "shared"}:
            version = self.request(version, origin, candidates[0])
        decision = choice.select(model, version, candidates[0], self._timing)
        goal = decision[2]
        stamp = (
            self._travel[0]
            if self._travel[1] == goal and (goal or previous == version[2])
            else self._timing[0]
        )
        return (
            self._episode,
            "active",
            version,
            (stamp, goal, self._travel[2]),
        ), decision

    @override
    def request(self, version: Version, start: Point, end: Point) -> Version:
        revision, scene, ticket, (path, reason) = version
        if not ticket or not scene:
            return version
        if reason in {"new", "braking"} and self._plans.released():
            ticket = (*ticket[:2], ticket[2] + 1, revision)
            self._plans.request(
                ticket, scene[2][2], (start, end), self._episode[2]
            )
            reason = "pending"
        if reason == "pending":
            path, reason = self._plans.result(ticket, self._timing[0])
        return revision, scene, ticket, (path, reason)


@final
@dataclass(frozen=True)
class _Aligned:
    """Compare corrections against the original plan, including the capture."""

    _previous: Scene

    def __call__(self, current: Scene) -> bool:
        before, (prior, angle, source, start), route = self._previous
        grid, (frame, yaw, cell, last), choice = current
        return (
            before[1:] == grid[1:]
            and route[:2] == choice[:2]
            and dist(frame((0.0, 0.0)), prior((0.0, 0.0))) < _CHANGE
            and abs(remainder(yaw - angle, tau)) < _CHANGE
            and dist(start, last) < _CHANGE
            and (not choice[1] or source(start) == cell(last))
        )


@final
@dataclass(frozen=True)
class _Continuation:
    """Preserve a verified outgoing leg when its waypoint retreats."""

    _plan: Plan

    def __call__(self, previous: Scene, current: Scene) -> Trail:
        path, reason = self._plan
        mode, points, _ = current[2]
        if (
            reason != "planned"
            or not path
            or not points
            or (mode, previous[2][0]) != ("passage", "passage")
            or previous[0][2] != current[0][2]
        ):
            return ()
        _, _, cell, last = current[1]
        anchored = (last, *path[1:])
        return (
            anchored
            if (
                cell(path[0]) == cell(last)
                and abs(remainder(previous[1][1] - current[1][1], tau))
                < _CHANGE
                and _Retreat(points[0])(path)
                and _Space(current)().contains(anchored)
            )
            else ()
        )


@final
@dataclass(frozen=True)
class _Retreat:
    """Distinguish a return to the existing track from a new extension."""

    _point: Point

    def __call__(self, path: Trail) -> bool:
        separation = 0.20
        return dist(self._point, path[-1]) >= separation and any(
            dist(self._point, p) < separation for p in path[:-1]
        )


@final
@dataclass(frozen=True)
class _Retained:
    """Revalidate a completed path on the updated map before reusing it."""

    _plan: Plan

    def __call__(self, previous: Scene, current: Scene) -> bool:
        path, reason = self._plan
        space = _Space(current)()
        if reason == "planned":
            return space.contains(path)
        prior = _Space(previous)()
        return (
            reason in {"disconnected", "unsafe", "failed"}
            and previous[2][2] == current[2][2]
            and all(prior.safe(p) == space.safe(p) for p in current[2][2])
        )


@final
@dataclass(frozen=True)
class _Space:
    """Bind the safety predicate to one map and passage."""

    _scene: Scene

    def __call__(self) -> Clearance:
        (cells, width, spacing, _), (_, _, cell, _), (_, _, area) = self._scene
        return Clearance(Floor(cells, width), cell, spacing, area)


class _Selection(Protocol):
    """Express motion in the same frame as the selected observation point."""

    def model(
        self, motion: Estimate, trail: Trail, distance: float
    ) -> Continuation: ...
    def intent(self) -> tuple[str, Point]: ...
    def previous(self, forecast: Prediction) -> Goal: ...
    def select(
        self,
        model: Continuation,
        version: Version,
        point: Point,
        timing: tuple[int, float],
    ) -> Decision: ...


@final
@dataclass(frozen=True)
class _Choice(_Selection):
    """Apply the original odometry speed on each newly verified path."""

    _scene: Scene
    _robot: Point
    _travel: Travel
    _first: Point

    @override
    def intent(self) -> tuple[str, Point]:
        return self._scene[2][0], self._scene[1][3]

    @override
    def model(
        self, motion: Estimate, trail: Trail, distance: float
    ) -> Continuation:
        forward, yaw, _, _ = self._scene[1]
        if motion:
            stamp, point, (vx, vy), valid = motion
            velocity = (
                cos(yaw) * vx - sin(yaw) * vy,
                sin(yaw) * vx + cos(yaw) * vy,
            )
            motion = stamp, forward(point), velocity, valid
        return Continuation(
            motion, tuple(map(forward, trail)), distance, self._travel[2]
        )

    @override
    def previous(self, forecast: Prediction) -> Goal:
        """Keep a goal only behind the new stand-off on the same leg."""
        prior = self._travel[1]
        if not prior or not forecast or not forecast[1]:
            return prior
        (x, y), yaw = forecast[1]
        dx, dy = prior[0][0] - x, prior[0][1] - y
        ahead = dx * cos(yaw) + dy * sin(yaw)
        offset = dy * cos(yaw) - dx * sin(yaw)
        return prior if ahead <= 0 and abs(offset) < _CHANGE else ()

    @override
    def select(
        self,
        model: Continuation,
        version: Version,
        point: Point,
        timing: tuple[int, float],
    ) -> Decision:
        path, reason = version[3]
        reach = _Reach(self._scene, self._robot)
        forecast = (
            model.follow(path, self._robot, timing[0], reach)
            if reason == "planned"
            else ()
        )
        mode, goal = reach.goal(
            model, (point, self._first), (reason, timing[1]), forecast
        )
        if forecast:
            reason = "rejected" if goal else "standoff"
        chosen = model.choose(
            () if mode == "shared" else self.previous(forecast), goal, reach
        )
        return (
            mode if chosen else reason,
            "travel" if chosen else "hold",
            chosen,
            forecast,
        )


class _Reachable(Protocol):
    """Reuse the known floor beneath the robot and check camera rays."""

    def goal(
        self,
        model: Continuation,
        points: tuple[Point, Point],
        status: tuple[str, float],
        forecast: Prediction,
    ) -> tuple[str, Goal]: ...
    def aim(self, model: Continuation, forecast: Prediction) -> Goal: ...
    def approach(
        self, model: Continuation, first: Point, distance: float
    ) -> Goal: ...
    def observe(
        self, model: Continuation, point: Point, first: Point
    ) -> Goal: ...
    def __call__(self, point: Point) -> bool: ...


@final
@dataclass(frozen=True)
class _Reach(_Reachable):
    """Require the same physical margin as the observation viewpoint."""

    _scene: Scene
    _robot: Point

    @override
    def goal(
        self,
        model: Continuation,
        points: tuple[Point, Point],
        status: tuple[str, float],
        forecast: Prediction,
    ) -> tuple[str, Goal]:
        mode = self._scene[2][0]
        goal = self.aim(model, forecast)
        if mode in {"observation", "shared"}:
            goal = self.observe(model, *points)
        elif mode == "frontier" and status[0] in {
            "disconnected",
            "unsafe",
            "failed",
        }:
            mode = "observation"
            goal = self.approach(model, points[1], status[1])
        return mode, goal

    @override
    def aim(self, model: Continuation, forecast: Prediction) -> Goal:
        if not forecast:
            return ()
        target, goal, outstanding = forecast
        (cells, width, _, _), (_, _, cell, _), route = self._scene
        return (
            model.inspect(goal[0], target)
            if goal
            and outstanding
            and route[0] == "passage"
            and Floor(cells, width).clear(
                cell(goal[0]), cell(target), known=True
            )
            else goal
        )

    @override
    def approach(
        self, model: Continuation, first: Point, distance: float
    ) -> Goal:
        (cells, width, spacing, (x, y)), (forward, _, cell, last), _ = (
            self._scene
        )
        lookout = Lookout(Floor(cells, width), spacing, cell(self._robot))
        trail = cell(forward(first)), cell(last)
        _, points, _ = lookout.observe(trail, lookout.reached(), approach=True)
        for u, v in points:
            point = x + (u + 0.5) * spacing, y + (v + 0.5) * spacing
            if dist(point, last) >= distance and model.candidates((point,)):
                return model.inspect(point, last)
        return ()

    @override
    def observe(self, model: Continuation, point: Point, first: Point) -> Goal:
        (cells, width, spacing, _), (forward, _, cell, last), (_, _, area) = (
            self._scene
        )
        floor = Floor(cells, width)
        position = cell(point)
        trail = cell(forward(first)), cell(last)
        focus = Lookout(floor, spacing, cell(self._robot)).focus(
            position, trail, area, shared=self._scene[2][0] == "shared"
        )
        if self._scene[2][0] != "shared" and focus == (cell(last),):
            return model.inspect(point, last)
        return (
            (
                point,
                atan2(focus[0][1] - position[1], focus[0][0] - position[0]),
            )
            if focus
            else ()
        )

    @override
    def __call__(self, point: Point) -> bool:
        (cells, width, spacing, _), (_, _, cell, _), (mode, _, area) = (
            self._scene
        )
        floor = Floor(cells, width)
        if mode not in {"observation", "shared"}:
            area = Lookout(floor, spacing, cell(self._robot)).reached()
        return Waypoint(area, spacing).fits(cell(point), ceil(0.19 / spacing))


@final
@dataclass(frozen=True)
class _Survey:
    """Replace an information hold only with a feasible local view."""

    _mapping: Snapshot
    _travel: Travel
    _timing: tuple[int, float]
    _track: Track

    def __call__(
        self, fallback: tuple[Loss, Decision]
    ) -> tuple[Loss, Decision]:
        (episode, status, version, _), decision = fallback
        now, distance = self._timing
        prediction = decision[3]
        if decision[0] == "unknown" or (
            prediction and prediction[2] and not decision[2]
        ):
            axis = _Direction(self._mapping, self._track)(version[3][0])
            goal = Inspection(
                self._mapping, self._travel, distance, (episode[2] - now) / 1e9
            )(axis, rotate=bool(prediction))
            if goal:
                stamp = self._travel[0] if self._travel[1] == goal else now
                return (
                    episode,
                    status,
                    version,
                    (stamp, goal, self._travel[2]),
                ), ("survey", "travel", goal, prediction)
        return fallback


@final
@dataclass(frozen=True)
class _Direction:
    """Face the last supported leg or the observed approach to the gap."""

    _mapping: Snapshot
    _track: Track

    def __call__(self, path: Trail) -> tuple[Point, Point]:
        if path:
            span = 0.30
            return next(
                (p for p in reversed(path) if dist(p, path[-1]) >= span),
                path[0],
            ), path[-1]
        frame, _, _, last = self._mapping[0][1]
        return frame(Motion(self._track[0]).continuous()[0][1]), last
