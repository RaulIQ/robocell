"""Optional RoboCell Lite controller using the production search policies."""

from dataclasses import dataclass, field
from functools import partial
from itertools import starmap
from math import atan2, cos, dist, floor, hypot, remainder, sin, tau
from typing import Protocol, final, override

from robocell_lite import contracts as c

from robocell_sim.robot.implementations.detection.recent import OBSERVATION
from robocell_sim.robot.implementations.following.clearance import Clearance
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.implementations.following.forecast import Forecast
from robocell_sim.robot.implementations.following.junction import Junction
from robocell_sim.robot.implementations.following.lookout import Lookout
from robocell_sim.robot.implementations.following.motion import Motion
from robocell_sim.robot.implementations.following.recovery import Recovery
from robocell_sim.robot.implementations.following.revolution import (
    SPEED,
    Revolution,
)
from robocell_sim.robot.implementations.following.search import Search
from robocell_sim.robot.implementations.following.search_session import Session
from robocell_sim.robot.implementations.following.sightline import Sightline
from robocell_sim.robot.implementations.following.viewpoint import Vantage
from robocell_sim.robot.interfaces.forecasting import Goal, Prediction
from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.recovering import (
    Loss,
    Plan,
    Plans,
    Snapshot,
    Ticket,
)
from robocell_sim.robot.interfaces.searching import (
    History,
    Point,
    Track,
    Trail,
)
from robocell_sim.robot.interfaces.seeking import Action, Projection, View
from robocell_sim.robot.interfaces.space import Cell
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.pose.unreachable import UnreachableError

_TIMEOUT = 16_000_000_000
_DISTANCE = 1.0
_Sighting = tuple[int, Point] | tuple[()]
_Sweep = Revolution | tuple[()]
_Attempt = tuple[Loss | tuple[()], _Sweep]
_State = tuple[int, Session, _Sighting, _Attempt]
_Result = tuple[_Attempt, c.Action]
_RADIUS = 0.12
_BEARING = 0.25


@final
@dataclass(frozen=True)
class Lite(c.Policy):
    """Run one marker request until expiry or a simulator reset."""

    _marker: str
    _predictive: bool
    _state: Latest[_State] = field(default_factory=Latest, init=False)

    @override
    def reset(self) -> None:
        session = Session(Search(_TIMEOUT)).enable(b"lite", 0)
        self._state.write((0, session, (), ((), ())))

    @override
    def step(self, observation: c.Observation) -> c.Action:
        if not self._state.read():
            self.reset()
        previous, session, last, attempt = self._state.read()[0]
        now = round(observation()["time"] * 1e9)
        tick = _Tick(
            self._marker,
            self._predictive,
            (_Map(observation()["map"]), _Pose(observation()["pose"])),
            now,
        )
        session, last = tick.receive(session, last, observation()["samples"])
        session, event = tick.advance(session)
        updated, action = tick.decide((previous, session, last, attempt), event)
        self._state.write((now, session, last, updated))
        return action


class _Decision(Protocol):
    """Advance the request with only this tick's deliveries."""

    def receive(
        self, session: Session, last: _Sighting, samples: c.Samples
    ) -> tuple[Session, _Sighting]: ...
    def advance(self, session: Session) -> tuple[Session, Action]: ...
    def decide(self, state: _State, event: Action) -> _Result: ...


@final
@dataclass(frozen=True)
class _Tick(_Decision):
    """Connect new sightings and the current map to a single request."""

    _marker: str
    _predictive: bool
    _view: tuple["_Map", "_Pose"]
    _now: int

    @override
    def receive(
        self, session: Session, last: _Sighting, samples: c.Samples
    ) -> tuple[Session, _Sighting]:
        if last and self._now >= last[0] + _TIMEOUT:
            return session, last
        for frame in samples()["frames"]:
            timing = frame()["stamp"]()
            stamp = round(timing["captured"] * 1e9)
            if (
                round(timing["delivered"] * 1e9) != self._now
                or not 0 <= stamp <= self._now
                or self._now - stamp not in OBSERVATION
                or (last and stamp <= last[0])
            ):
                continue
            matches = tuple(
                d()["position"]
                for d in frame()["detections"]
                if d()["id"] == self._marker
            )
            if matches:
                last = stamp, (matches[0]()["x"], matches[0]()["y"])
                session = session.remember(*last, strict=self._predictive)
        return session, last

    @override
    def advance(self, session: Session) -> tuple[Session, Action]:
        try:
            return session.advance(
                self._now,
                _DISTANCE,
                partial(self._view[0].locate, self._view[1]),
                mapped="predictive" if self._predictive else True,
            )
        except UnreachableError:
            return session, ("wait",)

    @override
    def decide(self, state: _State, event: Action) -> _Result:
        previous, session, last, attempt = state
        if event[0] == "predict":
            return _Predictive(self._view, self._marker, self._now, previous)(
                event[1], event[2], attempt
            )
        goal: Goal
        mode, goal = "Hold", ()
        if event[0] == "follow" and last:
            target = last[1]
            point, _ = session.approach(
                _DISTANCE, target, self._view[1].robot()
            )
            mode, goal = (
                "Follow",
                (point, atan2(target[1] - point[1], target[0] - point[0])),
            )
        elif event[0] == "viewpoint":
            mode, goal = "Observe", event[1][:2]
        return ((), ()), c.Action(
            self._view[1].steer(goal), c.Diagnostics(mode, self._marker)
        )


@final
@dataclass(frozen=True)
class _Predictive:
    """Reserve a synchronous plan and report only supported predictions."""

    _view: tuple["_Map", "_Pose"]
    _marker: str
    _now: int
    _previous: int

    def __call__(
        self, owner: bytes, track: Track, attempt: _Attempt
    ) -> _Result:
        stamp = track[0][-1][0]
        loss: Loss = attempt[0] or (
            (owner, stamp, stamp + _TIMEOUT),
            "active",
            (0, (), (), ((), "new")),
            (self._now, (), ()),
        )
        loss, (_, choice, goal, forecast) = Recovery(loss).update(
            _Paths(self._view[0]),
            track,
            self._view[0].snapshot(track[0], self._view[1]),
            (self._now, _DISTANCE),
        )
        turn = self._view[1].sweep(choice, attempt[1], (self._now, loss[0][2]))
        if turn:
            return (loss, turn), c.Action(
                c.Command(0, SPEED), c.Diagnostics("Scan", self._marker)
            )
        predictions = _Evidence(track, loss[2][3][0])(
            forecast, 2 * self._now - self._previous
        )
        mode = (
            "Predict"
            if predictions and not predictions[0]()["exhausted"]
            else "Observe"
        )
        return (loss, ()), c.Action(
            self._view[1].steer(goal),
            c.Diagnostics(mode if goal else "Hold", self._marker, predictions),
        )


@final
@dataclass(frozen=True)
class _Evidence:
    """Project one more tick along the same validated target path."""

    _track: Track
    _path: Trail

    def __call__(
        self, prediction: Prediction, future: int
    ) -> tuple[c.Prediction, ...]:
        if not prediction:
            return ()
        exhausted = prediction[2] > 0 or prediction[0] == self._path[-1]
        estimates: tuple[c.Forecast, ...] = ()
        motion = Motion(self._track[0])()
        if motion and not exhausted:
            travel = hypot(*motion[2]) * ((future - motion[0]) / 1e9)
            route, remaining = Forecast(
                self._path, self._track[1], _DISTANCE, lambda _: True
            ).locate(travel)
            if remaining == 0:
                estimates = (c.Forecast(future / 1e9, c.Point(*route[-1])),)
        return (
            c.Prediction(
                tuple(starmap(c.Point, self._path)),
                estimates,
                _validated=True,
                _exhausted=exhausted,
            ),
        )


class _Steering(Protocol):
    """Express a waypoint as bounded body velocities."""

    def robot(self) -> Point: ...
    def sweep(
        self, choice: str, turn: _Sweep, timing: tuple[int, int]
    ) -> _Sweep: ...
    def base(self, point: Point) -> Point: ...
    def steer(self, goal: Goal) -> c.Command: ...


@final
@dataclass(frozen=True)
class _Pose(_Steering):
    """Steer towards the selected goal before aligning the camera."""

    _pose: c.Pose

    @override
    def sweep(
        self, choice: str, turn: _Sweep, timing: tuple[int, int]
    ) -> _Sweep:
        now, deadline = timing
        if choice == "scan":
            sweep = Revolution(now, self._pose()["yaw"])
            turn = sweep if sweep.possible(now, deadline) else ()
        if turn:
            turn = turn.advance(now, self._pose()["yaw"])
        return turn if turn and not turn.complete() else ()

    @override
    def robot(self) -> Point:
        pose = self._pose()
        return pose["x"], pose["y"]

    @override
    def base(self, point: Point) -> Point:
        pose = self._pose()
        x, y = point[0] - pose["x"], point[1] - pose["y"]
        angle = pose["yaw"]
        return x * cos(angle) + y * sin(angle), y * cos(angle) - x * sin(angle)

    @override
    def steer(self, goal: Goal) -> c.Command:
        if not goal:
            return c.Command(0, 0)
        point, yaw = goal
        x, y = self.base(point)
        distance = dist(self.robot(), point)
        angle = (
            atan2(y, x)
            if distance > _RADIUS
            else remainder(yaw - self._pose()["yaw"], tau)
        )
        linear = (
            min(0.22, distance)
            if distance > _RADIUS and abs(angle) < _BEARING
            else 0
        )
        return c.Command(linear, max(-0.8, min(0.8, 2 * angle)))


class _Projection(Protocol):
    """Express Lite observations in the frames expected by RoboCell."""

    def cell(self, point: Point) -> Cell: ...
    def center(self, cell: Cell) -> Point: ...
    def locate(
        self, pose: _Pose, previous: Point, last: Point
    ) -> Projection: ...
    def snapshot(self, history: History, pose: _Pose) -> Snapshot: ...
    def clearance(self, area: Region) -> Clearance: ...


@final
@dataclass(frozen=True)
class _Map(_Projection):
    """Use one observed map and one estimated pose per decision."""

    _map: c.Map

    @override
    def cell(self, point: Point) -> Cell:
        grid = self._map()["grid"]()
        origin = grid["origin"]()
        return (
            floor((point[0] - origin["x"]) / grid["resolution"]),
            floor((point[1] - origin["y"]) / grid["resolution"]),
        )

    @override
    def center(self, cell: Cell) -> Point:
        grid = self._map()["grid"]()
        origin = grid["origin"]()
        return (
            origin["x"] + (cell[0] + 0.5) * grid["resolution"],
            origin["y"] + (cell[1] + 0.5) * grid["resolution"],
        )

    @override
    def locate(self, pose: _Pose, previous: Point, last: Point) -> Projection:
        return (
            pose.base(previous),
            pose.base(last),
            _View(self, self._map, pose.robot(), (previous, last)),
        )

    @override
    def snapshot(self, history: History, pose: _Pose) -> Snapshot:
        grid, cells = self._map()["grid"](), self._map()["cells"]
        origin = grid["origin"]()
        trail = tuple(self.cell(p) for _, p in Motion(history).continuous())
        robot = self.cell(pose.robot())
        reason, points, area = Junction(
            cells, grid["width"], grid["resolution"], robot
        ).resolve(trail)
        if reason in {"passage", "frontier"} and not self.clearance(area).safe(
            trail[-1]
        ):
            lookout = Lookout(
                Floor(cells, grid["width"]), grid["resolution"], robot
            )
            reason, points, area = lookout.observe(
                trail, lookout.reached(), approach=True
            )
        return (
            (
                (
                    cells,
                    grid["width"],
                    grid["resolution"],
                    (origin["x"], origin["y"]),
                ),
                (lambda point: point, 0.0, self.cell, history[-1][1]),
                (reason, tuple(map(self.center, points)), area),
            ),
            pose.robot(),
            pose.base,
        )

    @override
    def clearance(self, area: Region) -> Clearance:
        grid = self._map()["grid"]()
        return Clearance(
            Floor(self._map()["cells"], grid["width"]),
            self.cell,
            grid["resolution"],
            area,
        )


@final
@dataclass(frozen=True)
class _View:
    """Select a known search viewpoint in the observed map."""

    _view: _Map
    _map: c.Map
    _robot: Point
    _track: tuple[Point, Point]

    def __call__(self, rejected: Trail) -> View:
        grid = self._map()["grid"]()
        vantage = Vantage(
            self._map()["cells"],
            grid["width"],
            grid["resolution"],
            tuple(map(self._view.cell, rejected)),
        )
        choices = Sightline(vantage, self._view.cell, self._view.center)(
            self._robot, self._track
        )
        if not choices:
            error = "No reachable search viewpoint on the observed map"
            raise UnreachableError(error)
        return *choices[0], "map"


@final
@dataclass(frozen=True)
class _Paths(Plans):
    """Try a direct segment and both elbows inside the selected passage."""

    _view: _Map
    _slot: Latest[tuple[Ticket, int, Plan]] = field(
        default_factory=Latest, init=False
    )

    @override
    def request(
        self,
        ticket: Ticket,
        area: Region,
        ends: tuple[Point, Point],
        deadline: int,
    ) -> None:
        start, end = ends
        paths = (
            ends,
            (start, (end[0], start[1]), end),
            (start, (start[0], end[1]), end),
        )
        path = next(filter(self._view.clearance(area).contains, paths), ())
        self._slot.write(
            (ticket, deadline, (path, "planned" if path else "blocked"))
        )

    @override
    def result(self, ticket: Ticket, now: int) -> Plan:
        if self._slot.read():
            request, deadline, path = self._slot.read()[0]
            if ticket == request and now < deadline:
                return path
        return (), "blocked"

    @override
    def cancel(self) -> None:
        self._slot.clear()

    @override
    def released(self) -> bool:
        return True
