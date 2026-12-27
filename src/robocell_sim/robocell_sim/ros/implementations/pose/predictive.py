"""Translate live maps and one capture sequence into guarded Search updates."""

import json
from collections.abc import Callable
from dataclasses import dataclass, field
from time import thread_time_ns
from typing import Protocol, final, override

from rclpy.time import Time

from robocell_sim.robot.implementations.following.recovery import Recovery
from robocell_sim.robot.interfaces.passages import Region
from robocell_sim.robot.interfaces.recovering import (
    Decision,
    Loss,
    Plans,
    Snapshot,
)
from robocell_sim.robot.interfaces.searching import Point, Track
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.pose.grid import Grid
from robocell_sim.ros.implementations.pose.mapped import Mapped
from robocell_sim.ros.implementations.pose.planar import Planar
from robocell_sim.ros.interfaces.planning import Plan, Planning, Ticket
from robocell_sim.ros.messages import (
    Buffer,
    GoalInfo,
    OccupancyGrid,
    String,
    TransformException,
)

_Pose = tuple[Planar, Planar]
_Outputs = tuple[Callable[[String], None], Callable[[String], None]]


class _Recovery(Protocol):
    """Coordinate one reservation and all of its planning attempts."""

    def __call__(
        self, now: int, request: bytes, track: Track, grid: OccupancyGrid
    ) -> None: ...
    def permit(self, grant: GoalInfo) -> None: ...
    def update(
        self,
        now: int,
        event: tuple[bytes, Track],
        grid: OccupancyGrid,
        poses: _Pose | tuple[()],
    ) -> None: ...
    def reject(self, stamp: int, point: Point) -> None: ...
    def stop(self, now: int) -> None: ...


@final
@dataclass(frozen=True)
class Predictive(_Recovery):
    """Hold ownership across pending acceptance, cancellation and result."""

    _planner: Planning
    _inputs: tuple[Buffer, float, int]
    _outputs: _Outputs
    _loss: Latest[Loss] = field(default_factory=Latest)

    @override
    def __call__(
        self, now: int, request: bytes, track: Track, grid: OccupancyGrid
    ) -> None:
        buffer = self._inputs[0]
        poses: _Pose | tuple[()] = ()
        try:
            frame = Planar(
                buffer.lookup_transform("map", "odom", Time()).transform
            )
            robot = buffer.lookup_transform(
                "map", "base_footprint", Time()
            ).transform
            poses = frame, Planar(robot)
        except TransformException:
            poses = ()
        self.update(now, (request, track), grid, poses)

    @override
    def permit(self, grant: GoalInfo) -> None:
        if losses := self._loss.read():
            key = (
                bytes(grant.goal_id.uuid),
                Time.from_msg(grant.stamp).nanoseconds,
            )
            self._loss.write(Recovery(losses[0]).permit(*key))

    @override
    def stop(self, now: int) -> None:
        if losses := self._loss.read():
            self._planner.cancel()
            released = self._planner.released()
            loss, decision = Recovery(losses[0]).stop(released=released)
            _Report(self._outputs, now)(loss, decision, ())
            if released:
                self._loss.clear()
            else:
                self._loss.write(loss)

    @override
    def reject(self, stamp: int, point: Point) -> None:
        if losses := self._loss.read():
            self._loss.write(Recovery(losses[0]).reject(stamp, point))

    @override
    def update(
        self,
        now: int,
        event: tuple[bytes, Track],
        grid: OccupancyGrid,
        poses: _Pose | tuple[()],
    ) -> None:
        track, capture = event[1], event[1][0][-1][0]
        episode = event[0], capture, capture + self._inputs[2]
        initial: Loss = (
            episode,
            "claim",
            (0, (), (), ((), "new")),
            (now, (), ()),
        )
        recovery = Recovery(next(iter(self._loss.read()), initial))
        if recovery.ending(episode, now):
            self.stop(now)
            return
        started = thread_time_ns()
        loss, decision = recovery.update(
            _Paths(grid, self._planner),
            track,
            _Snapshot(grid, track)(poses),
            (now, self._inputs[1]),
        )
        self._loss.write(loss)
        _Report(
            self._outputs,
            now,
            Time.from_msg(grid.header.stamp).nanoseconds,
            thread_time_ns() - started,
        )(loss, decision, track[0][-1][1])


@final
@dataclass(frozen=True)
class _Snapshot:
    """Convert one grid and transform into map evidence."""

    _grid: OccupancyGrid
    _track: Track

    def __call__(self, poses: _Pose | tuple[()]) -> Snapshot | tuple[()]:
        if not poses or not Mapped(self._grid, poses[0]).aligned():
            return ()
        frame, base = poses
        robot = base.forward((0.0, 0.0))
        info = self._grid.info
        origin = info.origin.position
        mapped = Mapped(self._grid, frame)
        route = mapped.resolve(self._track[0], robot)
        return (
            (
                (
                    self._grid.data,
                    info.width,
                    info.resolution,
                    (origin.x, origin.y),
                ),
                (
                    frame.forward,
                    frame.yaw(),
                    Grid(self._grid).cell,
                    frame.forward(self._track[0][-1][1]),
                ),
                route,
            ),
            robot,
            base.inverse,
        )


@final
@dataclass(frozen=True)
class _Paths(Plans):
    """Associate each path ticket with this exact ROS occupancy message."""

    _grid: OccupancyGrid
    _planner: Planning

    @override
    def request(
        self,
        ticket: Ticket,
        area: Region,
        ends: tuple[Point, Point],
        deadline: int,
    ) -> None:
        self._planner.request(ticket, (self._grid, area), ends, deadline)

    @override
    def result(self, ticket: Ticket, now: int) -> Plan:
        return self._planner.result(ticket, now)

    @override
    def cancel(self) -> None:
        self._planner.cancel()

    @override
    def released(self) -> bool:
        return self._planner.released()


@final
@dataclass(frozen=True)
class _Report:
    """Publish replay evidence and one ordered control decision."""

    _outputs: _Outputs
    _now: int
    _stamp: int = 0
    _cost: int = 0

    def __call__(
        self, loss: Loss, decision: Decision, last: Point | tuple[()]
    ) -> None:
        (
            (owner, capture, deadline),
            _,
            (revision, scene, ticket, (path, result)),
            _,
        ) = loss
        reason, action, goal, prediction = decision
        pose = (*goal[0], goal[1]) if goal else ()
        record: dict[str, object] = {
            "request": owner.hex(),
            "capture_ns": capture,
            "deadline_ns": deadline,
            "stamp_ns": self._now,
            "frame": "map",
            "revision": revision,
            "cpu_ns": self._cost,
            "plan": ticket[2] if ticket else 0,
            "result": result,
            "reason": reason,
            "action": action,
            "path": path,
            "goal": pose,
        }
        if scene and last:
            record.update(
                map_from_odom=(*scene[1][0]((0.0, 0.0)), scene[1][1]),
                map_ns=self._stamp,
                route=scene[2][0],
                waypoints=scene[2][1],
                observed=scene[1][0](last),
            )
        if prediction:
            record.update(
                target=prediction[0],
                outstanding=prediction[2],
                state="exhausted" if prediction[2] else "predicting",
            )
        self._outputs[0](String(data=json.dumps(record)))
        self._outputs[1](
            String(
                data=json.dumps(
                    [owner.hex(), capture, deadline, self._now, action, pose]
                )
            )
        )
