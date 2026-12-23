"""Planning-only access to the map-frame NavFn server."""

from dataclasses import dataclass, field
from functools import partial
from math import dist, isfinite
from typing import Protocol, final, override

from nav2_msgs.action import ComputePathToPose
from rclpy.task import Future

from robocell_sim.robot.implementations.following.clearance import Clearance
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.robot.interfaces.searching import Point
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.pose.grid import Grid
from robocell_sim.ros.interfaces.planning import (
    Bounds,
    Ends,
    Plan,
    Planning,
    Ticket,
)
from robocell_sim.ros.interfaces.planning_service import Service
from robocell_sim.ros.messages import GoalStatus, OccupancyGrid, PoseStamped

_TOLERANCE = 0.1
_LIMIT = 12_000


class _Validation(Protocol):
    """Map endpoints and the route allowed between them."""

    def goal(self) -> ComputePathToPose.Goal: ...
    def pose(self, point: Point) -> PoseStamped: ...
    def check(self, result: ComputePathToPose.Result) -> Plan: ...
    def validate(self, result: ComputePathToPose.Result) -> Plan: ...


@final
@dataclass(frozen=True)
class _Route(_Validation):
    """Bind the planner's frame and tolerances to the requested endpoints."""

    _ends: Ends
    _space: Clearance

    @override
    def goal(self) -> ComputePathToPose.Goal:
        start, end = self._ends
        return ComputePathToPose.Goal(
            start=self.pose(start),
            goal=self.pose(end),
            planner_id="GridBased",
            use_start=True,
        )

    @override
    def pose(self, point: Point) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x, pose.pose.position.y = point
        return pose

    @override
    def check(self, result: ComputePathToPose.Result) -> Plan:
        path = result.path
        poses = path.poses
        if result.error_code or not 1 < len(poses) <= _LIMIT:
            reason = "invalid"
        elif path.header.frame_id != "map" or any(
            pose.header.frame_id != "map" for pose in poses
        ):
            reason = "frame"
        else:
            return self.validate(result)
        return (), reason

    @override
    def validate(self, result: ComputePathToPose.Result) -> Plan:
        poses = result.path.poses
        points = tuple(
            (pose.pose.position.x, pose.pose.position.y) for pose in poses
        )
        start, end = self._ends
        if max(dist(start, points[0]), dist(end, points[-1])) > _TOLERANCE:
            reason = "endpoint"
        elif not self._space.contains((start, *points, end)):
            reason = "unsafe"
        else:
            prefix = () if start == points[0] else (start,)
            suffix = () if end == points[-1] else (end,)
            return (*prefix, *points, *suffix), "planned"
        return (), reason


class _Replies(Protocol):
    """Correlate action acceptance, cancellation and terminal status."""

    def start(self, endpoint: Service, bounds: Bounds, ends: Ends) -> None: ...

    def accept(self, route: _Validation, future: Future) -> None: ...
    def finish(self, route: _Validation, future: Future) -> None: ...
    def withdraw(self, future: Future) -> None: ...
    def aligned(self, grid: OccupancyGrid) -> bool: ...


@final
@dataclass(frozen=True)
class NavFn(Planning):
    """Retain a planning slot until the old action actually terminates."""

    _endpoint: Service
    _active: Latest[tuple[Ticket, int]] = field(default_factory=Latest)
    _pending: Latest[tuple[Future, _Validation]] = field(default_factory=Latest)
    _answer: Latest[Plan] = field(default_factory=Latest)

    @override
    def request(
        self, ticket: Ticket, bounds: Bounds, ends: Ends, deadline: int
    ) -> None:
        if not self.released() or (ticket and not any(ticket[0])):
            self.cancel()
            return
        self._active.write((ticket, deadline))
        self._answer.clear()
        if not ticket:
            self._answer.write(((), "transform"))
        elif not self._endpoint.server_is_ready():
            self._answer.write(((), "unavailable"))
        else:
            _Exchange(self._pending, self._answer).start(
                self._endpoint, bounds, ends
            )

    @override
    def result(self, ticket: Ticket, now: int) -> Plan:
        active = self._active.read()
        reason = "pending"
        if not ticket:
            reason = "transform"
        elif not active or active[0][0] != ticket:
            reason = "obsolete"
        elif now >= active[0][1]:
            reason = "timeout"
        elif answer := self._answer.read():
            return answer[0]
        return (), reason

    @override
    def released(self) -> bool:
        return not self._pending.read()

    @override
    def cancel(self) -> None:
        pending = self._pending.read()
        if self._active.read() and pending:
            exchange = _Exchange(self._pending, self._answer)
            pending[0][0].add_done_callback(exchange.withdraw)
        self._active.clear()


@final
@dataclass(frozen=True)
class _Exchange(_Replies):
    """Watch a single action handle until termination."""

    _pending: Latest[tuple[Future, _Validation]]
    _answer: Latest[Plan]

    @override
    def start(self, endpoint: Service, bounds: Bounds, ends: Ends) -> None:
        grid, area = bounds
        if (
            not self.aligned(grid)
            or not isfinite(grid.info.resolution)
            or grid.info.resolution <= 0
            or grid.info.width * grid.info.height != len(grid.data)
            or not grid.data
        ):
            self._answer.write(((), "map"))
            return
        space = Clearance(
            Floor(grid.data, grid.info.width),
            Grid(grid).cell,
            grid.info.resolution,
            area,
        )
        if not all(map(space.permits, ends)):
            self._answer.write(((), "outside"))
            return
        route = _Route(ends, space)
        future = endpoint.send_goal_async(route.goal())
        self._pending.write((future, route))
        future.add_done_callback(partial(self.accept, route))

    @override
    def aligned(self, grid: OccupancyGrid) -> bool:
        origin = grid.info.origin
        q = origin.orientation
        point = origin.position
        return (
            grid.header.frame_id == "map"
            and (q.x, q.y, q.z, abs(q.w)) == (0.0, 0.0, 0.0, 1.0)
            and all(map(isfinite, (point.x, point.y)))
        )

    @override
    def withdraw(self, future: Future) -> None:
        if (
            not future.exception()
            and (handle := future.result())
            and handle.accepted
        ):
            handle.cancel_goal_async()

    @override
    def accept(self, route: _Validation, future: Future) -> None:
        if not (active := self._pending.read()) or active[0][1] is not route:
            return
        if future.exception() or not (handle := future.result()):
            self._answer.write(((), "fault"))
        elif not handle.accepted:
            self._answer.write(((), "rejected"))
            self._pending.clear()
        else:
            handle.get_result_async().add_done_callback(
                partial(self.finish, route)
            )

    @override
    def finish(self, route: _Validation, future: Future) -> None:
        if not (active := self._pending.read()) or active[0][1] is not route:
            return
        if (
            future.exception()
            or not (reply := future.result())
            or reply.status
            not in {
                GoalStatus.STATUS_SUCCEEDED,
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
            }
        ):
            self._answer.write(((), "fault"))
            return
        self._pending.clear()
        self._answer.write(
            route.check(reply.result)
            if reply.status == GoalStatus.STATUS_SUCCEEDED
            else ((), "failed")
        )
