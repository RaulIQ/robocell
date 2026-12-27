"""Target planning on the same passage that admitted the waypoint."""

from dataclasses import dataclass, field
from typing import final, override

from robocell_sim.robot.implementations.following.clearance import Clearance
from robocell_sim.robot.implementations.following.floor import Floor
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.pose.grid import Grid
from robocell_sim.ros.interfaces.planning import (
    Bounds,
    Ends,
    Plan,
    Planning,
    Ticket,
)


@final
@dataclass(frozen=True)
class Admitted(Planning):
    """Complete one bounded walk before returning to the recovery loop."""

    _answer: Latest[tuple[Ticket, int, Plan]] = field(default_factory=Latest)

    @override
    def request(
        self, ticket: Ticket, bounds: Bounds, ends: Ends, deadline: int
    ) -> None:
        message, area = bounds
        grid = Grid(message)
        space = Clearance(
            Floor(message.data, message.info.width),
            grid.cell,
            message.info.resolution,
            area,
        )
        path = space.route(*ends, grid.center)
        reason = "planned" if path else "disconnected"
        self._answer.write((ticket, deadline, (path, reason)))

    @override
    def result(self, ticket: Ticket, now: int) -> Plan:
        if ticket and (answers := self._answer.read()):
            current, deadline, plan = answers[0]
            if ticket == current and now < deadline:
                return plan
        return (), "obsolete"

    @override
    def cancel(self) -> None:
        self._answer.clear()

    @override
    def released(self) -> bool:
        return True
