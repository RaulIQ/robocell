"""Contact events observed in the simulated world."""

from dataclasses import dataclass, field
from typing import Protocol, final, override

import mujoco
from std_msgs.msg import String  # type: ignore[import-untyped]  # ROS generates message modules without types

from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.interfaces.topic import Topic


class _Collision(Protocol):
    """Resolve the body hit by a contact."""

    def root(self, geom: int) -> int: ...


@final
@dataclass(frozen=True)
class _Obstacle(_Collision):
    """Resolve contact geometry relative to the robot."""

    _model: mujoco.MjModel
    _robot: int

    @override
    def root(self, geom: int) -> int:
        """Find the top-level body of a collision geometry."""
        body = self._model.geom_bodyid[geom]
        while self._model.body_parentid[body]:
            body = self._model.body_parentid[body]
        return int(body)

    def __call__(self, contact: mujoco.MjContact) -> str:
        """Name the external object in one robot contact, if there is one."""
        bodies = tuple(
            self.root(geom) for geom in (contact.geom1, contact.geom2)
        )
        if self._robot not in bodies or bodies[0] == bodies[1]:
            return ""
        other = bodies[0] if bodies[1] == self._robot else bodies[1]
        geom = contact.geom1 if bodies[1] == self._robot else contact.geom2
        return str(
            self._model.geom(geom).name
            if other == 0
            else self._model.body(other).name
        )


@final
@dataclass(frozen=True)
class Contacts(Report):
    """Publish each new obstacle touching the robot for evaluation only."""

    _model: mujoco.MjModel
    _data: mujoco.MjData
    _topic: Topic
    _previous: Latest[frozenset[str]] = field(default_factory=Latest)

    @override
    def publish(self) -> None:
        """Report newly contacted bodies or static geometry by name."""
        obstacle = _Obstacle(self._model, self._model.body("base_link").id)
        current = {
            name
            for index in range(self._data.ncon)
            if (name := obstacle(self._data.contact[index]))
            not in {"", "floor"}
        }
        for name in sorted(
            current - next(iter(self._previous.read()), frozenset())
        ):
            self._topic.publish(String(data=name))
        self._previous.write(frozenset(current))
