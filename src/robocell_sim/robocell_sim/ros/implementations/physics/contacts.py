"""Contact events observed in the simulated world."""

from dataclasses import dataclass
from typing import final, override

import mujoco
from std_msgs.msg import String  # type: ignore[import-untyped]  # ROS generates message modules without types

from robocell_sim.hardware.interfaces.report import Report
from robocell_sim.ros.interfaces.topic import Topic


def root(model: mujoco.MjModel, geom: int) -> int:
    """Find the top-level body of a collision geometry."""
    body = model.geom_bodyid[geom]
    while model.body_parentid[body]:
        body = model.body_parentid[body]
    return int(body)


def name_of(
    model: mujoco.MjModel, contact: mujoco.MjContact, robot: int
) -> str:
    """Name the external object in one robot contact, if there is one."""
    bodies = tuple(root(model, geom) for geom in (contact.geom1, contact.geom2))
    if robot not in bodies or bodies[0] == bodies[1]:
        return ""
    other = bodies[0] if bodies[1] == robot else bodies[1]
    geom = contact.geom1 if bodies[1] == robot else contact.geom2
    return str(model.geom(geom).name if other == 0 else model.body(other).name)


@final
@dataclass(frozen=True)
class Contacts(Report):
    """Publish each new obstacle touching the robot for evaluation only."""

    _model: mujoco.MjModel
    _data: mujoco.MjData
    _topic: Topic
    _previous: set[str]

    @override
    def publish(self) -> None:
        """Report newly contacted bodies or static geometry by name."""
        robot = self._model.body("base_link").id
        current = {
            name
            for contact in self._data.contact
            if (name := name_of(self._model, contact, robot))
            not in {"", "floor"}
        }
        for name in sorted(current - self._previous):
            self._topic.publish(String(data=name))
        self._previous.clear()
        self._previous.update(current)
