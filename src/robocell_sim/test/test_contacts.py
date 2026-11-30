"""Tests for reporting robot contacts without feeding them to control."""

from pathlib import Path
from typing import Any

import mujoco
from hamcrest import assert_that, equal_to
from robocell_sim.ros.implementations.physics.contacts import Contacts

from test.kept import Kept


def test_contacts_reports_the_obstacle_hit_by_the_robot() -> None:
    """A robot-wall overlap produces a named contact event."""
    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).parents[1] / "models/waffle_pi/workshop.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    data.qpos[0:2] = (2.9, 0.0)
    mujoco.mj_forward(model, data)
    messages: list[Any] = []
    Contacts(model, data, Kept(messages), set()).publish()
    assert_that(
        [message.data for message in messages],
        equal_to(["wall_east"]),
        "the simulator did not report the robot contact",
    )
