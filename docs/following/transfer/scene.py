"""Private MuJoCo fixtures matched to resolved Lite scenes."""

from dataclasses import dataclass
from math import atan2, cos, hypot, sin, tau
from pathlib import Path
from typing import final

import mujoco
from robocell_lite import contracts as c
from robocell_sim.hardware.implementations.physics.cube import Cube


@final
@dataclass(frozen=True)
class Scene:
    """Build fresh Waffle Pi physics without exposing the layout to control."""

    _directory: Path

    def __call__(
        self, scene: c.Scene
    ) -> tuple[mujoco.MjModel, mujoco.MjData, Cube]:
        """Place the robot and a four-face target in the benchmark frame."""
        marker = scene()["target"]()["marker"]()
        if marker["id"] != "blue" or marker["fov"] != tau:
            message = "The workshop requires a full-circle blue marker"
            raise ValueError(message)
        model, height = _Model(self._directory)(scene)
        data = mujoco.MjData(model)
        target = scene()["target"]()["pose"]()
        cube = Cube(
            data,
            model.body("follow_cube").mocapid.item(),
            height,
            (target["x"], target["y"], target["yaw"]),
        )
        cube.place()
        mujoco.mj_forward(model, data)
        return model, data, cube


@final
@dataclass(frozen=True)
class _Model:
    """Compile the robot spawn and collision geometry for one trial."""

    _directory: Path

    def __call__(self, scene: c.Scene) -> tuple[mujoco.MjModel, float]:
        spec = _Layout(self._directory)(scene)
        robot = scene()["robot"]()["pose"]()
        base = spec.body("base_link")
        base.pos[:2] = (robot["x"], robot["y"])
        base.quat[:] = (cos(robot["yaw"] / 2), 0, 0, sin(robot["yaw"] / 2))
        (box,) = (
            geom
            for geom in spec.body("follow_cube").geoms
            if geom.type == mujoco.mjtGeom.mjGEOM_BOX
        )
        box.contype = box.conaffinity = 1
        return spec.compile(), float(box.size[2])


@final
@dataclass(frozen=True)
class _Layout:
    """Place wall segments in a fresh workshop specification."""

    _directory: Path

    def __call__(self, scene: c.Scene) -> mujoco.MjSpec:
        spec = mujoco.MjSpec.from_file(
            str(self._directory / "workshop_props.xml")
        )
        spec.stat.extent = 6
        grid = scene()["grid"]()
        origin = grid["origin"]()
        x, y = origin["x"], origin["y"]
        spec.add_numeric(
            name="prop_bounds",
            data=(
                x,
                x + grid["width"] * grid["resolution"],
                y,
                y + grid["height"] * grid["resolution"],
            ),
        )
        for index, wall in enumerate(scene()["walls"]):
            start, end = wall()["start"](), wall()["end"]()
            dx, dy = end["x"] - start["x"], end["y"] - start["y"]
            spec.worldbody.add_geom(
                spec.find_default("wall"),
                name=f"wall_{index}",
                pos=(
                    (start["x"] + end["x"]) / 2,
                    (start["y"] + end["y"]) / 2,
                    0.25,
                ),
                size=(hypot(dx, dy) / 2, 0.001, 0.25),
                euler=(0, 0, atan2(dy, dx)),
            )
        return spec
