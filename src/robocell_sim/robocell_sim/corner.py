"""A Waffle Pi and an ArUco cube at one workshop corner."""

from __future__ import annotations

from contextlib import ExitStack
from dataclasses import dataclass, field
from math import pi
from pathlib import Path
from typing import TYPE_CHECKING, final, override

import cv2
import mujoco
import numpy as np
from ament_index_python.packages import get_package_share_directory

from robocell_sim.episode import Plant
from robocell_sim.hardware.implementations.camera.paired import Paired
from robocell_sim.hardware.implementations.camera.rendered import Rendered
from robocell_sim.hardware.implementations.physics.cube import Cube
from robocell_sim.robot.implementations.detection.survey import Survey
from robocell_sim.ros.implementations.latest import Latest
from robocell_sim.ros.implementations.physics.trial import Trial

if TYPE_CHECKING:
    from collections.abc import Callable

    from robocell_sim.episode import Pose, Reading
    from robocell_sim.robot.interfaces.travel import Travel

_TURN = 32


@final
@dataclass(frozen=True)
class _Scene:
    """An L-shaped wall and a movable four-sided ArUco target."""

    _swap: bool

    def __call__(self, path: Path) -> mujoco.MjSpec:
        """Configure a fresh workshop with physical walls and cube."""
        spec = mujoco.MjSpec.from_file(str(path / "workshop_props.xml"))
        spec.stat.extent = 6
        spec.add_numeric(name="prop_bounds", data=(-4, 4, -4, 4))
        spec.worldbody.add_geom(
            spec.find_default("wall"),
            name="wall_0",
            pos=(0, 0.241, 0.25),
            size=(1, 0.001, 0.25),
        )
        spec.worldbody.add_geom(
            spec.find_default("wall"),
            name="wall_1",
            pos=(0.999, 1.12, 0.25),
            size=(0.001, 0.88, 0.25),
        )
        box = spec.body("follow_cube").geoms[0]
        box.contype = box.conaffinity = 1
        if self._swap:
            _Alternate(spec)()
        return spec


@final
@dataclass(frozen=True)
class _Alternate:
    """The second physical texture on the programmable target."""

    _spec: mujoco.MjSpec

    def __call__(self) -> None:
        """Load the other marker into the model before renderer startup."""
        marker = cv2.aruco.generateImageMarker(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 1, 256
        )
        self._spec.add_texture(
            name="aruco_1",
            type=mujoco.mjtTexture.mjTEXTURE_2D,
            width=256,
            height=256,
            nchannel=3,
            data=np.repeat(marker, 3).tolist(),
        )
        self._spec.add_material(name="aruco_1", textures=("", "aruco_1"))


@final
@dataclass(frozen=True)
class _Optics:
    """Paired RGB-D resources with a shared release scope."""

    _stack: ExitStack

    def __call__(self, data: mujoco.MjData) -> Paired:
        """Attach both optical sensors to the same physics state."""
        color = mujoco.Renderer(data.model, 1080, 1920)
        self._stack.callback(color.close)
        depth = mujoco.Renderer(data.model, 720, 1280)
        self._stack.callback(depth.close)
        return Paired(Rendered(color, data, "camera_rgb"), depth, data)


@final
@dataclass(frozen=True)
class _Target:
    """Place the target at the initial pose in the corner."""

    _data: mujoco.MjData

    def __call__(self) -> Cube:
        """Initialize kinematics for the first camera capture."""
        cube = Cube(
            self._data,
            self._data.model.body("follow_cube").mocapid.item(),
            0.05,
            (2.0, 0.0, pi / 2),
        )
        cube.place()
        mujoco.mj_forward(self._data.model, self._data)
        return cube


@final
@dataclass(frozen=True)
class _View:
    """Read only simultaneous captures and preserve the previous map."""

    _camera: Paired
    _cells: Latest[tuple[int, ...]]
    _swap: bool

    def __call__(self, data: mujoco.MjData, pose: Pose) -> Reading:
        """Sample the camera on alternate decisions."""
        tick = round(data.time * 10)
        if tick % 2:
            return tick / 10, pose, self._cells.read()[0], ()
        if self._swap and tick == _TURN:
            model = data.model
            model.geom_matid[
                model.geom_matid == model.material("aruco_0").id
            ] = model.material("aruco_1").id
        cells, marker = Survey(self._cells.read()[0])(
            pose, self._camera.frame()
        )
        self._cells.write(cells)
        return tick / 10, pose, cells, (tick / 10, marker)


@final
@dataclass(frozen=True)
class Bend(Plant):
    """Own exactly one isolated, deterministic workshop until reset or close."""

    _session: Latest[
        tuple[ExitStack, mujoco.MjData, Callable[[float, float], Travel], _View]
    ] = field(default_factory=Latest)

    @override
    def reset(self, seed: int, *, swap: bool) -> Reading:
        """Replace the complete sensor, wheel and ROS state."""
        self.close()
        directory = Path(get_package_share_directory("robocell_sim"))
        with ExitStack() as stack:
            data = mujoco.MjData(
                _Scene(swap)(directory / "models/waffle_pi").compile()
            )
            cube = _Target(data)()
            drive = Trial(stack)(data, cube)
            view = _View(_Optics(stack)(data), Latest(((-1,) * 6400,)), swap)
            reading = view(data, (0.0, 0.0, 0.0))
            self._session.write((stack.pop_all(), data, drive, view))
            return reading

    @override
    def step(self, linear: float, angular: float) -> Reading:
        """Hold the requested twist for 100 ms of simulation time."""
        _, data, drive, view = self._session.read()[0]
        travel = drive(linear, angular)
        return view(data, (*travel.position(), travel.heading()))

    @override
    def close(self) -> None:
        """Brake and release active resources exactly once."""
        for stack, _, _, _ in self._session.read():
            self._session.clear()
            stack.close()
