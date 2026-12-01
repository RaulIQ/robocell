"""Camera field-of-view lines for the MuJoCo viewer."""

from dataclasses import dataclass
from math import radians, tan
from typing import final, override

import mujoco
import numpy as np

from robocell_sim.display.interfaces.overlay import Overlay


@final
@dataclass(frozen=True)
class Frustum(Overlay):
    """Draw the viewing pyramid from the current camera pose."""

    _data: mujoco.MjData
    _camera: str
    _distance: float

    @override
    def paint(self, scene: mujoco.MjvScene) -> None:
        camera = self._data.camera(self._camera)
        model = self._data.model
        width, height = model.cam_resolution[camera.id]
        vertical = self._distance * tan(radians(model.cam_fovy[camera.id]) / 2)
        horizontal = vertical * width / height
        corners = np.array([
            (-horizontal, -vertical, -self._distance),
            (horizontal, -vertical, -self._distance),
            (horizontal, vertical, -self._distance),
            (-horizontal, vertical, -self._distance),
        ]) @ camera.xmat.reshape(3, 3).T + camera.xpos
        edges = [
            *((camera.xpos, corner) for corner in corners),
            *zip(corners, np.roll(corners, -1, axis=0), strict=True),
        ]
        for start, end in edges[: scene.maxgeom - scene.ngeom]:
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_LINE,
                np.zeros(3),
                np.zeros(3),
                np.eye(3).ravel(),
                np.array([0.2, 0.9, 1.0, 0.85], dtype=np.float32),
            )
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_LINE, 2, start, end)
            scene.ngeom += 1
