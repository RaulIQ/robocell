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
    """Draw the clipped field of view from the current camera pose."""

    _data: mujoco.MjData
    _camera: str
    _range: tuple[float, float]

    @override
    def paint(self, scene: mujoco.MjvScene) -> None:
        camera = self._data.camera(self._camera)
        model = self._data.model
        width, height = model.cam_resolution[camera.id]
        vertical = tan(radians(model.cam_fovy[camera.id]) / 2)
        horizontal = vertical * width / height
        rays = np.array([
            (-horizontal, -vertical, -1.0),
            (horizontal, -vertical, -1.0),
            (horizontal, vertical, -1.0),
            (-horizontal, vertical, -1.0),
        ]) @ camera.xmat.reshape(3, 3).T
        near, far = [
            camera.xpos + distance * rays for distance in self._range
        ]
        edges = [
            *zip(near, far, strict=True),
            *zip(near, np.roll(near, -1, axis=0), strict=True),
            *zip(far, np.roll(far, -1, axis=0), strict=True),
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
