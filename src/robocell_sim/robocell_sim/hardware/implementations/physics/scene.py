"""MuJoCo workshop initialization independent of ROS and the viewer."""

import math
from dataclasses import dataclass
from pathlib import Path
from typing import final

import mujoco


@final
@dataclass(frozen=True)
class Scene:
    """A workshop with the selected physical fixtures."""

    _directory: Path
    _corridor: bool
    _corner: bool
    _landmarks: bool

    def __call__(
        self, yaw: float, fixture: str = "workshop"
    ) -> tuple[mujoco.MjModel, mujoco.MjData]:
        """Restore the start keyframe with the requested heading."""
        layout = next(
            (
                name
                for selected, name in (
                    (self._corridor, "workshop_corridor"),
                    (self._corner, "workshop_corner"),
                    (self._landmarks, "workshop_landmarks"),
                )
                if selected
            ),
            fixture,
        )
        model = mujoco.MjModel.from_xml_path(
            str(self._directory / f"{layout}.xml")
        )
        data = mujoco.MjData(model)
        start = "offset" if layout == "offset" else "start"
        mujoco.mj_resetDataKeyframe(model, data, model.key(start).id)
        data.qpos[3:7] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
        mujoco.mj_forward(model, data)
        return model, data
