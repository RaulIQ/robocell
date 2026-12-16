"""MuJoCo workshop initialization independent of ROS and the viewer."""

import math
from pathlib import Path

import mujoco


def scene(
    directory: Path,
    yaw: float,
    *,
    corridor: bool,
    corner: bool,
    landmarks: bool,
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Load the selected workshop and apply the heading at the start keyframe."""
    layout = "workshop_landmarks" if landmarks else "workshop"
    if corridor:
        layout = "workshop_corridor"
    elif corner:
        layout = "workshop_corner"
    model = mujoco.MjModel.from_xml_path(str(directory / f"{layout}.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("start").id)
    data.qpos[3:7] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
    mujoco.mj_forward(model, data)
    return model, data
