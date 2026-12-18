"""Nav2 goals for target pursuit and viewpoint search."""

from dataclasses import dataclass
from typing import Literal, final

from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose

from robocell_sim.ros.messages import Header, PoseStamped


@final
@dataclass(frozen=True)
class Goal:
    """Select the behavior tree and clock for the destination."""

    _pose: PoseStamped

    def __call__(
        self, mode: Literal["home", "follow", "search"]
    ) -> NavigateToPose.Goal:
        """Preserve capture time for Follow and refresh it for Search."""
        if mode == "follow":
            return NavigateToPose.Goal(pose=self._pose)
        pose = (
            PoseStamped(
                header=Header(frame_id=self._pose.header.frame_id),
                pose=self._pose.pose,
            )
            if mode == "search"
            else self._pose
        )
        return NavigateToPose.Goal(
            pose=pose,
            behavior_tree=f"{get_package_share_directory('robocell_sim')}/config/{mode}.xml",
        )
