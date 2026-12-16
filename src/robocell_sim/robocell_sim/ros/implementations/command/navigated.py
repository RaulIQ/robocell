"""Nav2 goals for target pursuit and viewpoint search."""

from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose

from robocell_sim.ros.messages import Header, PoseStamped


def goal(pose: PoseStamped, *, search: bool) -> NavigateToPose.Goal:
    """Keep capture time for Follow and use the latest transform for Search."""
    if search:
        return NavigateToPose.Goal(
            pose=PoseStamped(
                header=Header(frame_id=pose.header.frame_id), pose=pose.pose
            ),
            behavior_tree=f"{get_package_share_directory('robocell_sim')}/config/search.xml",
        )
    return NavigateToPose.Goal(pose=pose)
