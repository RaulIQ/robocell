"""Map transforms shared by navigation fixtures."""

from rclpy.time import Time
from robocell_sim.ros.messages import Header, TransformStamped


def mapped(stamp: int) -> TransformStamped:
    """Create a map correction at an explicit ROS timestamp."""
    transform = TransformStamped(
        header=Header(stamp=Time(nanoseconds=stamp).to_msg(), frame_id="map"),
        child_frame_id="odom",
    )
    transform.transform.rotation.w = 1.0
    return transform
