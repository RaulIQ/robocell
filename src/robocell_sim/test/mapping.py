"""Map corrections and occupancy grids for navigation tests."""

from dataclasses import dataclass
from typing import final

from rclpy.time import Time
from robocell_sim.ros.messages import Header, OccupancyGrid, TransformStamped


@final
@dataclass(frozen=True)
class _Correction:
    """Map correction for a particular odometry frame."""

    _frame: str

    def __call__(self, stamp: int, x: float = 0.0) -> TransformStamped:
        """Create a map correction at an explicit ROS timestamp."""
        transform = TransformStamped(
            header=Header(
                stamp=Time(nanoseconds=stamp).to_msg(),
                frame_id="map",
            ),
            child_frame_id=self._frame,
        )
        transform.transform.translation.x = x
        transform.transform.rotation.w = 1.0
        return transform


@final
@dataclass(frozen=True)
class _Grid:
    """Occupancy map with cell centers aligned to the coordinate axes."""

    _resolution: float

    def __call__(self, cells: tuple[int, ...], width: int) -> OccupancyGrid:
        """Create a one-meter grid with integer cell centers."""
        message = OccupancyGrid()
        message.header.frame_id = "map"
        message.info.resolution = self._resolution
        message.info.width = width
        message.info.height = len(cells) // width
        message.info.origin.position.x = -self._resolution / 2
        message.info.origin.position.y = -self._resolution / 2
        message.data = list(cells)
        return message


mapped = _Correction("odom")
grid = _Grid(1.0)
