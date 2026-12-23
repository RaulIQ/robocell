"""Build a fixed occupancy map from the static simulation geometry."""

from collections.abc import Callable

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String

from docs.following.occlusion import fixture, walls
from docs.following.scenarios import CAPTURE_OUTAGE, Scenario, robot_origin


def occupancy(scenario: Scenario) -> OccupancyGrid:
    model = fixture(scenario)
    west, east, south, north = model.numeric("prop_bounds").data
    boxes = walls(model)
    spacing = 0.05
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = spacing
    grid.info.width = round((east - west) / spacing)
    grid.info.height = round((north - south) / spacing)
    x, y, _ = robot_origin(scenario)
    grid.info.origin.position.x = west - x
    grid.info.origin.position.y = south - y
    grid.info.origin.orientation.w = 1.0
    grid.data = [
        100
        if any(
            min(u + spacing, right) - max(u, left) > 1e-9
            and min(v + spacing, top) - max(v, bottom) > 1e-9
            for left, right, bottom, top in boxes
        )
        else 0
        for row in range(grid.info.height)
        for v in (south + row * spacing,)
        for column in range(grid.info.width)
        for u in (west + column * spacing,)
    ]
    return grid


def outage(
    node: Node,
    beginning: Callable[[], float | None],
    trace: list[dict],
) -> None:
    """Withhold real detections for one scheduled loss on the fixed map."""
    poses = node.create_publisher(PoseStamped, "/target/pose", 1)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    statuses = node.create_publisher(String, "/target/status", qos)
    lost = False

    def elapsed(stamp: float) -> float:
        start = beginning()
        return stamp - start if start is not None else -1.0

    def blocked(moment: float) -> bool:
        return CAPTURE_OUTAGE[0] <= moment < CAPTURE_OUTAGE[1]

    def now() -> float:
        return elapsed(node.get_clock().now().nanoseconds / 1e9)

    def pose(message: PoseStamped) -> None:
        nonlocal lost
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        moment = elapsed(stamp / 1e9)
        if blocked(moment):
            trace.append(
                {
                    "event": "capture_suppressed",
                    "time": moment,
                    "stamp_ns": stamp,
                }
            )
        else:
            poses.publish(message)
            if lost:
                statuses.publish(String(data="detected"))
                lost = False

    def status(message: String) -> None:
        if not blocked(now()):
            statuses.publish(message)

    def expire() -> None:
        nonlocal lost
        moment = now()
        if not lost and CAPTURE_OUTAGE[0] + 0.5 <= moment < CAPTURE_OUTAGE[1]:
            statuses.publish(String(data="lost"))
            lost = True

    node.create_subscription(PoseStamped, "/validation/target/pose", pose, 1)
    node.create_subscription(String, "/validation/target/status", status, qos)
    node.create_timer(0.1, expire)
