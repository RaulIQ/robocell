"""Diagnostics follow the current audience without delaying target observations."""

import cv2
import numpy as np
from cv_bridge import CvBridge
from hamcrest import assert_that, equal_to
from rclpy.time import Time
from robocell_sim.robot.implementations.detection.detection import Detected
from robocell_sim.robot.implementations.detection.projection import Projected
from robocell_sim.ros.implementations.camera.surveyed import Surveyed, pose
from robocell_sim.ros.implementations.pose.observed import Observed
from robocell_sim.ros.messages import CameraInfo, Header, Image

from test.kept import Kept


def survey(audience: list[str], events: list[object]) -> Surveyed:
    bridge = CvBridge()
    return Surveyed(
        lambda stamp: stamp > 0,
        Observed(Detected(cv2.aruco.DICT_4X4_50, 7, Projected((3, 3))), bridge),
        (bridge, Kept(events, audience)),
        (events.append, events.append),
    )


def test_a_pose_precedes_drawing_only_while_the_screen_is_watched() -> None:
    audience: list[str] = []
    events: list[object] = []
    camera = survey(audience, events)
    image = Image(header=Header(stamp=Time(seconds=23).to_msg(), frame_id="rgb"))

    def draw() -> np.ndarray[tuple[int, int, int], np.dtype[np.uint8]]:
        events.append("drawing")
        return np.zeros((9, 13, 3), dtype=np.uint8)

    reading = ((1.2, 0.1, 2.4), "optical", 23.0, True)
    camera.show(image, reading, draw)
    audience.append("rviz")
    camera.show(image, reading, draw)
    audience.clear()
    camera.show(image, reading, draw)
    expected = pose(image, "optical", reading[0])
    preview = CvBridge().cv2_to_imgmsg(np.zeros((9, 13, 3), dtype=np.uint8), "rgb8")
    preview.header = image.header
    assert_that(
        events,
        equal_to([expected, expected, "drawing", preview, expected]),
        "viewer changes delayed the pose or triggered an unwanted preview",
    )


def test_rejections_always_report_loss_and_only_show_the_original_to_viewers() -> None:
    audience: list[str] = []
    events: list[object] = []
    camera = survey(audience, events)
    image = Image(header=Header(frame_id="rgb"))
    camera(image, Image(), CameraInfo())
    audience.append("rviz")
    camera.reject(image, "invalid_depth")
    audience.clear()
    camera.reject(image, "lost")
    assert_that(
        events,
        equal_to(["stale", "invalid_depth", image, "lost"]),
        "the camera dropped a rejection or published an unwatched image",
    )
