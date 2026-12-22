"""Draw diagnostics only for an active audience."""

import cv2
import numpy as np
import pytest
from cv_bridge import CvBridge
from hamcrest import assert_that, equal_to
from rclpy.time import Time
from robocell_sim.robot.implementations.detection.detection import Detected
from robocell_sim.robot.implementations.detection.projection import Projected
from robocell_sim.robot.implementations.detection.recent import Recent
from robocell_sim.ros.implementations.camera.surveyed import Surveyed
from robocell_sim.ros.implementations.pose.observed import Observed
from robocell_sim.ros.messages import CameraInfo, Header, Image, PoseStamped

from test.instant import Instant
from test.kept import Kept


def survey(audience: list[str], events: list[object]) -> Surveyed:
    """Observe target and preview messages in publication order."""
    bridge = CvBridge()
    return Surveyed(
        Recent(Instant(23.0)),
        Observed(
            Detected(
                cv2.aruco.ArucoDetector(
                    cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
                ),
                7,
                Projected((3, 3)),
            ),
            bridge,
        ),
        (bridge, (Kept(events.append), lambda: len(audience))),
        (events.append, events.append),
    )


def test_a_pose_precedes_drawing_only_while_the_screen_is_watched() -> None:
    """A pose precedes drawing only while the screen is watched."""
    audience: list[str] = []
    events: list[object] = []
    camera = survey(audience, events)
    image = Image(
        header=Header(stamp=Time(seconds=23).to_msg(), frame_id="rgb")
    )
    expected = show(camera, image, events, audience)
    preview = CvBridge().cv2_to_imgmsg(
        np.zeros((9, 13, 3), dtype=np.uint8), "rgb8"
    )
    preview.header = image.header
    assert_that(
        events,
        equal_to([expected, expected, "drawing", preview, expected]),
        "the pose did not precede the requested preview",
    )


def test_rejections_report_loss_and_show_the_original_to_viewers() -> None:
    """Rejections always report loss and only show the original to viewers."""
    audience: list[str] = []
    events: list[object] = []
    camera = survey(audience, events)
    image = Image(header=Header(frame_id="rgb"))
    camera(image, Image(), CameraInfo())
    for viewers, reason in ((["rviz"], "invalid_depth"), ([], "lost")):
        audience[:] = viewers
        camera.reject(image, reason)
    assert_that(
        events,
        equal_to(["stale", "invalid_depth", image, "lost"]),
        "the camera did not report rejections to the right audience",
    )


def show(
    camera: Surveyed, image: Image, events: list[object], audience: list[str]
) -> PoseStamped:
    """Collect frames with and without a viewer."""

    def draw() -> np.ndarray[tuple[int, int, int], np.dtype[np.uint8]]:
        events.append("drawing")
        return np.zeros((9, 13, 3), dtype=np.uint8)

    reading = ((1.2, 0.1, 2.4), "optical", 23.0, True)
    for viewers in ([], ["rviz"], []):
        audience[:] = viewers
        camera.show(image, reading, draw)
    return camera.pose(image, "optical", reading[0])


def frames(stamp: int) -> tuple[Image, Image, CameraInfo]:
    """Pair a stamped marker with registered depth and calibration."""
    bridge = CvBridge()
    pixels = np.full((120, 160), 255, dtype=np.uint8)
    pixels[25:90, 45:110] = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 65
    )
    image = bridge.cv2_to_imgmsg(
        cv2.cvtColor(pixels, cv2.COLOR_GRAY2RGB).astype(np.uint8), "rgb8"
    )
    image.header.stamp = Time(nanoseconds=stamp).to_msg()
    depth = bridge.cv2_to_imgmsg(
        np.full(pixels.shape, 1347, dtype=np.uint16), "16UC1"
    )
    calibration = CameraInfo(
        header=Header(frame_id="optical"),
        k=[180.0, 0.0, 77.0, 0.0, 175.0, 57.0, 0.0, 0.0, 1.0],
    )
    return image, depth, calibration


@pytest.mark.parametrize(
    ("age", "valid"),
    [
        (-10_001_000, False),
        (-10_000_000, True),
        (0, True),
        (500_000_000, True),
        (500_001_000, False),
    ],
)
def test_detection_uses_the_rgb_capture_time(age: int, *, valid: bool) -> None:
    """The camera uses the simulation clock even while paused."""
    events: list[object] = []
    camera = survey([], events)
    image, depth, calibration = frames(23_000_000_000 - age)
    camera(image, depth, calibration)
    camera(image, depth, calibration)
    pose = camera.pose(image, "optical", (0.0, 0.0, 1.347))
    assert_that(
        events,
        equal_to([pose, pose] if valid else ["stale", "stale"]),
        "detection did not apply the observation window to the RGB stamp",
    )
