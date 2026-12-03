"""Run a bounded MuJoCo camera outage scenario and save its verdict and trace."""

import argparse
import csv
import json
import os
import shlex
import signal
import subprocess
import time
from dataclasses import astuple
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist  # type: ignore[import-untyped]
from nav_msgs.msg import Odometry  # type: ignore[import-untyped]
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import RGBDImage  # type: ignore[import-untyped]
from std_msgs.msg import String  # type: ignore[import-untyped]

from docs.following.camera_outage_metrics import Outage, Reading, measure

OUTAGES = (
    Outage("straight", 2.0, 3.5, 6.0),
    Outage("turn", 14.5, 16.0, 18.7),
    Outage("pallet", 23.3, 24.8, 27.0),
)


def command(moment: float) -> Twist:
    """Drive out and back, turn toward the pallet, then hold forward against it."""
    message = Twist()
    if moment < 6.0:
        message.linear.x = 0.13
    elif moment < 12.0:
        message.linear.x = -0.13
    elif 12.5 <= moment < 18.78:
        message.angular.z = 0.25
    elif 19.0 <= moment < 27.0:
        message.linear.x = 0.26
    return message


def capture(process: subprocess.Popen[bytes], readings: list[Reading]) -> None:
    """Relay synchronized frames except during the scheduled outage windows."""
    node = rclpy.create_node(
        "camera_outage_validation",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    camera = node.create_publisher(RGBDImage, "/camera/rgbd_image", 1)
    drive = node.create_publisher(Twist, "/cmd_vel", 1)
    beginning: float | None = None
    ready = False

    def now() -> float:
        return node.get_clock().now().nanoseconds / 1e9

    def frame(message: RGBDImage) -> None:
        if beginning is None:
            camera.publish(message)
            return
        stamp = Time.from_msg(message.header.stamp).nanoseconds / 1e9 - beginning
        blocked = any(outage.start <= stamp < outage.end for outage in OUTAGES)
        if not blocked:
            camera.publish(message)
        readings.append(Reading("dropped" if blocked else "forwarded", stamp, now() - beginning, ()))

    def odometry(topic: str, message: Odometry) -> None:
        nonlocal ready
        if topic == "visual":
            ready = True
        if beginning is not None:
            stamp = Time.from_msg(message.header.stamp).nanoseconds / 1e9 - beginning
            twist = message.twist
            readings.append(Reading(
                topic,
                stamp,
                now() - beginning,
                (twist.twist.linear.x, twist.twist.angular.z, twist.covariance[0]),
            ))

    def contact(message: String) -> None:
        if beginning is not None and message.data == "pallet":
            stamp = now() - beginning
            readings.append(Reading("pallet", stamp, stamp, ()))

    node.create_subscription(RGBDImage, "/validation/rgbd", frame, qos_profile_sensor_data)
    node.create_subscription(String, "/contacts", contact, 10)
    for topic, source in (
        ("wheel", "/wheel/odometry"),
        ("relay", "/fusion/wheel"),
        ("visual", "/fusion/visual"),
        ("ekf", "/odometry/filtered"),
        ("truth", "/ground_truth/odom"),
    ):
        node.create_subscription(
            Odometry, source, lambda message, name=topic: odometry(name, message),
            qos_profile_sensor_data,
        )
    deadline = time.monotonic() + 100.0
    sent = -1.0
    try:
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError(f"ROS launch exited early with code {process.returncode}")
            rclpy.spin_once(node, timeout_sec=0.01)
            clock = now()
            if beginning is None and clock >= 4.0 and ready and drive.get_subscription_count():
                beginning = clock
            if beginning is None or clock - beginning - sent < 0.04:
                continue
            sent = clock - beginning
            drive.publish(command(sent))
            if sent >= 27.15:
                return
        raise TimeoutError("Camera outage scenario did not finish within 100 wall seconds")
    finally:
        drive.publish(Twist())
        node.destroy_node()


def main() -> int:
    """Launch the production nodes and return a nonzero status on a failed check."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=175)
    parser.add_argument("--domain", type=int, default=74)
    arguments = parser.parse_args()
    if not 0 <= arguments.domain <= 101:
        parser.error("The ROS domain must be between 0 and 101")
    output = arguments.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    launch = [
        "ros2", "launch", str(Path(__file__).with_suffix(".launch.xml")),
        f"seed:={arguments.seed}", f"database:={output / 'rtabmap.db'}",
    ]
    (output / "command.txt").write_text(shlex.join(launch) + "\n")
    readings: list[Reading] = []
    rclpy.init(domain_id=arguments.domain)
    failures: list[str] = []
    try:
        with (output / "launch.log").open("w") as log:
            process = subprocess.Popen(
                launch, env={**os.environ, "ROS_DOMAIN_ID": str(arguments.domain)},
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
            try:
                capture(process, readings)
            except RuntimeError as error:
                failures.append(str(error))
            except TimeoutError as error:
                failures.append(str(error))
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=15)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait(timeout=5)
    finally:
        rclpy.try_shutdown()
        with (output / "samples.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("topic", "stamp", "received", "forward", "yaw", "variance"))
            writer.writerows(
                (topic, stamp, received, *values)
                for topic, stamp, received, values in map(astuple, readings)
            )
    verdicts = {outage.name: measure(outage, readings) for outage in OUTAGES}
    passed = not failures and not any(verdict["failures"] for verdict in verdicts.values())
    (output / "summary.json").write_text(
        json.dumps({"seed": arguments.seed, "passed": passed, "errors": failures, "outages": verdicts}, indent=2)
        + "\n"
    )
    print(f"{'PASS' if passed else 'FAIL'} camera_outage ({output / 'summary.json'})")
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
