# Sensor graph for paired trials

Use this launch inside a fresh, headless ROS 2 Jazzy workspace with the
[Compose Cyclone DDS profile](../../../compose.yaml). Its 4 MiB receive
buffer request matters for the full-resolution RGB stream. From the
repository root, build through `robocell_sim` and source the result.

```sh
python -m colcon build --executor sequential --packages-up-to robocell_sim
source install/setup.bash
trial=$(mktemp -d)
ros2 launch docs/following/transfer/sensors.launch.xml \
  rtabmap_database:="$trial/map.db"
```

The launch rejects an omitted path or an existing file before starting
any nodes. Keep the directory for one run only. Start the paired MuJoCo
driver in the same ROS domain. It owns the only physics clock, camera,
wheel feedback and command source. This launch starts no simulator,
viewer, teleop, Nav2 policy or ground-truth stream.

- Publish `/clock` and `/imu` at 100 Hz and `/joint_states` at 50 Hz.
  Advance the clock before waiting for `/odometry/filtered`. Keep the robot
  still until the gyro has two seconds of stationary data and
  `/imu/calibrated` is active. Start the trial clock after warm-up.
- Send the [four camera streams](../../ros-2.md#realsense-d415) directly
  on `/camera` with matching capture stamps every 0.1 simulated seconds.
  The registration node fills upsampling holes as in cube following.
  Watch the acquisition stamps with a bounded wait. A missing RGB frame
  does not establish that the detector missed the marker.
- ArUco tracks marker 0. The [profiling topics](../control.md) identify
  the RGB input and camera observations. Read `/target/pose` in `odom`
  after TF catches up. Preserve both capture and receipt times.
- Read `/scan/depth` in `camera_depth_frame`. RTAB-Map combines
  `/scan/navigation` with RGB-D, publishes `/map` and supplies the
  `map` to `odom` transform. Use the filtered pose and transforms at
  capture time. Stop the launch with SIGINT after the trial.

RTAB-Map can warn that its reliable raw IMU subscription is incompatible
with the simulated best-effort publisher. The board supplies no orientation.
The gyro node receives the raw data, and the EKF uses the calibrated yaw
rate together with wheel and visual odometry. Check these outputs during
warm-up. A running graph alone does not demonstrate controller agreement.
