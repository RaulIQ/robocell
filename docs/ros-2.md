# ROS 2 reference

This reference describes the default RGB-D workshop launch. See the [mapping
guide](mapping/README.md) for the SLAM frame tree.

## Topics

Rates count in simulated time. QoS is what `ros2 topic info -v` reports for
the publisher, or for the subscription on `/cmd_vel`.

| Topic                 | Type                     | Rate          | QoS                              | Why this QoS                                                                                                   |
| --------------------- | ------------------------ | ------------- | -------------------------------- | -------------------------------------------------------------------------------------------------------------- |
| `/clock`              | `rosgraph_msgs/Clock`    | 100 Hz        | reliable, keep last 10           | Timers of every `use_sim_time` node step on it; the message is tiny, so delivery overhead is small.                |
| `/ground_truth/odom`  | `nav_msgs/Odometry`      | 50 Hz         | reliable, keep last 10           | It is the reference that estimates are judged against, so a gap would skew the error.                         |
| `/tf`                 | `tf2_msgs/TFMessage`     | 50 Hz, ≤ 20 Hz | reliable, keep last 10 and 100   | TF buffers interpolate between transforms, and a missing one breaks lookups; the footprint comes from the EKF at 50 Hz, the wheels from `robot_state_publisher` at its own 20 Hz cap. |
| `/wheel/odometry`     | `nav_msgs/Odometry`      | 50 Hz         | reliable, keep last 10           | Each pose builds on the one before, and estimators that fuse it expect every one; it is small.                |
| `/imu/calibrated` | `sensor_msgs/Imu` | up to 100 Hz after calibration | best effort, keep last 5 | Raw acquisition stamps and acceleration, with the stationary gyro offset removed. |
| `/gyro/state` | `std_msgs/String` | on change | reliable, transient local | Reports `calibrating` or `ready`, including to late subscribers. |
| `/odometry/filtered` | `nav_msgs/Odometry` | 50 Hz | reliable, keep last 10 | The EKF pose and velocity after fusing wheel and gyro measurements. |
| `/tf_static`          | `tf2_msgs/TFMessage`     | once          | reliable, transient local        | Fixed frames go out once, so a node that starts late must still get them.                                     |
| `/robot_description`  | `std_msgs/String`        | once          | reliable, transient local        | RViz may start after `robot_state_publisher` and still needs the URDF.                                        |
| `/joint_states`       | `sensor_msgs/JointState` | 50 Hz         | reliable, keep last 10           | A small message; reliable publishing also serves `robot_state_publisher`, which subscribes best effort.        |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | 29.4 Hz target | reliable, keep last 5 | The depth stream supplies range measurements for the RGB-D pipeline. |
| `/camera/image_raw`   | `sensor_msgs/Image`      | 29.4 Hz       | best effort, keep last 5         | A frame is 6.2 MB and only the newest one matters, so a lost frame is skipped rather than resent late.         |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | 29.4 Hz       | reliable, keep last 10           | Readers pair it with each picture; it is small, and reliable serves readers of either kind.                    |
| `/cmd_vel`            | `geometry_msgs/Twist`    | as sent       | reliable, keep last 10           | Reliable delivery carries fresh commands, and the watchdog stops stale input.                              |
| `/imu`                | `sensor_msgs/Imu`        | 100 Hz        | best effort, keep last 5         | Readings come every 10 ms, so a late resend is worth less than the next fresh reading.                         |

## Frames

![TF tree of the simulator](tf_tree.svg)

The tree above comes from `ros2 run tf2_tools view_frames` against the launch
file; the same tree is in [tf_tree.pdf](tf_tree.pdf).

| Frame                      | Meaning                                                                                                                       |
| -------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| `world`                    | The MuJoCo world, fixed forever; the true pose lives here, so truth and every estimate can be compared in it.                  |
| `odom`                     | Where odometry counts from; it moves smoothly and never jumps, but drifts from `world`. A static transform pins it to `world` where the robot starts. |
| `base_footprint`           | The robot on the floor: its position and heading, with no height, roll or pitch.                                             |
| `base_link`                | The body of the robot, 0.01 m above the footprint, centered between the wheels.                                              |
| `wheel_left_link`, `wheel_right_link` | The wheels, turned by the angles in `/joint_states`.                                                              |
| `caster_back_left_link`, `caster_back_right_link` | The rear casters, fixed to the body.                                                                  |
| `imu_link`                 | The IMU on the control board, where the IMU driver publishes `/imu`.                                                         |
| `camera_link`, `camera_rgb_frame` | The camera body and its lens, x forward as on the robot.                                                              |
| `camera_rgb_optical_frame` | The lens in optical axes, z forward, x right and y down, where pictures and their calibration live.                          |

## Sensor time and TF2

Use the acquisition time in `header.stamp` to place a measurement in
space. The camera records MuJoCo time when it queues a snapshot for
rendering. The RGB image, depth image and both calibrations share that stamp.
The [scan adapter](../src/robocell_scan/scan.cpp) checks TF at the depth
stamp. [ArUco](../src/robocell_camera/aruco.cpp) transforms each detected
pose at the RGB stamp. If TF is behind the camera, the latest transform
helps decide whether to wait.

Planning also needs the robot's current pose. Once the target observation
is in `odom`, [the approach planner](../src/robocell_sim/robocell_sim/ros/implementations/pose/offered.py)
uses the latest `odom → base_footprint` to choose where to drive.
Search uses the latest map correction. Home records the initial pose in
`map` and checks that SLAM is still current. Use the ROS clock to
measure the age of a sample and a monotonic clock to measure elapsed
wall time between callbacks. A simulation pause separates the two.

With visual fusion enabled, the EKF receives `/fusion/wheel`,
`/fusion/visual` and `/imu/calibrated` asynchronously. It retains 0.7 s
of history for delayed measurements. Each relay preserves its source
timestamp, including when slip changes the wheel covariance.
See the [timing and tracking checks](following/README.md#distinguishing-timing-errors-from-tracking-loss)
for an example of a gap in visual velocity while scans continued.

## Wheel odometry and EKF

The `odometry` node converts wheel angles from `/joint_states` to encoder
ticks. For each reading, it publishes forward speed and yaw rate over the
last two readings, with their variances, on `/wheel/odometry` as
`nav_msgs/Odometry`. It uses the wheel acquisition timestamp.
The wheel node publishes no TF; the EKF owns `odom → base_footprint`.
The footprint lies on the floor under `base_link` and keeps only its
heading, so `robot_state_publisher` alone lifts `base_link` 0.01 m above it, as
the URDF says. The odometry starts at zero, so `odom` lies where the robot
starts, and from there it drifts from the true pose as the wheels slip.

```console
ros2 topic echo --once /joint_states
ros2 topic echo --once /wheel/odometry
ros2 run tf2_ros tf2_echo odom camera_depth_frame
```

Its parameters are `resolution` (4096 ticks per wheel turn), `wheel_radius`
(0.033 m), `wheel_separation` (0.288 m), `left_joint` and `right_joint`
(`wheel_left_joint` and `wheel_right_joint`), `odom_frame` (`odom`),
`base_frame` (`base_footprint`), and `linear_variance` (7.1e-6 (m/s)²) and
`angular_variance` (7.9e-5 (rad/s)²), the spread it reports for the forward speed
and the yaw rate. These are measured on collision-free simulated routes;
see the [covariance calibration](accuracy/README.md#4-wheel-covariances-and-ekf).
They do not compensate for gyro bias or contact-induced wheel slip.

The `ekf_filter_node` from `robot_localization` fuses the forward speed and
yaw rate of `/wheel/odometry` with the corrected gyro yaw rate of
`/imu/calibrated`. It runs at
50 Hz on simulated time in planar mode, publishes `nav_msgs/Odometry` on
`/odometry/filtered`, and publishes `odom → base_footprint` on `/tf`. Its
configuration lives in [`ekf.yaml`](../src/robocell_sim/config/ekf.yaml). It uses neither
the pose derived from the same wheels nor the IMU acceleration or orientation.
The IMU reports no orientation, and its acceleration still includes gravity.
The filter weights both yaw rates by their reported variances; it does not
estimate the gyro bias or correct drift against an external position source.
The separate `gyro.py` node estimates the constant offset before fusion.
The optional route and map windows use wheel encoders and the clean MuJoCo gyro.

```console
ros2 topic echo --once /odometry/filtered
ros2 run tf2_ros tf2_echo odom base_footprint
```

## IMU and gyro calibration

The simulator reads the gyro and accelerometer at 100 Hz of simulated time
and publishes on `/imu` as `sensor_msgs/Imu` in `imu_link`. The message
includes gravity in the measured acceleration.

Like a cheap MEMS chip, the board does not read its sensors exactly. Its gyro
carries a bias on each axis, drawn once at start from a normal distribution
with a deviation of 0.0075 rad/s and logged in one line, and both sensors add a
fresh normal noise to every axis of every measurement: 0.001 rad/s for the gyro
and 0.02 m/s² for the accelerometer. Each measurement draws its noise exactly
once, so the readings are tied to simulated acquisition times. The `sim` node
takes these as the parameters `gyro_bias`, `gyro_noise` and
`accelerometer_noise`, all standard deviations; the v0 windows still read the
clean MuJoCo gyro.

The bias and the noise come from one generator, seeded by the `seed` parameter.
A negative seed, the default, picks a fresh random one, so every run gets a bias
of its own; the start log names the seed next to the bias, so any run can be
repeated. A fixed seed gives the same bias and the same noise on every run,
which is what an experiment needs to compare two estimators on one gyro. About
one run in five draws a z bias under 0.002 rad/s, too small to see the heading
drift, so pick a seed whose logged bias is large enough.

At rest, the accelerometer reports about 9.81 m/s² up. A left turn
produces a positive z-axis angular velocity. The orientation covariance
starts at -1 to mark orientation as unavailable. The `gyro_variance` and
`accelerometer_variance` parameters default to the squares of the injected
noise standard deviations.

Keep the robot still after startup until `/gyro/state` reports `ready`.
Calibration requires two continuous seconds of simulated time, at least 100
unique IMU timestamps, fresh stationary wheel feedback and stable gyro
readings. Motion or a gap above 50 ms restarts the window. Until calibration
finishes, the EKF uses the wheels alone; raw `/imu` stays available, and
`/imu/calibrated` publishes nothing. The estimated offset is then fixed during
motion, so real turns are preserved. Corrected messages retain the original
header and acceleration and add the offset estimate's uncertainty to the
angular covariance. A backwards IMU clock or a changed IMU frame requires
calibration again; restarting `gyro.py` also starts a new calibration.

```console
ros2 topic echo --once /gyro/state
ros2 launch robocell_sim workshop.launch.xml gyro_calibration_duration:=3.0
```

This compensates constant bias; temperature-dependent bias, wheel slip and
external motion while calibrating remain outside this estimate. The robot
must actually be stationary: stopped wheel encoders cannot detect every case
of sliding or being carried. See the [gyro verification](gyro/README.md)
for parameters, a repeatable comparison and measured heading errors.

The launch file sets the errors of the IMU board and the variances the driver
reports from one place. Its arguments `gyro_bias` (0.0075 rad/s), `gyro_noise`
(0.001 rad/s), `accelerometer_noise` (0.02 m/s²) and `seed` (-1) go to the
simulator, and `gyro_variance` and `accelerometer_variance` go to the driver,
defaulting to the squares of the matching noises. So by default `/imu` reports
exactly the noise the board adds, and one argument changes both.

```console
ros2 launch robocell_sim workshop.launch.xml gyro_noise:=0.005
```

Now the gyro bytes jitter by about five units, and `/imu` reports a gyro
variance of 2.5e-5. Setting a variance by hand breaks that match on purpose,
to study an estimator that gives the sensor more weight.

```console
ros2 launch robocell_sim workshop.launch.xml gyro_noise:=0.005 gyro_variance:=1e-8
```

Write every value with a decimal point, such as `gyro_bias:=0.0` rather than
`gyro_bias:=0`, since ROS 2 reads a bare `0` as an integer and refuses it for
a parameter declared as a float.

## Camera-derived range scans

Mapping, follow and cube modes use the D415 depth image to produce
`/scan/depth`. The adapter publishes the result on `/scan/slam` for RTAB-Map
or `/scan/navigation` for Nav2. These topics use `sensor_msgs/LaserScan`
to represent distances measured by the camera. The plain workshop publishes
camera images without starting the conversion.

The fixed `base_scan` frame in the robot description locates the passive
housing. The simulator retains its mass and inertia without running a driver.

## RealSense D415

The simulated RealSense D415 renders color at 1920 × 1080 and depth at
1280 × 720. Both image topics share the simulated timestamp. RGB-D rendering and
publication run in a camera thread, so they do not stall physics. Its one-entry
queue replaces a stale scene snapshot with the newest one under overload and
reports delivered pairs, dropped frames and maximum queue delay on shutdown.
The workshop profile delivers 29.4 frames per simulated second. The
interactive cube profile with depth SLAM delivers 14.7 Hz at the same
resolution.

| Image topic | Encoding | Optical frame | Camera info |
| --- | --- | --- | --- |
| `/camera/image_raw` | `rgb8` | `camera_rgb_optical_frame` | `/camera/camera_info` |
| `/camera/depth/image_raw` | `16UC1` in millimeters | `camera_depth_optical_frame` | `/camera/depth/camera_info` |

When the camera relay is enabled, MuJoCo publishes these four streams
over Cyclone DDS under `/sim/camera`. Only [the C++ relay](mapping/transfer/relay.md)
subscribes to those inputs. It uses intra-process delivery for readers in
`/rgbd_container`. Use the public `/camera` topics above for visualization
and recording. The relay preserves the optical frames and simulation
timestamps. The standalone workshop publishes directly on `/camera`.

The two ideal pinhole cameras use separate projections. Depth uses the D415
720p vertical field of view of 40°. Color uses the sensor's 42.5° vertical
field of view. The optical centers are offset
laterally by the nominal 15 mm from the RealSense ROS description. Depth
samples below the 720p minimum of 450 mm are published as zero. MuJoCo supplies
geometric depth without simulating stereo matching, lens distortion, or
rolling shutter.

[RealSense D400 datasheet](https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf)
[RealSense ROS D415 model](https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_description/urdf/_d415.urdf.xacro)

```console
ros2 topic hz /camera/image_raw
ros2 topic hz /camera/depth/image_raw
ros2 topic echo --once /camera/depth/camera_info
```
