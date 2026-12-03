# robocell

## What v0 does

v0 drives a simulated TurtleBot3 Waffle Pi through a 6 by 6 m workshop in
MuJoCo from the keyboard. Its odometry takes the distance from the wheel
encoders and the turn from an integrated gyro, a 360-ray lidar ranges the
room five times a second, and a camera renders what the robot sees. Optional windows plot the
route against the ground truth, the latest lidar scan, the camera image and
two maps of the room, by the true pose and by odometry; the viewer marks
every lidar echo, and the console warns when the wheels slip.

![v0 driving a loop through the workshop](docs/v0.gif)

A scripted loop at three times the real speed: the workshop with the lidar
echoes, the robot camera, the lidar scan and the route by odometry against
the MuJoCo ground truth.

## What v0.5 does

v0.5 puts the simulator on ROS 2, so the rest of a robot stack can talk to it
the way it will talk to the real Waffle Pi. One node publishes the simulated
clock, the true pose, the wheel joints, the footprint in TF, the lidar scan
and the camera picture with its calibration, each at its own rate in simulated
time, and takes velocity commands on `/cmd_vel`. One launch file adds the URDF,
a fixed `world` frame and an RViz view with the robot model, its frames, the
true pose, the lidar echoes and the camera picture with the scene drawn over
it. Every stand-in for real hardware is listed under
[Temporary bridges](#temporary-bridges) with what replaces it.

![v0.5 in RViz next to the MuJoCo viewer](docs/v0.5.gif)

RViz on the left and the MuJoCo viewer on the right, both following one drive
through the workshop: the camera picture and the same picture with the scene
drawn over it, the lidar echoes in green and the true pose as a red arrow.

## Layout

The `robocell_sim` package splits into four worlds. Each world keeps all its
interfaces in one `interfaces` folder and sorts its `implementations` into one
folder per device or subject:

| Package    | Role                                       | Implementations                                        |
| ---------- | ------------------------------------------ | ------------------------------------------------------ |
| `hardware` | stands in for the real TurtleBot3          | `physics`, `imu`, `motor`, `wheels`, `lidar`, `camera` |
| `robot`    | would run on a real TurtleBot3 under ROS 2 | `drive`, `motor`, `command`, `odometry`, `lidar`, `detection`, `following` |
| `display`  | stands in for RViz and a web console       | `route`, `lidar`, `maps`, `camera`, `control`          |
| `ros`      | carries the simulation to ROS 2            | `wiring`, `clock`, `pose`, `wheels`, `lidar`, `camera` |

For example, the `Imu` interface lives in `hardware/interfaces`, while
`hardware/implementations/imu` holds `Sensed`, which reads it from MuJoCo, and
`Sampled`, which publishes simulated IMU measurements over ROS 2.

Nothing under `robot` imports MuJoCo, and a test keeps it that way. Only `ros`
imports ROS message types, so the other worlds test without them; ROS
generates its message modules without types, so `ros` alone suppresses those
type checks, line by line for mypy and by folder for Pylance.
`main.py` wires objects from all four worlds together.

## Build a workshop map

Start the SLAM mapping mode with the normal simulator and control panel:

```console
ros2 launch robocell_sim mapping.launch.xml
```

RViz displays `/map`; SLAM owns `map -> odom` while the EKF supplies
`odom -> base_footprint`. The package includes a recorded occupancy map in
`maps/workshop.yaml` and `maps/workshop.pgm`. See the [mapping guide](docs/mapping/README.md)
for map-saving and loading commands, the repeatable route, fixed-frame
accuracy measurements and evidence of loop closure.

## Work with Codex and Claude Code

Run Codex or Claude Code from the repository checkout on the host. Build the
development image and run project commands through Docker Compose:

```console
docker compose build dev
docker compose run --rm dev python -m pytest
```

Compose mounts the checkout at `/ws`, so the container sees edits made on
the host. If you have an existing VS Code dev container, use
**Dev Containers: Rebuild and Reopen in Container** to apply the new
configuration. Review and trust the project hooks in your host checkout.
The shared EO gate uses a dedicated Python environment on the host. Set it
up from the repository root. With ROS 2 Jazzy on Ubuntu 24.04, use Python 3.12:

```console
source /opt/ros/jazzy/setup.bash
python3.12 -m venv --system-site-packages .venv-eo
.venv-eo/bin/python -m pip install --upgrade pip
.venv-eo/bin/python -m pip install --group eo
eo_site=$(.venv-eo/bin/python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
printf '%s\n' "$PWD/typings" > "$eo_site/robocell-typings.pth"
```

Install the Python runtime dependencies listed in the
[Dockerfile](docker/Dockerfile) in the host environment. With ROS still
sourced, run the style and type checks from the repository root:

```console
.venv-eo/bin/python -m pytest --eo -o python_files= -q --tb=short
```

## Run the simulation

The simulator accepts `/cmd_vel` over ROS 2 and publishes measured
`/joint_states` and `/imu`. It zeros the wheel commands after 250 ms without
a fresh command.

From the repository root on the host, start the simulator with:

```console
docker compose up
```

Compose builds the image if needed, builds the ROS workspace and starts cube
mode with RGB-D cloud mapping and Home. Run the command from a graphical
session with `DISPLAY` set. Compose uses `$HOME/.Xauthority` by default.
Set `XAUTHORITY` if your session stores the X11 cookie elsewhere.
Press Ctrl+C to stop the simulator.

The entrypoint detects GPU render-device groups and grants them to the
`ubuntu` process before starting ROS. MuJoCo renders camera images through
EGL while its interactive viewer keeps using GLFW.

To start the same simulator with SLAM and the map in RViz, run:

```console
ROBOCELL_MODE=mapping ROBOCELL_SCAN_SOURCE=lidar docker compose up
```

Select lidar explicitly for lidar mapping. To map with the D415 instead,
select depth when starting Compose:

```console
ROBOCELL_MODE=mapping ROBOCELL_SCAN_SOURCE=depth docker compose up --build
ROBOCELL_MODE=cube ROBOCELL_SCAN_SOURCE=depth docker compose up --build
```

The mapping launch registers the 720p depth image into the 1080p RGB camera and
synchronizes both into 960 by 540 RGB-D frames. RTAB-Map combines image depth
and the planar scan within 3 m into a 2D occupancy grid. It treats points up
to 2 cm above the floor as ground, projects obstacles up to 40 cm, and traces
free space along sensor rays. The D415 profile has a 0.45 m minimum depth.
For an A/B localization experiment, `ROBOCELL_LANDMARKS=true` adds four optional
wall-side fixtures with distinct colors and depth geometry. The default scene
remains unchanged.

The depth converter projects a band around the optical axis into
`/scan/depth`. The adapter supplies `/scan/slam` in mapping mode and
`/scan/navigation` in follow and cube modes for RTAB-Map registration and both
Nav2 obstacle layers.
The lidar driver and emulator are disabled in depth mode. The EKF uses
wheel odometry and gyro yaw rate for `odom -> base_footprint`, and RTAB-Map
owns `map -> odom`. Visual odometry is available for diagnostics.

The simulator includes a workshop map for depth localization. Compose
copies the reference database for each session so RTAB-Map can update
the working copy.

```console
ROBOCELL_MODE=cube ROBOCELL_SCAN_SOURCE=depth ROBOCELL_LOCALIZE=true docker compose up
```

This command uses the saved graph and starts at the simulator's map origin.
Existing planar maps use ICP to refine neighboring odometry links while mapping.
In localization mode it checks one nearby candidate path at a time using
merged local scans.

After contact, back away and turn toward mapped features. This is local
relocalization near the expected pose. A straight reverse can leave the
camera looking at the same feature-poor view.

To build a custom map, start depth mapping. Each new session creates its own
database under `log` and prints its path. Stop the session with Ctrl+C to save
it. Set `ROBOCELL_RTABMAP_DATABASE=/ws/log/<database>.db` to continue that map
or use it for localization. RTAB-Map keeps the occupancy data stored in
existing databases, so omit the variable when rebuilding a map with new depth
projection settings.

New depth maps use RGB-D visual matching followed by 3D cloud registration.
RTAB-Map corrects `map -> odom` when it recognizes mapped features and keeps
adding nodes with `Mem/IncrementalMemory=true`. Wheel odometry can still drift
during a collision; the correction restores the robot's pose in the map.
Back away and show the camera previously mapped features after contact.
No impact signal or localization-mode switch is needed for this correction.

The default `docker compose up` selects cloud registration for a fresh database. To continue
one of these maps, set both `ROBOCELL_RTABMAP_DATABASE=/ws/log/<database>.db`
and `ROBOCELL_DEPTH_CLOUD=true`. Existing databases otherwise retain planar
registration for compatibility with the bundled map. For a direct ROS launch,
select `slam:=true depth_cloud:=true recover:=false localize:=false` with
`follow.launch.xml`.

Experimental recovery during depth mapping can be enabled with
`ROBOCELL_RECOVER=true`. If wheel odometry reports travel while depth
ranges barely change, RTAB-Map temporarily switches to localization and loads
the whole graph so a wrong odometry estimate cannot exclude earlier views. It
resumes mapping after two accepted matches with consistent corrections.
For a known impact, call the recovery service after contact. In a direct
launch on a fresh map, `recover:=true detect_slip:=false depth_cloud:=true`
selects explicit triggering and cloud registration.
Back away from the obstacle and turn toward previously mapped views so
RTAB-Map can confirm the correction from independent references.

```bash
ros2 service call /localization/recover std_srvs/srv/Empty '{}'
```

Fresh mapping and recovery sessions register a 3D depth cloud. When reusing a database,
select the geometry used to build it with `depth_cloud:=false` for planar
scans or `depth_cloud:=true` for clouds.
Home pauses while recovery is active and replans once localization is confirmed.
If `map -> odom` is stale for more than three seconds, the panel cancels Home,
disables the button and reports `SLAM unavailable` until a fresh transform arrives.
If recovery exceeds 25 seconds, the panel reports the failure and ends the return.
The `collision_home` scenario verifies map growth, pose recovery and a Home
return after a pallet collision.

Inside a development container, you can still build and launch manually to
use custom ROS arguments:

```console
cd /ws
python -m colcon build --symlink-install --packages-up-to robocell_sim
source install/setup.bash
ros2 launch robocell_sim workshop.launch.xml
```

The normal launch starts the MuJoCo viewer, RViz, the graphical control
panel, the emulated drives and the motor, IMU and lidar drivers, wheel
odometry and EKF. Request extra windows independently or together:

```console
ros2 launch robocell_sim workshop.launch.xml route:=true survey:=true
ros2 launch robocell_sim workshop.launch.xml route:=true camera:=true radar:=true survey:=true
```

Disabled windows create no processes or queues and receive no data. The
ROS camera image, lidar scan and other topics still work without the extra
windows. Use `ros2 launch robocell_sim workshop.launch.xml --show-args`
to list the launch settings. `headless:=true rviz:=false teleop:=false`
disables all three default windows; `duration:=30` bounds the simulator to
30 wall seconds.
A headless host without an X display can select `MUJOCO_GL=egl`.

Run colcon through `python -m` so it uses the virtual environment that holds
MuJoCo; the plain `colcon` command runs the system Python, which does not.
With `--symlink-install`, edits to Python code and models take effect on
restart. Rebuild after changing the C++ scan adapter or package metadata.

Run the simulator tests in the development container:

```console
python -m colcon test --packages-up-to robocell_sim
python -m colcon test-result --verbose
python -m pytest
```

The robot drives in a closed 6 by 6 m workshop centered at the origin, with
four cabinets, three columns, a charging dock on the west wall and a low
pallet that stays under the lidar scan plane. It starts beside the dock,
facing north.

The control panel drives with held arrow keys: Up/Down move forward/backward,
Left/Right turn, and combinations move and turn together. Release a direction
to stop it. Escape, Space, `k` or the STOP button stop all movement. Leaving
or closing the panel sends zero immediately. After losing focus, release
movement keys and press them again to resume; old held input cannot restart
motion. The panel sends held intent at 20 Hz without relying on keyboard
character repeat, while ROS callbacks run independently in the background and
the driver retains its 250 ms stale-input stop.

The panel displays linear and angular speed settings. With an English layout,
`w`/`x` or the +/- buttons adjust linear speed by 0.01 m/s; `e`/`c` adjust
angular speed by 0.1 rad/s. Each real press changes a setting once, within
0.01–0.26 m/s and 0.1–1.8 rad/s. The panel starts at 0.26 m/s and
1.8 rad/s. To start with lower values:

```console
ros2 launch robocell_sim workshop.launch.xml speed:=0.06 turn:=0.3
```

Use `teleop:=false` to skip the panel when controlling `/cmd_vel` from another
source. Terminal control remains available manually in a second terminal:

```console
source /ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.06 -p turn:=0.3
```

Terminal teleop relies on system character repeat and cannot report releases
or focus loss. The workshop launch no longer starts a terminal window.

The MuJoCo window does not send movement commands. It retains two display
and simulation shortcuts:

| Key            | Action                              |
| -------------- | ----------------------------------- |
| Space          | pause or resume the simulation      |
| 9              | show or hide the lidar lines        |

Every half second of simulated time the console logs both wheel encoders
in ticks, at 4096 ticks per wheel revolution, as the Dynamixel XM430 counts them.

With `--route`, a window draws the route of the robot as it drives: the
dashed line is where the wheel encoders and the gyroscope put it, the solid
line is where MuJoCo actually has it, and the title tells how far apart they
are in millimeters. The distance comes from the encoders and the turn from
the gyroscope, whose yaw rate adds up on every physics step.

Every tenth of a second of simulated time the robot also compares how fast
the encoders and the gyroscope say it turns. When the two rates differ by
more than 0.3 rad/s, the wheels slip: the console logs a warning, the route
window marks the spot on the dashed line with a red cross, and the console
logs again once the wheels grip.

With `--camera`, a window shows what the robot camera sees, 1920 by 1080 pixels
thirty times a second. MuJoCo renders it in a process of its own from the joint
positions the simulation sends, so a slow window drops frames instead of
slowing the robot down. At start the console logs the camera matrix of this
ideal pinhole camera, computed from its vertical field of view, with no
lens distortion.

With `--radar`, a window draws the lidar scan five times a second on a polar
chart, with ahead at the top. The lidar casts 360 level rays from the scanner, one
per degree counterclockwise from ahead as in ROS, and keeps ranges between
0.12 and 3.5 m; the low pallet stays under its scan plane, so only the camera
sees it.

The MuJoCo viewer marks every lidar echo with a yellow dot, repainted with
each scan, and the 9 key adds red lines from the scanner to the dots.

The robot refuses to drive into what the lidar sees. While any echo lies in a
corridor 0.3 m ahead of the scanner and 0.2 m to each side, the forward speed
drops to zero, and an echo in the same corridor behind blocks reversing.
Turning in place stays free, so you can steer away. The low pallet stays
under the scan plane, so the robot can still bump into it.

With `--survey`, a window piles the lidar scans up into two maps of the
workshop, once a second: on the left by the true pose from MuJoCo, on the
right by the pose the
odometry reckons. While the odometry holds, both show the same plan; when the
robot bumps into the pallet and the wheels spin in place, the right map smears
the walls along the way the encoders think the robot went.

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

The simulator publishes ROS 2 topics from `sim` on simulated time:
`/clock` at 100 Hz, the camera at 29.4 Hz and truth and wheel joints at
50 Hz. The separate `lidar` node publishes full UART scans at about 5.5 Hz. The `/clock` topic carries the simulated time as
`rosgraph_msgs/Clock`, so nodes with `use_sim_time` follow the simulation and
stop while it pauses.
The `/ground_truth/odom` topic carries where MuJoCo truly has `base_link` as
`nav_msgs/Odometry`: the pose in the `world` frame and the twist in the frame
of the robot, stamped with the simulated time.

```console
ros2 topic echo --once /clock
ros2 topic echo --once /ground_truth/odom
```

The simulator publishes `/joint_states` with wheel positions in radians
and measured angular velocities in rad/s, stamped at acquisition. Teleop
sends `/cmd_vel`, which the simulator converts to bounded wheel targets.

The odometry is a node of its own named `odometry`, which the launch file
starts next to the simulator. It knows the robot only through ROS: it turns
the wheel angles of `/joint_states` back into encoder ticks and both moves and
turns by the wheels alone, leaving the gyro of `/imu` to the EKF, so the filter
counts each sensor once. For every
`/joint_states` it publishes what the wheels reckon, as `nav_msgs/Odometry` on
`/wheel/odometry` with the forward speed and the yaw rate over the last two
readings and their variances, stamped with the time of the wheel angles.
The wheel node publishes no TF; the EKF owns `odom → base_footprint`.
The footprint lies on the floor under `base_link` and keeps only its
heading, so `robot_state_publisher` alone lifts `base_link` 0.01 m above it, as
the URDF says. The odometry starts at zero, so `odom` lies where the robot
starts, and from there it drifts from the true pose as the wheels slip.

```console
ros2 topic echo --once /joint_states
ros2 topic echo --once /wheel/odometry
ros2 run tf2_ros tf2_echo odom base_scan
```

Its parameters are `resolution` (4096 ticks per wheel turn), `wheel_radius`
(0.033 m), `wheel_separation` (0.288 m), `left_joint` and `right_joint`
(`wheel_left_joint` and `wheel_right_joint`), `odom_frame` (`odom`),
`base_frame` (`base_footprint`), and `linear_variance` (7.1e-6 (m/s)²) and
`angular_variance` (7.9e-5 (rad/s)²), the spread it reports for the forward speed
and the yaw rate. These are measured on collision-free simulated routes;
see the [covariance calibration](docs/accuracy/README.md#4-wheel-covariances-and-ekf).
They do not compensate for gyro bias or contact-induced wheel slip.

The `ekf_filter_node` from `robot_localization` fuses the forward speed and
yaw rate of `/wheel/odometry` with the corrected gyro yaw rate of
`/imu/calibrated`. It runs at
50 Hz on simulated time in planar mode, publishes `nav_msgs/Odometry` on
`/odometry/filtered`, and publishes `odom → base_footprint` on `/tf`. Its
configuration lives in `src/robocell_sim/config/ekf.yaml`. It uses neither
the pose derived from the same wheels nor the IMU acceleration or orientation.
The IMU reports no orientation, and its acceleration still includes gravity.
The filter weights both yaw rates by their reported variances; it does not
estimate the gyro bias or correct drift against an external position source.
The separate `gyro.py` node estimates the constant offset before fusion.
The v0 route and map windows keep their original encoder and clean-gyro estimate.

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
of sliding or being carried. See the [gyro verification](docs/gyro/README.md)
for parameters, a repeatable comparison and measured heading errors.

```console
ros2 topic echo --once /odometry/filtered
ros2 run tf2_ros tf2_echo odom base_footprint
```

The `lidar` driver reads the emulated RPLIDAR A1 standard-SCAN stream over
UART and alone publishes `/scan` as `sensor_msgs/LaserScan` in `base_scan`.
The A1 profile ranges 0.15–12 m at 5.5 rotations/s, normally 381 or 382
points/rotation. The driver discards the initial partial rotation, bins
each full turn onto a uniform grid, and reports `inf` for invalid returns.
Samples keep their acquisition order: clockwise rotation becomes a negative
ROS angular increment, with positive time between samples. The first-ray
stamp is estimated from ROS reception time and the queried sample period;
it is not a timestamp transmitted by the A1. The MuJoCo scan and map windows
retain their separate 360-ray, 5 Hz, 0.12–3.5 m display path.

```console
ros2 topic echo --once /scan
```

The simulated RealSense D415 renders color at 1920 × 1080 and depth at
1280 × 720. Both image topics share the simulated timestamp. RGB-D rendering and
publication run in a camera thread, so they do not stall physics. Its one-entry
queue replaces a stale scene snapshot with the newest one under overload and
reports delivered pairs, dropped frames and maximum queue delay on shutdown.
The 30 Hz schedule rounds to 17 physics steps, yielding 29.4 frames per
simulated second.

| Image topic | Encoding | Optical frame | Camera info |
| --- | --- | --- | --- |
| `/camera/image_raw` | `rgb8` | `camera_rgb_optical_frame` | `/camera/camera_info` |
| `/camera/depth/image_raw` | `16UC1` in millimeters | `camera_depth_optical_frame` | `/camera/depth/camera_info` |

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

## Watch the robot in RViz

One launch file starts the simulator, `robot_state_publisher` with the URDF from
`models/waffle_pi`, the IMU and lidar drivers, the wheel odometry, the EKF, a static transform that places
`odom` in the MuJoCo `world` where the robot starts, and RViz with a saved
view, all on simulated time:

```console
ros2 launch robocell_sim workshop.launch.xml
```

The launch opens the MuJoCo viewer, RViz and the control panel by
default. Enable extra plots with the matching launch arguments, all `false`
unless requested:

```console
ros2 launch robocell_sim workshop.launch.xml route:=true survey:=true
```

RViz shows the Waffle Pi in the `world` frame with its TF axes, and its wheels
turn along with the wheels in MuJoCo. A red arrow marks the true pose from
`/ground_truth/odom`, green squares mark the lidar echoes from `/scan`, one
panel shows the picture from `/camera/image_raw`, the Depth panel shows
`/camera/depth/image_raw`, and the overlay draws the lidar,
the frames and the robot over that picture at half opacity, so the echoes land
on the walls the camera sees. Steer it from the control panel on `/cmd_vel`.

The launch file sets the errors of the IMU board and the variances the driver
reports from one place. Its arguments `gyro_bias` (0.0075 rad/s), `gyro_noise`
(0.001 rad/s), `accelerometer_noise` (0.02 m/s²) and `seed` (-1) go to the
simulator, and `gyro_variance` and `accelerometer_variance` go to the driver,
defaulting to the squares of the matching noises. So by default `/imu` reports
exactly the noise the board adds, and one argument changes both:

```console
ros2 launch robocell_sim workshop.launch.xml gyro_noise:=0.005
```

Now the gyro bytes jitter by about five units, and `/imu` reports a gyro
variance of 2.5e-5. Setting a variance by hand breaks that match on purpose,
to study an estimator that trusts the sensor more than it deserves:

```console
ros2 launch robocell_sim workshop.launch.xml gyro_noise:=0.005 gyro_variance:=1e-8
```

Write every value with a decimal point, such as `gyro_bias:=0.0` rather than
`gyro_bias:=0`, since ROS 2 reads a bare `0` as an integer and refuses it for
a parameter declared as a float.

## ROS 2 reference

### Topics

Rates count in simulated time. QoS is what `ros2 topic info -v` reports for
the publisher, or for the subscription on `/cmd_vel`.

| Topic                 | Type                     | Rate          | QoS                              | Why this QoS                                                                                                   |
| --------------------- | ------------------------ | ------------- | -------------------------------- | -------------------------------------------------------------------------------------------------------------- |
| `/clock`              | `rosgraph_msgs/Clock`    | 100 Hz        | reliable, keep last 10           | Timers of every `use_sim_time` node step on it; the message is tiny, so delivery costs nothing.                |
| `/ground_truth/odom`  | `nav_msgs/Odometry`      | 50 Hz         | reliable, keep last 10           | It is the reference that estimates are judged against, so a gap would skew the error.                         |
| `/tf`                 | `tf2_msgs/TFMessage`     | 50 Hz, ≤ 20 Hz | reliable, keep last 10 and 100   | TF buffers interpolate between transforms, and a missing one breaks lookups; the footprint comes from the EKF at 50 Hz, the wheels from `robot_state_publisher` at its own 20 Hz cap. |
| `/wheel/odometry`     | `nav_msgs/Odometry`      | 50 Hz         | reliable, keep last 10           | Each pose builds on the one before, and estimators that fuse it expect every one; it is small.                |
| `/imu/calibrated` | `sensor_msgs/Imu` | up to 100 Hz after calibration | best effort, keep last 5 | Raw acquisition stamps and acceleration, with the stationary gyro offset removed. |
| `/gyro/state` | `std_msgs/String` | on change | reliable, transient local | Reports `calibrating` or `ready`, including to late subscribers. |
| `/odometry/filtered` | `nav_msgs/Odometry` | 50 Hz | reliable, keep last 10 | The EKF pose and velocity after fusing wheel and gyro measurements. |
| `/tf_static`          | `tf2_msgs/TFMessage`     | once          | reliable, transient local        | Fixed frames go out once, so a node that starts late must still get them.                                     |
| `/robot_description`  | `std_msgs/String`        | once          | reliable, transient local        | RViz may start after `robot_state_publisher` and still needs the URDF.                                        |
| `/joint_states`       | `sensor_msgs/JointState` | 50 Hz         | reliable, keep last 10           | A small message; reliable publishing also serves `robot_state_publisher`, which subscribes best effort.        |
| `/scan`               | `sensor_msgs/LaserScan`  | 5.5 Hz          | reliable, keep last 10           | A full turn at 5.5 Hz is small, and reliable publishing serves both RViz and best effort readers like Nav2.   |
| `/camera/image_raw`   | `sensor_msgs/Image`      | 29.4 Hz       | best effort, keep last 5         | A frame is 6.2 MB and only the newest one matters, so a lost frame is skipped rather than resent late.         |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | 29.4 Hz       | reliable, keep last 10           | Readers pair it with each picture; it is small, and reliable serves readers of either kind.                    |
| `/cmd_vel`            | `geometry_msgs/Twist`    | as sent       | reliable, keep last 10           | A lost command would leave the robot on its last speed, so every one must arrive.                              |
| `/imu`                | `sensor_msgs/Imu`        | 100 Hz        | best effort, keep last 5         | Readings come every 10 ms, so a late resend is worth less than the next fresh reading.                         |

### Frames

![TF tree of the simulator](docs/tf_tree.svg)

The tree above comes from `ros2 run tf2_tools view_frames` against the launch
file; the same tree is in [docs/tf_tree.pdf](docs/tf_tree.pdf).

| Frame                      | Meaning                                                                                                                       |
| -------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| `world`                    | The MuJoCo world, fixed forever; the true pose lives here, so truth and every estimate can be compared in it.                  |
| `odom`                     | Where odometry counts from; it moves smoothly and never jumps, but drifts from `world`. A static transform pins it to `world` where the robot starts. |
| `base_footprint`           | The robot on the floor: its position and heading, with no height, roll or pitch.                                             |
| `base_link`                | The body of the robot, 0.01 m above the footprint, centered between the wheels.                                              |
| `wheel_left_link`, `wheel_right_link` | The wheels, turned by the angles in `/joint_states`.                                                              |
| `caster_back_left_link`, `caster_back_right_link` | The rear casters, fixed to the body.                                                                  |
| `base_scan`                | The lidar; positive ROS angles are counterclockwise from x, while the scan array follows clockwise acquisition.                                                          |
| `imu_link`                 | The IMU on the control board, where the IMU driver publishes `/imu`.                                                         |
| `camera_link`, `camera_rgb_frame` | The camera body and its lens, x forward as on the robot.                                                              |
| `camera_rgb_optical_frame` | The lens in optical axes, z forward, x right and y down, where pictures and their calibration live.                          |

### Temporary bridges

Some topics come straight out of MuJoCo where the real robot will have a driver
or an estimator. Each bridge stays until its successor lands:

| Bridge today                                    | Replaced by                               |
| ----------------------------------------------- | ----------------------------------------- |
| the camera straight from `Rendered`             | stays, as a simplification of the project |

`/clock` and `/ground_truth/odom` are no bridges: they exist only in the
simulation and simply go away on the real robot.

## Hardware protocols

The emulated boards and their drivers talk over the wire protocols described
in [docs/protocols](docs/protocols):

| Board | Bus                     | Document                                       |
| ----- | ----------------------- | ---------------------------------------------- |
| RPLIDAR A1 | UART, 115200 baud | [docs/protocols/rplidar-a1.md](docs/protocols/rplidar-a1.md) |

## Emulated RPLIDAR A1

The simulator also exposes a standard-SCAN RPLIDAR A1M8 device through a
raw virtual UART. Its startup log names the allocated `/dev/pts/N` port.
A client can query information and health, start SCAN or FORCE_SCAN, read
five-byte angle/distance packets, and stop or reset the device. The
[protocol document](docs/protocols/rplidar-a1.md) includes a bounded Python
client and the exact emulated profile.

The emulator samples the live MuJoCo scene sequentially at a 476-microsecond
standard period, with a continuously powered 5.5 Hz motor and a 0.15–12 m
range. Samples share the current world state within a physics step. New
acquisitions pause with the simulation; commands and queued serial output
continue to be serviced. UART delivery is paced to 115200-baud 8N1 in wall
time, with a bounded backlog and explicit failure if a host cannot keep up.

The separate `lidar.py` driver consumes this serial path and is the sole
ROS `/scan` publisher. The display retains its direct raycasts.
Express scan modes and USB adapter motor-control lines are
outside the standard-SCAN emulator.


The workshop launch passes the same `lidar_port` to simulator and driver.
Its default is `$HOME/.ros/robocell-lidar`, an exclusive symlink created by
the simulator and removed on normal shutdown. Override the launch argument
for concurrent instances; the simulator refuses to overwrite an existing
endpoint. After an unclean crash, remove only a stale link belonging to the
stopped simulator before restarting.

```console
ros2 launch robocell_sim workshop.launch.xml
ros2 topic echo --once /scan
```

For separate processes, start the simulator and then the driver with the
same explicit endpoint (the default is shared automatically):

```console
ros2 run robocell_sim main.py
ros2 run robocell_sim lidar.py --ros-args -p use_sim_time:=true
```

Driver parameters are `port`, `frame_id` (`base_scan`), `range_min` (0.15 m),
`range_max` (12.0 m) and `connection_timeout` (10.0 s). Startup sends STOP,
drains stale bytes, checks health, queries sample timing and sends SCAN.
Protocol errors, a disconnected terminal or missing data while ROS time
advances restart the session with bounded transactions and reconnect waits.
Pausing simulated time keeps the connection and gives it a fresh grace
period on resume. Backwards time restarts acquisition. Shutdown sends STOP.

## Follow an RViz target

```console
ROBOCELL_MODE=follow ROBOCELL_SCAN_SOURCE=depth docker compose up --no-build
```

This experimental mode starts Nav2 with MPPI and rolling costmaps in `odom`,
without SLAM or a static map. RViz shows both costmaps, the footprint, paths,
RGB and depth images, and a live 3D depth cloud colored by height. The cloud
is projected from a depth preview reduced by four along each axis, without
accumulating a map. The preview keeps the camera calibration through binning;
navigation still uses the original depth image. RViz keeps its view anchored
to `odom` so object motion is visible against a stationary grid.
Drive with the Robocell panel to observe the free area. Choose **Nav2 Goal**
to start following, then use **2D Goal Pose** to move the active target.
Both tools set a position and heading by clicking and dragging on the map.
Choose points in known free space. Nav2 uses `/scan/navigation` from the depth camera for obstacle avoidance
during autonomous motion. The operator handles obstacles during manual control.
The follow tree replans once a second. For observed objects, the approach
node chooses a goal 1 m before the target, then Nav2 plans to that point.
Set `following_distance:=0.8` to choose a different separation. RViz goals
on `/goal_update` directly select the approach point. A failed plan halts
the controller and waits before retrying, with a limit of 120 retries and
a one-second pause between attempts; planning and scheduling add time.
The operator can cancel at any point.

Manual commands have priority while the panel is sending them. Releasing
the keys sends zero before the mux hands control back to Nav2 after 250 ms
of simulation time.
Use **Cancel** in the RViz **Navigation 2** panel to end autonomous motion,
including before switching back to manual-only driving. The panel's STOP
button clears manual input. The motor driver checks command
freshness for both sources.

### Build a map while following ArUco

Enable online SLAM with the D415 depth profile:

```console
ros2 launch robocell_sim follow.launch.xml slam:=true scan_source:=depth
```

RTAB-Map publishes `/map` and the `map → odom` transform. Add a Map
display for `/map` in RViz and set the fixed frame to `map` to view the map
as it grows. The planner and MPPI controller keep using rolling costmaps
in `odom` and the same ArUco approach goal as without SLAM. A second RViz
window opens with `mapping.rviz` and the global `/map` in its own `map` frame.
RTAB-Map combines filtered odometry with RGB-D and planar-scan registration.
The RPLIDAR driver and its `/scan` stream remain disabled in this mode.
When the observed cube lies in unknown space, the approach node chooses the
nearest connected frontier and updates that intermediate goal as the map
grows. Ordinary stand-off following resumes when the target becomes known.

With SLAM enabled, **Home** ends target following and returns to the initial
map pose. Home plans on the accumulated SLAM map and uses measured robot
coverage to fill gaps left by the forward-facing sensor along the driven path.
The local costmap still checks obstacles along the route. Use **Cancel home**,
**STOP**, or a stop shortcut to interrupt the return. Once Nav2 confirms the
cancellation, you can drive manually or press **Follow cube** again.

### Drive through the U-shaped corridor

The corridor extends the workshop northward. Leave through the west opening,
turn right at the far end, then turn right again to return through the east
opening. The inner wall can hide the cube from the robot's camera after a turn.
With Follow active, the robot can use the cube's observed trail to round the bend
and search for the marker when it disappears. See the [autonomous corridor
checks](docs/following/README.md#follow-through-the-u-shaped-workshop-corridor).

```bash
docker compose build dev
docker compose run --rm dev bash /ws/docker/workshop.sh corridor:=true
```

With a built ROS workspace, pass `corridor:=true` to `follow.launch.xml`
or `workshop.launch.xml`. For example:

```bash
ros2 launch robocell_sim follow.launch.xml corridor:=true slam:=true fake_target:=true
```

### Follow a simulated cube

```sh
ROBOCELL_MODE=cube ROBOCELL_SCAN_SOURCE=depth docker compose up --no-build
```

Cube mode publishes native 1920 × 1080 color and 1280 × 720 depth. With the
viewer open and depth SLAM enabled, the camera produces a synchronized pair
every 68 ms of simulated time (14.7 Hz). RTAB-Map downsamples the registered pair
to 960 × 540 for its own processing. The simulator skips
shadows and reflections for this profile and synchronizes the MuJoCo overview
at up to 30 Hz. The physics step is 2 ms.

The orange cube starts to the right of the robot's spawn in the MuJoCo
workshop and carries ArUco marker 0 from `DICT_4X4_50` on every vertical
face. In the control panel, choose **Robot** or **Cube** to route the
arrow keys. Switching stops the previous selection. Release and press the
keys again to move the new selection. The initial cube is outside the
forward camera view. **Follow cube** can start while the path is unknown;
the robot waits instead of ending the action after the first failed plan.
Use manual control to show the camera the target and intended route, then
release the keys. Unknown space remains blocked. Navigation resumes when
a path to the approach point becomes available. **Cancel follow** ends autonomous motion. **STOP**
only clears the selected manual controls.

The ArUco node reads registered RGB-D frames and publishes camera-derived
positions in `odom` on `/target/pose`. It selects only `marker_id` (0 by
default), samples median valid depth inside the marker, rejects frames older
than 0.5 seconds and waits for TF at the image timestamp while an observation is fresh. The simulator's ground
truth remains available only for diagnostics on `/target/ground_truth` and
does not feed the detector. The approach node publishes the derived navigation
goal on `/goal_update`. The RViz cube marker uses the physical position relative
to the robot, so RViz applies the same localization transform to both.
While following the cube, MPPI uses each fresh observation to favor
trajectories that keep the marker near the center of the RGB camera. It
favors slowing down and turning toward the target when the angle exceeds
20 degrees. Nav2 checks the robot's full footprint against obstacles during
these turns.
At stand-off, Follow keeps replanning and sends a new controller goal when the
path endpoint falls outside the position or heading tolerance.
The panel starts Nav2 with the current approach goal and reports whether the
target is detected, lost, stale, missing valid depth or waiting for TF. Target
loss cancels the active Nav2 goal and discards its position. If **Cancel
follow** was not pressed, a fresh observation submits a new goal; manual
cancellation prevents automatic restarts. The ArUco node logs every state
transition and publishes the current state on `/target/status`.

RViz includes an **ArUco target** image panel with the selected marker outline
and ID on `/camera/aruco/image_raw`. A cyan sphere on `/target/marker` shows the
camera-derived position beside the orange ground-truth cube, without an extra
RViz plugin. The cube is a kinematic target and can pass through objects, so
keep it in reachable space. RViz clicks are available in the regular `follow`
mode.

### Validate dynamic following

The [dynamic ArUco validation](docs/following/README.md) runs four bounded
headless scenarios and saves measured distance, obstacle reaction, stopping,
recovery, contacts and visible reports. It uses the production RGB-D and
Nav2/MPPI chain without SLAM.
