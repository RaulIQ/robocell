# Workshop mapping

The workshop uses the D415 depth camera for range measurements.
RTAB-Map combines RGB-D frames with a planar scan derived from the same
camera. Wheel encoders and the calibrated IMU provide odometry. Mapping
and route control run independently of ground truth.

## Interactive mapping

From the repository root, start RGB-D mapping with Docker Compose.

```console
ROBOCELL_MODE=mapping docker compose up
```

In a ROS 2 development environment, launch mapping directly.

```console
source /opt/ros/jazzy/setup.bash
python -m colcon build --symlink-install --packages-up-to robocell_sim
source install/setup.bash
ros2 launch robocell_sim mapping.launch.xml
```

Drive with the control panel. RViz uses `map` as its fixed frame and receives
the occupancy map on `/map`. Mapping starts the simulator, drivers, EKF and
robot description on simulated time. Both commands start RTAB-Map.
Each transform has one owner.

| Transform | Owner |
| --- | --- |
| `map -> odom` | RTAB-Map with D415 |
| `odom -> base_footprint` | EKF |
| `base_footprint -> base_link` and camera frames | robot_state_publisher |

The workshop's static `world -> odom` publisher is disabled. MuJoCo `world`
and `/ground_truth/odom` remain diagnostic references; they are not parents
of the mapping TF tree.

After stopping the robot, save the current occupancy map in another terminal:

```console
source /ws/install/setup.bash
ros2 run nav2_map_server map_saver_cli -f /tmp/workshop \
  --fmt pgm --mode trinary --free 0.196 --occ 0.65 \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=8.0
```

This creates `/tmp/workshop.pgm` and `/tmp/workshop.yaml`. The YAML contains
the image path, resolution, map origin and occupancy thresholds. Keep both
files together. RTAB-Map uses a separate database for localization.

## Map and localize with RGB-D

The depth pipeline registers the 720p depth image to the 1080p color camera
and synchronizes 960 × 540 RGB-D frames. A band around the optical axis
produces `/scan/depth`. The scan adapter publishes `/scan/slam` in mapping
mode and `/scan/navigation` in follow and cube modes. RTAB-Map combines
image depth and planar scans within 3 m, treats points up to 2 cm above
the floor as ground and projects obstacles up to 40 cm. The D415 minimum
depth is 0.45 m.

The scan adapter waits for the transform into `odom` at the depth frame’s
capture time. It keeps up to 32 scans. The default 1.5 s TF timeout starts
when the scan arrives and runs on the ROS clock, so pausing the workshop
also pauses this deadline. A missing transform cannot block a newer scan
with a known pose. Once a scan is published, older and duplicate stamps
are discarded. Rewinding the clock starts a new sequence.

Depth SLAM runs RGB-D synchronization, visual odometry and mapping in one ROS 2 component container. The [transport benchmark](transport.md) records CPU use and frame-to-odometry latency. The [camera transfer trials](transfer/README.md) include image preparation in MuJoCo and compare Python, shared memory and a composed C++ publisher. The [expanded pipeline](../following/composition.md) shares registered depth with C++ ArUco.

Each fresh depth-mapping session in Compose prints its RTAB-Map database path under
`log/`. Stop with Ctrl+C to save it. Set
`ROBOCELL_RTABMAP_DATABASE=/ws/log/<database>.db` to continue or localize
against that map. Fresh databases use cloud registration. Set
`ROBOCELL_DEPTH_CLOUD=true` when reusing a database built with cloud
registration. For a direct ROS launch, choose
`depth_cloud:=true` for clouds or `depth_cloud:=false` for planar scans.
Start a fresh database to rebuild the stored occupancy grid with new
projection settings.

To try localization using the bundled workshop database, run the command below.
Compose uses a working copy and starts the robot at the map origin.

```console
ROBOCELL_MODE=cube ROBOCELL_LOCALIZE=true docker compose up
```

After contact, back away and turn toward previously mapped features.
Fresh cloud maps can correct wheel drift through RGB-D matching and cloud
registration while mapping continues. For an A/B experiment,
`ROBOCELL_LANDMARKS=true` adds four fixtures with distinct color and geometry.

Set `ROBOCELL_RECOVER=true` to try the experimental depth recovery profile.
To test an explicit trigger with a direct launch, set `recover:=true`,
`detect_slip:=false` and `depth_cloud:=true`, then call the recovery service
after contact.

```console
ros2 service call /localization/recover std_srvs/srv/Empty '{}'
```

Home pauses during recovery and replans once localization is confirmed.
Home cancels if `map → odom` stays stale for more than three seconds.
The recovery profile has a 25-second timeout.
See the [collision recovery experiments](../following/README.md#collision-recovery-and-home).

## Load the supplied map

The package installs a map recorded from the route below at
`share/robocell_sim/maps/workshop.yaml`. To inspect it without SLAM, stop the
mapping launch, then start `map_server`:

```console
source /ws/install/setup.bash
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:="$(ros2 pkg prefix --share robocell_sim)/maps/workshop.yaml"
```

Configure and activate it from another terminal:

```console
source /ws/install/setup.bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 service call /map_server/map nav_msgs/srv/GetMap '{}'
```

This loads and publishes a map; it does not localize the robot. AMCL and
navigation remain separate tasks. The recorded verification loads the saved
map on `/verification/map` while SLAM continues to own `/map`, checks every
cell against the saved image and checks the saved origin and resolution.

## Reproduce the mapping route

Use a fresh output directory:

```console
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python docs/mapping/record.py log/mapping-136/verification --domain 91
python docs/mapping/analyze.py log/mapping-136/verification
```

The analyzer measures scan age on `/scan/slam` and compares
occupancy with the workshop geometry between 2 and 40 cm above the floor,
including the low pallet.
RTAB-Map registers RGB-D frames with the planar scan and builds occupancy
from both sources with ground and obstacle height filters. The EKF uses
wheel odometry and gyro yaw rate. Validation compares the filtered pose
and occupancy grid with the simulator. The recorder saves visual odometry
for diagnostics.

The script starts the headless mapping stack with RViz and keyboard control
disabled and seed 422. It waits for wheel feedback, gyro calibration, scans,
odometry and a map.
All startup, service, motion, pause/resume and shutdown waits are bounded.

[route.json](route.json) describes the fixed route in `odom`. A proportional
command follows each specified waypoint using `/odometry/filtered`, then
turns to the final heading. This is a diagnostic route, with no obstacle
planner or ground-truth feedback. The
route starts beside the dock, moves east around the low pallet, passes north
along the west side of the central column, crosses east, turns south, and
returns west to rejoin its earlier path before going back to the dock. It
covers about 12 m in this scene. The script then pauses and resumes the
simulation, saves the occupancy map and loads
the occupancy map through the installed Nav2 map server.

The RGB-D recording contains `/scan/depth`, `/scan/slam`, `/clock`, `/map`, `/tf`,
`/tf_static`, wheel odometry, filtered odometry, visual odometry, ground truth,
commands, readiness states and the reloaded map. It
retains launch logs, exact route/configuration, checks and a bag digest.

## Evaluation

The map/world alignment is fixed before the route from the initial workshop
pose, without fitting estimated trajectories to truth:

```text
world_x   = -2.1 - map_y
world_y   = -2.5 + map_x
world_yaw = map_yaw + pi/2
```

The analyzer interpolates ground-truth positions and unwrapped headings at
the timestamps of the filtered and visual odometry estimates. It measures
the distance from occupied cell centers to static workshop geometry between
2 and 40 cm above the floor, including the low pallet. This metric covers
observed obstacles only. It does not measure unexplored space.

The archived [results](results.json) and [comparison](comparison.png) cover
an earlier sensor configuration.
