# Running the simulation

From the repository root, run the command below.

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

See the [mapping guide](mapping/README.md#interactive-mapping) for lidar and
depth SLAM, or the [following guide](following/README.md#interactive-following)
for RViz goals and the ArUco cube.

## Launch directly

Build and launch inside the development container to pass custom ROS
arguments.

```console
cd /ws
python -m colcon build --symlink-install --packages-up-to robocell_sim
source install/setup.bash
ros2 launch robocell_sim workshop.launch.xml
```

The normal launch starts the MuJoCo viewer, RViz, the graphical control
panel, the emulated drives and the motor, IMU and lidar drivers, wheel
odometry and EKF. Request extra windows independently or together.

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

## Control the robot

The robot drives in a closed 6 by 6 m workshop centered at the origin, with
four cabinets, three columns, a charging dock on the west wall and a low
pallet that stays under the lidar scan plane. It starts beside the dock,
facing north.

Hold Up or Down to drive and Left or Right to turn. You can combine them.
Release a key to stop that input. Escape, Space, `k` and **STOP** clear
manual movement. Leaving or closing the panel sends zero immediately.
After losing focus, release the movement keys and press them again to
resume. The panel sends commands at 20 Hz while a key is held. The drive
stops 250 ms after the last fresh command.

The panel displays linear and angular speed settings. With an English layout,
`w`/`x` or the +/- buttons adjust linear speed by 0.01 m/s; `e`/`c` adjust
angular speed by 0.1 rad/s. Each real press changes a setting once, within
0.01–0.26 m/s and 0.1–1.8 rad/s. The panel starts at 0.26 m/s and
1.8 rad/s. You can start with lower values.

```console
ros2 launch robocell_sim workshop.launch.xml speed:=0.06 turn:=0.3
```

Use `teleop:=false` to skip the panel when controlling `/cmd_vel` from another
source. To drive from a terminal, run the following in a second shell.

```console
source /ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p speed:=0.06 -p turn:=0.3
```

Terminal teleop relies on system character repeat and cannot report releases
or focus loss. The MuJoCo viewer has its own display and simulation shortcuts.

| Key            | Action                              |
| -------------- | ----------------------------------- |
| Space          | pause or resume the simulation      |
| 9              | show or hide the lidar lines        |

Every half second of simulated time the console logs both wheel encoders
in ticks, at 4096 ticks per wheel revolution, as the Dynamixel XM430 counts them.

## RViz and optional plots

In the default workshop launch, RViz shows the robot and its frames in
`world`, the MuJoCo ground-truth pose, lidar returns, RGB and depth images,
and the camera overlay. Drive from the control panel.

The optional `route` plot compares encoder and gyro odometry with MuJoCo
ground truth. It marks detected wheel slip. The `survey` plot shows the
effect of drift by accumulating lidar scans separately with both poses.
The `camera` and `radar` plots show the camera image and lidar scan. In the
MuJoCo viewer, the **9** shortcut adds rays to the displayed lidar echoes.
The low pallet sits below the lidar scan plane.

See the [ROS 2 reference](ros-2.md) for topics, frames and sensor settings.
