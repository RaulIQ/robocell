# Fixed-step Waffle Pi trials

Run the optional harness with a fresh ROS 2 node, MuJoCo data and placed
`Cube` for each repetition. Initialize ROS in an isolated domain. Supply the
IMU seed as a nonnegative integer parameter override and let the native
sensor code declare its parameters. The standard Waffle Pi model steps at
2 ms and the initial clock must be on the 10 ms sensor grid.

```python
from rclpy.node import Node
from rclpy.parameter import Parameter
from robocell_lite.contracts import Command
from docs.following.transfer.physics import Physics

node = Node("trial", parameter_overrides=[Parameter("seed", value=284)])
physics = Physics(node, data, cube)
hits = physics.advance(Command(0.17, 0), Command(0.22, 0))
truth = physics.world()
```

Each call to `advance` latches the robot command through the native drive,
with proportional wheel saturation at 7.88 rad/s. Target commands follow
the workshop limits of ±0.26 m/s and ±1.8 rad/s. Five MuJoCo steps advance
the robot and cube together. Each step integrates from the previous cube
pose, moves the cube to the new time, then refreshes body kinematics,
sensors and contacts at that time. The simulation stands still between
calls. Repeat the same commands ten times per 100 ms decision. Spin the
ROS executor and coordinate camera acquisition in the calling harness.

The node publishes `/clock` and `/imu` at 100 Hz and `/joint_states` at
50 Hz. The evaluator alone owns the world record and contact tuples.
`world()` reads the actual body-frame twist and true poses. Each new
contact returns the absolute simulator timestamp in integer nanoseconds
and a Lite contact. A wall named `wall_17` maps to wall 17 and
`follow_cube` maps to target 0. Continuous contact has one onset.
Subtract the warm-up epoch in integer nanoseconds before converting
timestamps to trial seconds. Keep this data out of controller observations.

From a sourced Jazzy workspace with Lite on the Python path, run

```sh
python -m pytest -q docs/following/transfer/test_physics.py
```

These tests exercise physical actuation, the simulation clock, contacts
and ROS sensor messages. Closed-loop transfer requires separate paired
runs with a camera, odometry and a map.
