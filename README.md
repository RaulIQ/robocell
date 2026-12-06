# RoboCell

RoboCell is an experimental platform for trying out robotics algorithms and sensors in simulation. It runs a simulated TurtleBot3 Waffle Pi in MuJoCo and connects it to ROS 2.

## Quick start

From the repository root, run the command below in a graphical session with
Docker Compose and `DISPLAY` set.

```console
docker compose up
```

Use the control panel to drive the robot or try **Follow cube**. Press Ctrl+C
to stop the simulation.

![The robot follows the cube, searches when it disappears behind the wall, and resumes following around the corner.](docs/following/cube-follow.gif)

MuJoCo replay of a ROS 2 run. [Corridor test and results](docs/following/README.md#follow-through-the-u-shaped-workshop-corridor)

- **Perception and mapping.** OpenCV and RealSense D415 depth locate the cube's
  ArUco marker. RTAB-Map runs RGB-D SLAM. An extended Kalman filter fuses
  wheel odometry, IMU readings and RGB-D velocity estimates.
- **Following.** Nav2 plans paths with NavFn. Regulated Pure Pursuit follows
  the cube's observed trail around bends, and MPPI handles direct approaches.
- **Reacquisition.** The robot picks a reachable viewpoint using the map and
  the cube's recent motion. It finds the marker again after 6.4 seconds.

## Documentation

- [Simulation setup and controls](docs/simulation.md)
- [Mapping and localization with lidar or RGB-D](docs/mapping/README.md)
- [Target following and ArUco experiments](docs/following/README.md)
- [ROS 2 topics, frames and sensors](docs/ros-2.md)
- [Development setup and tests](docs/development.md)
