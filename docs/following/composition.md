# RGB-D and ArUco composition

In the initial #209 trials at `9bbf348`, composing depth processing and C++ ArUco reduced total
CPU by 19% during cube motion and cut median RGB-to-command latency from
94 to 76 ms. The p95 time to publish a target increased from 62 to 106 ms.
All three variants failed the occlusion test. The full pipeline recorded
three contacts, up from one in the baseline. See the [follow-up checks](#follow-up-checks)
for the changes to search and transport.

## Launch modes

The [C++ camera relay](../mapping/transfer/relay.md) receives RGB, depth
and both camera calibrations from MuJoCo over DDS. It publishes these
four streams inside the container. The depth scan and the optional
recovery cloud share the full-resolution depth frame with registration
and preview decimation.

The depth SLAM launch owns `/rgbd_container`. When the cube is enabled, the
follow launch supplies depth registration with hole filling and disables the
mapping registration component. RGB-D sync and `robocell_camera::Aruco` read
the same registered image. The preview branch downsamples raw depth by four
on each axis before producing the display cloud. Navigation still reads the
original depth scan. MuJoCo and Nav2 run separately.

Without depth SLAM, follow starts the container for depth previews or for a
lidar run with the cube. Lidar without a cube needs no image components.

## Original delivery and detection checks

In a separate run of the stationary workload, the ROS graph reported one
publisher and two subscribers for the registered image. The display cloud
was 320 × 180 in `camera_depth_optical_frame`. The table counts actual
subscription callbacks in the component process.

| Image topic | Receiving node | Intra-process | Inter-process |
| --- | --- | ---: | ---: |
| `/camera/depth_registered/image_raw` | `rgbd_sync` | 70 | 0 |
| `/camera/depth_registered/image_raw` | `aruco` | 70 | 0 |
| `/camera/depth/preview/image_raw` | `point_cloud_xyz_node` | 70 | 0 |
| `/camera/image_raw` | `aruco` | 0 | 61 |

To check this, record the ROS 2 tracepoints in the container process from
startup. Join `rcl_node_init` and `rcl_subscription_init` by node handle to
identify each subscription's node and topic. Map its handle to subscription
objects with `rclcpp_subscription_init`, then to callback addresses with
`rclcpp_subscription_callback_added`. Count `callback_start` by address and
`is_intra_process`. The raw RGB subscription provides an external control.
These events verify delivery within one process. They do not measure copies.

A side-by-side run sent eight synthetic frames to the Python node and the
C++ component. Both used marker 7 with marker 3 as a distractor. Depth and
calibration followed the RGB stamp by 4 and 8 ms. The inputs included a
partial occlusion, zero depth, an expired frame, missing TF and a transform
that arrived after capture. Both nodes waited for the later transform and
interpolated at capture time. The two odometry poses, nine marker messages,
eight previews, eight RGB timing references and three camera poses matched.
Both published the same state transitions.

```text
waiting → lost → invalid_depth → stale → tf_unavailable → stale
        → detected → stale → lost → detected
```

The [camera outage regression](README.md#camera-outage-regression) passed
with seed 175 using the mapping registration component. The relay withheld
44, 44 and 43 synchronized frames during straight motion, turning and pallet
slip. Visual velocity resumed after 106, 74 and 78 ms respectively. The
largest gap between EKF updates was 30 ms.

## Workloads

Each column represents one run per workload on the same AMD Ryzen 7 H 255
with Radeon 780M graphics, EGL, ROS 2 Jazzy and Cyclone DDS. All runs used
the same development image, fresh databases, a 68 ms camera period and no
viewer or RViz. The variants ran sequentially. The results describe single
trials and include scheduling and trajectory variation.

- **A** used the three RTAB-Map components and four external image processes
  from `7ad7d2d`.
- **B** added registration, decimation and cloud generation to that process.
  To reproduce B, replace only the ArUco component in the new follow launch
  with the standalone `aruco.py` node from A, outside `load_composable_node`.
- **C** used all seven components, including C++ ArUco. The image provides
  OpenCV 4.6 for C++ and 4.10 for Python.

### Stationary odometry

Run the [transport benchmark](../mapping/transport.md#reproduction) with
seed 205 and `--workers 1 --seconds 40` for every variant. The probe waits
for a map and visual odometry, then warms up for eight seconds. Latency uses
DDS publication times paired by simulation stamp. The window selects
odometry outputs, so a matching RGB stamp may precede the window. Real-time
factor uses the change in RGB simulation stamps divided by elapsed publisher
time between the first and last RGB frames in the window. For these runs
the probe also sampled per-process ticks and calculated this ratio from
the existing frame pairs. The stock probe reports shared-process CPU,
container CPU and latency.

| Metric | A | B | C |
| --- | ---: | ---: | ---: |
| RGB to odometry median / p95 (ms) | 52.25 / 57.64 | 43.90 / 49.27 | 38.04 / 42.26 |
| RGB frames | 587 | 588 | 589 |
| Matched / published odometry | 588/589 | 589/589 | 589/589 |
| Match coverage | 99.8% | 100% | 100% |
| Real-time factor | 1.000 | 1.000 | 1.000 |

### Moving cube

The [following scenarios](control.md) use the same profiling hooks in all
three variants. `frame_pacing` runs for 26 simulated seconds with seed 198.
Latency starts at RGB publication and ends at the target pose or the mux
output. Pose coverage counts outputs paired to an RGB stamp. Command coverage
includes stops and search in the denominator. The controller can reuse a pose.

| Metric | A | B | C |
| --- | ---: | ---: | ---: |
| RGB to target median / p95 (ms) | 57.39 / 61.89 | 50.90 / 58.76 | 37.34 / 106.31 |
| RGB to command median / p95 (ms) | 94.44 / 123.82 | 103.72 / 265.95 | 76.14 / 116.96 |
| RGB deliveries / calibration stamps | 380/383 | 382/383 | 379/383 |
| Matched / published poses | 375/376 | 313/314 | 378/379 |
| Matched / published commands | 106/108 | 107/109 | 107/109 |
| Command coverage | 98.1% | 98.2% | 98.2% |
| Absolute horizontal error p95 | 0.87° | 0.72° | 0.68° |
| Visibility | 98.2% | 82.0% | 99.0% |
| Contacts | 0 | 0 | 0 |
| Real-time factor | 1.000 | 0.999 | 1.000 |

All three moving runs passed, with no reported loss intervals. C shortened
the median time to the target by 20 ms and to the command by 18 ms compared
with A. Its p95 time to the target increased by 44 ms. Most of the long
delay occurred before publication of the camera observation, whose p95
from RGB was 99.46 ms. B had the lowest visibility and the longest p95
time to a command. Its p95 age of the pose at scoring reached 214 ms.

### Occlusion

`loss_recovery` moves an obstacle across the line of sight for part of a
30-second run with seed 174. Reacquisition measures wall time from reported
loss to a camera observation, including the occlusion. Physical recovery
measures simulation time from the first fresh observation after loss to speed
above 0.02 m/s. A zero means the robot already met that condition at the
first sample.

| Metric | A | B | C |
| --- | ---: | ---: | ---: |
| RGB to target median / p95 (ms) | 56.83 / 61.20 | 51.79 / 59.16 | 38.26 / 107.85 |
| RGB to command median / p95 (ms) | 112.46 / 125.40 | 143.46 / 360.42 | 58.35 / 158.17 |
| RGB deliveries / calibration stamps | 440/441 | 441/441 | 427/441 |
| Matched / published poses | 314/315 | 183/183 | 224/224 |
| Matched / published commands | 35/202 | 26/249 | 25/248 |
| Command coverage | 17.3% | 10.4% | 10.1% |
| Absolute horizontal error p95 | 21.16° | 28.27° | 25.47° |
| Visibility | 71.2% | 41.5% | 50.8% |
| Contacts | 1 | 1 | 3 |
| Stop after last observation (s) | 0.536 | 0.516 | 0.516 |
| Completed reacquisitions / outages | 2/2 | 2/3 | 2/3 |
| Longest completed reacquisition (s) | 5.383 | 5.859 | 7.009 |
| Physical recovery (s) | 0.000 | 0.000 | 0.000 |
| Real-time factor | 1.000 | 1.000 | 1.000 |

**All three occlusion runs failed the zero-contact requirement.** C had two
more contact reports than A, lower visibility and a longer completed loss.
One loss remained open at the end of B and C. Only 25 commands in C could
be traced to RGB, so the shorter median says little about search or stop
commands. Across the complete launches, visual odometry logged 22 image
drop warnings during movement and 43 during occlusion for C, compared with
zero in both scenarios for A and B. These counts include startup and
shutdown. The stationary benchmark measures a different workload.

### CPU

Each entry is a percentage of one logical CPU. The first three process
columns together cover the same seven image components in every row.
A dash means the work is included in the shared process. The depth column
lists registration, decimation and display cloud generation in that order.
Total CPU comes from the Docker cgroup and includes the probe, simulator,
navigation and other processes. Process CPU uses user and system ticks
from `/proc` at both ends of each measurement window.

| Scenario | Shared process | Separate depth processes | Python ArUco | MuJoCo | Controller | Probe | Total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Odometry A | 71.91 | 23.57 / 4.67 / 3.30 | 92.51 | 74.38 | 6.75 | 24.10 | 435.46 |
| Odometry B | 99.18 | — | 71.66 | 71.13 | 6.77 | 23.64 | 409.18 |
| Odometry C | 124.68 | — | — | 65.62 | 6.79 | 22.92 | 352.64 |
| Moving A | 72.11 | 32.98 / 4.00 / 3.39 | 100.16 | 69.68 | 8.35 | 53.91 | 471.66 |
| Moving B | 109.98 | — | 81.15 | 66.97 | 8.23 | 57.39 | 453.57 |
| Moving C | 135.52 | — | — | 60.86 | 8.35 | 56.12 | 382.71 |
| Occlusion A | 77.53 | 32.53 / 4.07 / 3.50 | 98.97 | 68.40 | 7.77 | 42.80 | 460.42 |
| Occlusion B | 112.68 | — | 77.35 | 65.79 | 7.53 | 40.23 | 429.47 |
| Occlusion C | 136.51 | — | — | 60.37 | 7.57 | 39.60 | 365.87 |

## Follow-up checks

The same seed produced two contact reports on a repeat of C. The first loss
occurred at 11.26 s. At 11.46 s the robot started to search straight ahead
while the obstacle was approaching. The first contact followed at 13.70 s.
The earlier trials also made contact at about 13.7 s. The number of later
reports varied while the obstacle and the robot remained close together.

The robot now holds position when the [last track](README.md#reacquiring-the-cube-around-a-corner)
is too short to establish a direction and it is already within the follow
distance and heading tolerances. The original search deadline still applies.
This decision uses the observed target and TF. The obstacle's ground truth
is available only to the validator.

A separate trace of the unmodified launch found 59 camera observations
that took more than 65 ms from RGB publication. For 54 of those, the ArUco
callback receiving registered depth had yet to start at 65 ms. Its median
start time across the 59 was 94 ms, with a further 10 ms to publish the
camera pose. Several depth and calibration messages arrived together after
the next RGB frame.

Compose now asks Cyclone DDS for a 4 MiB receive buffer. The request leaves
the minimum unset so hosts can grant less. On this host `ss -unamp` showed
the Linux receive limit for the component process increasing from 2 MiB to
8 MiB. Two runs with only the search change already achieved RGB-to-pose
p95 values of 45.80 and 43.66 ms. The latter still recorded 31 socket
drops. The delays were intermittent, so a single low p95 cannot establish
the effect of the buffer size.

Two repetitions of both [profiled scenarios](control.md) used the updated
Compose service and checked target displacement and distance before
searching. Each run passed. The sampled component sockets showed no drops,
and visual odometry logged no image drops in these runs.

| Run | Matched poses | RGB to camera p95 (ms) | RGB to pose median / p95 (ms) | Contacts | Physical recovery (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Moving 1 | 382 | 36.01 | 35.67 / 43.93 | 0 | — |
| Moving 2 | 382 | 37.46 | 36.32 / 44.41 | 0 | — |
| Occlusion 1 | 244 | 36.67 | 35.85 / 44.13 | 0 | 0.500 |
| Occlusion 2 | 217 | 37.13 | 36.79 / 43.96 | 0 | 0.464 |

Waiting kept the robot clear of the obstacle but extended the longest
completed loss to 10.89 and 12.71 s. In both runs the robot stopped within
0.516 s of the last observation. The few commands matched during occlusion
often reused older observations. RGB-to-command p95 reached 419 ms (12/60
commands matched) and 469 ms (6/28), up from 158 ms (25/248) in C.

An unprofiled occlusion run with seed 175 also passed with zero contacts,
a stop time of 0.508 s and physical recovery in 0.432 s. In the corner
scenario with seed 192, the distance check alone stopped the search
when the stationary cube disappeared near the edge of the image. The
heading check keeps the search active outside the 0.25 radian tolerance
of the follow controller.

## ArUco previews on demand

Issue #211 moves camera pose queueing ahead of drawing. Both detectors reuse
their ArUco configuration. Python limits the depth mask to the marker bounds
plus the erosion radius, clipped to the image. C++ draws directly into the
outgoing RGB message. Without a preview subscriber, neither detector draws
an outline or publishes a rejected frame. Target poses and status transitions
remain independent of the viewer.

### Identical RGB-D inputs

The baseline was `62e0c02`. Each detector ran separately on the same host
in the development container. The C++ process was a component container
with only ArUco loaded. Both nodes used profiling, the optical frame as
the target frame and `OPENCV_FOR_THREADS_NUM=4`.

The input repeated ten 1920 × 1080 RGB and registered depth pairs every
68 ms per pair. For index *i* from 0 to 9, ID 7 occupied a 181 px square
at (560 + 80*i*, 411) with depth 1137 + 47*i* mm. ID 3 was a distractor.
Every ninth row had a zero sample every seventh column. The camera had
1450 px focal lengths and principal point (960, 540). After 15 warm-up
frames, the same process received 120 frames without a viewer, 50 with
a preview subscriber, then 20 after disconnection.

CPU is process CPU time divided by wall time, in logical cores. Delays
start at the shared acquisition stamp immediately before sending the
triplet and end at the ROS publication timestamp. Camera denotes
`/profile/camera` after queueing. Pose denotes `/target/pose` after the
20 ms timer processes the queue. Each row gives the sample count per
version for both outputs. Times are median / p95 in milliseconds.

| Detector and viewer | Frames | CPU before → after | Camera before | Camera after | Pose before | Pose after |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| C++ off | 120 | 0.468 → 0.402 | 23.09 / 27.52 | 20.11 / 22.05 | 27.08 / 35.11 | 25.81 / 33.79 |
| C++ on | 50 | 0.512 → 0.488 | 26.91 / 32.09 | 19.62 / 21.58 | 29.50 / 35.76 | 27.53 / 34.57 |
| C++ disconnected | 20 | 0.471 → 0.426 | 17.60 / 20.90 | 15.46 / 18.14 | 20.95 / 28.85 | 19.60 / 28.06 |
| Python off | 120 | 0.673 → 0.534 | 34.04 / 38.02 | 26.25 / 27.80 | 36.85 / 41.13 | 29.53 / 38.78 |
| Python on | 50 | 0.735 → 0.741 | 38.56 / 41.53 | 30.15 / 32.65 | 42.19 / 45.56 | 42.41 / 45.22 |
| Python disconnected | 20 | 0.728 → 0.610 | 33.17 / 36.25 | 25.92 / 26.91 | 36.33 / 39.61 | 28.77 / 36.24 |

Without a viewer, CPU use fell 14% in C++ and 21% in Python over the
120 frames. With a viewer, Python CPU use rose slightly. Each implementation
returned the same coordinates and frame IDs as its baseline on all 190
measured frames. Camera publication preceded preview publication on 50/50
frames for each detector, up from 0/50.

A separate ROS run connected and disconnected the image and marker
subscribers twice during ten successive detections. Both nodes produced
ten poses, five previews and five visualization markers. Both reported
loss, stale input and invalid depth while the viewers were absent.
On the eight-frame [detection check](#delivery-and-detection-checks),
the two nodes agreed on all output streams. Preview pixels and timestamps
matched the expected annotations and unchanged rejected frames. Python
also matched the original full-image median or missing-depth result on
2,500 randomly rotated and clipped rectangles with seed 211.

### Moving cube

Both runs of the [#207 moving profile](control.md) used seed 198, the
68 ms camera period, visual fusion, full-resolution RGB-D and no viewer.
Here the clock starts at RGB publication. The validator pairs exact
acquisition stamps inside the 26 s window, so sample counts can differ
at the boundaries.

| Measurement | Before | After |
| --- | ---: | ---: |
| RGB to camera median / p95 (ms) | 30.89 / 34.14 (382) | 28.43 / 32.09 (383) |
| RGB to pose median / p95 (ms) | 33.85 / 42.08 (382) | 32.32 / 42.56 (382) |
| RGB to command median / p95 (ms) | 71.06 / 102.05 (106/109) | 71.11 / 100.40 (102/108) |
| Shared component CPU (cores) | 1.274 | 1.232 |
| Scenario container CPU (cores) | 3.550 | 3.487 |
| Target visibility | 100% | 100% |
| Visual odometry tracking | 99.74% | 100% |
| Absolute horizontal error p95 | 0.71° | 0.41° |
| Median following distance | 1.161 m | 1.164 m |
| Losses / contacts | 0 / 0 | 0 / 0 |

Both runs passed. Earlier camera observations reduced median pose latency
by 1.53 ms. Pose p95 rose by 0.48 ms while command p95 fell by 1.65 ms.
These are single runs with different command samples and timer phases.
