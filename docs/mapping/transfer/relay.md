# DDS camera relay in the RGB-D container

The simulator sends both images and their two calibrations to
`robocell_camera::Relay` over Cyclone DDS. This component is the only
reader of the four `/sim/camera` topics. Inside `/rgbd_container`, it
publishes the same messages under `/camera` with intra-process delivery.
It preserves the capture stamps, optical frames, calibration, encodings,
dimensions and QoS. The simulator still uses [direct Python packing](README.md).
MuJoCo uses standard ROS 2 publishers and the component uses standard
ROS 2 subscriptions for all four inputs. DDS delivers each message
directly to the corresponding subscription callback.

![Camera streams from MuJoCo through the C++ relay to local readers](relay.svg)

The DDS arrow groups two images and their two calibration topics.
The green arrows show only the raw images. The table includes calibration readers.

| DDS input from MuJoCo | Public C++ output | Readers in the cube launch with depth clouds |
| --- | --- | --- |
| `/sim/camera/image_raw` | `/camera/image_raw` | RGB-D sync, ArUco |
| `/sim/camera/depth/image_raw` | `/camera/depth/image_raw` | Registration, preview decimation, depth scan, recovery cloud |
| `/sim/camera/camera_info` | `/camera/camera_info` | Registration, RGB-D sync, ArUco |
| `/sim/camera/depth/camera_info` | `/camera/depth/camera_info` | Registration, preview decimation, depth scan, recovery cloud |

Registration produces one aligned depth image for RGB-D sync and ArUco.
The navigation scan and the optional RTAB-Map cloud receive full-resolution
depth. The scan component pairs the image with calibration by exact stamp
and calls the existing DepthImageToLaserScan library with read-only pointers.
It preserves the 33-row band, 0.45–4.25 m range and 34 or 68 ms scan period.
Navigation and external viewers can still use DDS on the public outputs.

## Ownership

Zero-copy applies to delivery from the C++ publisher to local readers.
The DDS receive path in Jazzy creates a unique image copy before invoking
the relay callback. The relay moves that image into its publisher.
With no subscription requiring exclusive ownership, rclcpp promotes
the unique pointer to a shared pointer. The local readers use the same
pixel buffer. Processing steps that produce a new image, cloud or scan
still allocate their output.

A diagnostic build recorded the incoming and outgoing pixel addresses
and the shared and exclusive subscription counts inside Jazzy's
intra-process manager. From simulation second 2 onward it recorded
133 pairs. Each outgoing image kept the callback's pixel buffer.
Each RGB frame had two shared readers, each depth frame had four, and
the two calibrations had three and four respectively. All four streams
had zero exclusive readers throughout this interval.

## Running and measuring

The default cube launch uses the camera component. The same applies
to depth mapping and follow runs that start the RGB-D container.
The standalone workshop and lidar runs without camera components
keep direct publication. To compare direct delivery, set
`ROBOCELL_CAMERA_RELAY=false` before `docker compose up` or pass
`camera_relay:=false` to the mapping or follow launch.

For a headless check run these commands inside the development container.
Use a fresh output directory for each run.

```bash
python -m colcon build --symlink-install --packages-up-to robocell_sim
source install/setup.bash
bash docs/mapping/transfer/run.sh relay log/dds/relay moving stationary outage
```

The [benchmark](README.md#measurement) records arrival at the relay,
local publication and the first downstream callback separately. Local
callback times use the same bounded matching estimate as variant C.
Output matches use exact simulation timestamps. When profiling, the
relay publishes the original DDS source clock on `/profile/source` so
the RGB-to-pose metric includes transport from Python.

## Comparison with the original pipeline

The [original baseline A](README.md#resource-use-and-coverage) used Python
byte strings and a separate depth scanner. The final pipeline combines
direct Python packing, the DDS relay and the scan and cloud components
in the RGB-D container. The table compares one baseline run with the
range across four moving runs and two stationary runs on the same host.
Each latency is a per-run p95 in milliseconds from render completion.

| Measurement | Original | DDS relay |
| --- | ---: | ---: |
| Moving CPU in cores | 3.520 | 3.157–3.342 |
| Moving first RGB reader | 10.27 | 12.90–13.26 |
| Moving first depth reader | 15.35 | 14.78–15.98 |
| Moving depth scan | 16.48 | 16.88–17.70 |
| Moving visual odometry | 45.30 | 41.70–50.15 |
| Moving target pose | 44.38 | 43.08–44.73 |
| Stationary CPU in cores | 2.984 | 2.660–2.693 |
| Stationary visual odometry | 39.63 | 37.37–37.80 |

Across the four moving runs, all 1,528 frame pairs produced scans and
target poses. Odometry matched 1,522 timestamps. The real-time factor
was 0.9999–1.0000. There were no missing capture steps, contacts or
target losses. CPU use was lower in every run. RGB and scan delivery
took longer, and moving pose latency overlapped the baseline.

## Individual runs

These single runs used the 68 ms period, 1920 × 1080 RGB and 1280 × 720
depth. Both ran in real time with no missing capture steps. Each frame
produced one DDS callback per stream in the container, two local RGB
callbacks and four local depth callbacks. The moving run had zero
contacts and zero target losses. Two stamps lacked matching odometry.

| Workload | Frames | Depth scans | Odometry | Target poses | Simulator cores | Component cores | Total cores |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Stationary | 589 | 589 | 589 | — | 0.471 | 1.137 | 2.660 |
| Moving | 382 | 382 | 380 | 382 | 0.478 | 1.228 | 3.157 |

Timings are median / p95 milliseconds from render completion.

| Workload | First RGB reader | First depth reader | Visual odometry | Target pose | Depth scan |
| --- | ---: | ---: | ---: | ---: | ---: |
| Stationary | 10.22 / 13.11 | 12.74 / 15.98 | 32.82 / 37.37 | — | 13.73 / 16.89 |
| Moving | 9.24 / 12.98 | 11.12 / 15.52 | 36.91 / 41.70 | 33.61 / 43.48 | 13.50 / 17.70 |

During motion the relay received RGB in 8.05 / 10.28 ms. From callback
start to local publication took 0.89 / 2.78 ms. The first local consumer
started 0.10 / 0.35 ms after publication. Starting at the original RGB
DDS publication, target pose latency was 32.62 / 42.52 ms.

## Control run

The `direct` mode disabled only the relay. The depth scan and recovery
cloud stayed inside the same container. Direct delivery triggered two
RGB and four depth DDS callbacks per pair. Both runs matched 382 scans
and 382 poses, with zero contacts and zero target losses.

| Moving workload | Direct | Relay |
| --- | ---: | ---: |
| Total CPU in cores | 3.332 | 3.157 |
| Render to first RGB reader, p95 ms | 9.13 | 12.98 |
| Render to scan, p95 ms | 14.79 | 17.70 |
| Render to target pose, p95 ms | 43.05 | 43.48 |
| Render to visual odometry, p95 ms | 42.38 | 41.70 |
| Matched odometry stamps | 382 | 380 |

Total CPU fell 5.3% in this pair of runs, while scan latency increased
by 2.91 ms at p95. One run per mode cannot establish a repeatable gain.

## Graph and recovery checks

In the default cube workload, depth mapping and follow without SLAM,
the ROS graph showed `/sim` publishing all four input topics and
`/camera_relay` as their only subscriber. Only the relay published the
public camera topics. A separate observer received 32 scans per launch
with 1280 ranges in `camera_depth_frame`. The two cloud-enabled launches
also produced a cloud with the same stamp for each of the 32 scans.

In the 34 ms camera outage workload, the validator withheld 44, 44 and
45 synchronized pairs on the straight, turn and pallet segments.
Visual velocity resumed 106, 64 and 108 simulation milliseconds after
the first restored frame. The longest EKF gap was 20 ms. All original
acceptance checks passed.
