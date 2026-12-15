# Shared memory from MuJoCo to the camera relay

The `shm` experiment changes the first hop of the [DDS relay](relay.md).
Python writes RGB, depth and both CameraInfo streams to shared memory.
The C++ component in `/rgbd_container` publishes all four public camera
topics. Local readers still use ROS 2 intra-process delivery. Other ROS
traffic, including external subscriptions to the public topics, can use DDS.

## Run

Start the usual cube simulation with shared memory from the repository root.
The default `docker compose up` continues to use DDS.

```bash
docker compose run --rm dev bash docs/mapping/transfer/shm.sh bash docker/workshop.sh
```

For a timed comparison, run these commands inside the development container.
Use fresh result directories and run the two modes sequentially.

```bash
python -m colcon build --symlink-install --packages-up-to robocell_sim
source install/setup.bash
bash docs/mapping/transfer/run.sh relay log/dds moving stationary outage
bash docs/mapping/transfer/run.sh shm log/shm moving stationary outage
bash docs/mapping/transfer/run.sh shm log/shm-repeat moving
bash docs/mapping/transfer/run.sh relay log/dds-repeat moving
```

The harness writes `metrics.json` for motion and rest, and
`outage/result/summary.json` for recovery. The earlier `shared` and
`composed` trials used a different bridge with DDS notifications.

## Ownership and limits

The wrapper sets `ROBOCELL_CAMERA_MEMORY` to a private directory under
`/dev/shm` for one launch. Both processes must see this directory and run
as the same user on little-endian Linux. Each stream has three slots.
Together they reserve about 23.1 MiB for 1920 × 1080 RGB, 1280 × 720
depth and up to 4096 bytes of serialized metadata per slot.

Python writes the metadata and raw pixels under a file lock, then advances
the generation. One 1 ms timer in C++ checks all four streams. If a writer
holds the lock, the reader retries on the next tick. A reader more than
three frames behind logs the loss and resumes at the oldest available slot.
The Python writer gives up after 100 ms of lock contention.

Python copies pixels into the ring. C++ copies them into one owned ROS
image and releases the lock before publication. This keeps local readers
safe when Python reuses a slot. Zero-copy delivery starts at the C++
publisher. Restart the whole launch to replace the simulator. The wrapper
removes the files on normal exit.

## Comparison with the DDS relay

Both modes used the same camera settings, Python packing and local readers.
The motion tests used seed 198 and the stationary tests used seed 205.
Latency starts at render completion. The first local callback is estimated
using the [bounded matching window](README.md#measurement). Scans, poses
and odometry match the camera timestamp exactly. The shared-memory
profile starts the transfer clock in Python before writing the ring.

### In motion

The first pair ran DDS then shared memory. The second pair reversed the
order. Each launch produced 382 frames at 68 ms intervals. Both modes
recorded 764 scans and 764 target poses with no contacts, camera gaps or
target losses. Odometry matched 760 stamps over DDS and 762 over shared
memory. The table pools individual frame timings from the two runs per
mode. Times are median / p95 milliseconds. CPU is the mean across runs.

| Measurement | DDS | Shared memory | p95 change |
| --- | ---: | ---: | ---: |
| First RGB reader | 9.56 / 12.96 | 2.34 / 3.60 | −72.2% |
| First depth reader | 12.03 / 15.65 | 5.77 / 7.78 | −50.3% |
| Depth scan | 13.52 / 16.96 | 7.68 / 9.66 | −43.0% |
| Target pose | 33.98 / 43.31 | 27.52 / 37.03 | −14.5% |
| Visual odometry | 38.67 / 45.25 | 35.29 / 41.00 | −9.4% |
| Total CPU in cores | 3.215 | 3.309 | — |

Target pose p95 fell in both comparisons, from 43.08 to 35.24 ms and
from 43.65 to 37.26 ms. Total CPU increased by 2.9% on average. An
earlier run with four polling timers used 3.51 cores. It is excluded
from the table. The results describe these workloads on one machine.

### At rest

Each 40 s window covered 589 frames, 589 scans and 589 odometry messages.
Both ran in real time. Times are median / p95 milliseconds.

| Measurement | DDS | Shared memory |
| --- | ---: | ---: |
| First RGB reader | 9.97 / 12.94 | 2.20 / 3.85 |
| First depth reader | 11.58 / 14.88 | 4.79 / 6.10 |
| Depth scan | 13.43 / 16.58 | 6.38 / 7.68 |
| Visual odometry | 32.22 / 37.80 | 25.35 / 30.38 |
| Total CPU in cores | 2.69 | 2.70 |

### Interrupted camera

The 34 ms camera test with seed 175 withheld 44, 44 and 45 pairs on the
straight, turn and pallet segments. Visual velocity resumed after 86, 74
and 48 simulation milliseconds with shared memory, versus 96, 74 and 58
with DDS. The longest EKF gap was 30 ms in both modes. Both passed.

### ROS graph

In separate launches without instrumentation, the cube and depth-only
graphs had no publishers or subscribers on the four private camera
topics. Only `/camera_relay` published the public camera streams. Both
launches delivered 32 scans with 1280 ranges in `camera_depth_frame`.
All 32 cube scans matched a recovery cloud by stamp. In the timed cube
runs every image pair produced two local RGB callbacks and four local
depth callbacks. The shared-memory runs had no DDS input callbacks
and reported no overwritten slots.
