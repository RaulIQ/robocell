# From rendered RGB-D arrays to ROS 2 callbacks

The [default camera pipeline](relay.md) uses the Python packing from D
and one C++ DDS subscriber per stream. The [shared-memory experiment](shm.md)
passes both images and both calibrations to that same component without DDS.
Use `shm` to reproduce it. The original measurements below
predate the move of depth-to-scan and the recovery cloud into the container.
Re-running the benchmark today uses the updated component layout.

**Original recommendation for Python packing (D).** It removes an intermediate
full-size byte string from each stream, keeps the normal ROS driver
interface and requires no new process or buffer protocol. It reduced
stationary render-to-odometry p95 from 39.63 to 35.94 ms. During motion,
pose p95 was close to baseline (44.06 versus 44.38 ms), and first RGB
receipt was slower (10.82 versus 10.27 ms at p95). Its primary benefit
is lower allocation and CPU cost. Total CPU fell by 8.9% in the stationary
trial and 4.5% in the moving trial.

**The composed C++ publisher (C) had the lowest latency.**
It cuts stationary median render-to-odometry time from 34.62 to 24.83 ms.
During motion it reduced render-to-pose p95 from 44.38 to 34.85 ms and
total CPU from 3.52 to 3.16 cores. Promoting it would couple startup and
recovery to the shared buffer and container lifecycle. A production
handoff would need a bounded queue of slots,
explicit backpressure and restart handling. A separate C++ process (B)
adds another scheduling boundary and still serializes full images for
the component container. Keep both prototypes in the benchmark.

The #213 trials compare the publisher at `67032fe` with three ways of
moving the same camera data. All four keep the 68 ms interactive period,
1920 × 1080 RGB, 1280 × 720 depth and two independently calibrated optical
frames. The original simulation stamp travels with each image. RGB uses
sensor data QoS, depth uses reliable keep-last 5 in these launches, and
the two camera info publishers remain in Python.

| Variant | Transport from MuJoCo to the component container |
| --- | --- |
| A · baseline | Python materializes bytes and constructs both image messages. Cyclone DDS carries both streams. |
| B · shared | Python writes shared memory. A standalone C++ process publishes ordinary ROS images over DDS. |
| C · composed | The same C++ publisher runs inside `/rgbd_container`. Local consumers use intra-process delivery. External consumers still receive ROS images. |
| D · direct | Python copies contiguous pixels into each ROS message's byte array. DDS and all subscribers stay in place. |

B and C isolate publisher placement with the same shared-memory handoff.
They use application-managed Linux shared memory, independent of DDS
middleware support. Each stream has one file under a private directory on
`/dev/shm`. Python writes the pixels and stamp under an exclusive lock,
then sends an empty image carrying the metadata on a private ROS topic.
The C++ callback takes a shared lock, checks the stamp and copies the
pixels once into an owned message. It releases the lock before publishing.
Subscribers can retain the message after Python reuses the slot. A descriptor
whose slot has already been overwritten is rejected and logged. The two copies, metadata
delivery and lock time all count toward latency.

## Measurement

Runs used the same Ryzen 7 H 255 host, EGL, ROS 2 Jazzy and Cyclone DDS
in the development container. Each trial used a fresh map. The
[stationary workload](../transport.md#measurement) started its 40 s window
eight seconds after map and odometry startup. The
[moving cube](../../following/control.md) ran for 26 simulated seconds
with profiling enabled. Only the moving workload puts the marker in view.
Neither workload used RViz or a viewer.

The benchmark overlays a timed copy of the publisher in a temporary
workspace. It samples the host real-time clock immediately after the
paired render returns. ROS trace hooks in the simulator, component
container, external depth-to-scan node and standalone publisher record
timestamps without subscribing to another image stream. Simulation
stamps join each frame to its output, even when frames are missing.
Stationary cohorts use render times inside the wall window. Moving
cohorts use the validator's RGB calibration stamps. Outputs may arrive
just after the window. Gaps count missing 68 ms steps between the first
and last stamps.

For DDS, receipt is the first raw-image callback in the component
container, matched to a middleware take on that thread. The publication
clock is the DDS source time. For local delivery the trace exposes
publication and callback start but no stamp on the callback. The probe
uses the first callback on that stream after publication, before the
next publication and within 34 ms. Local callback matches are estimates.
The external depth-to-scan measurements still use stamped DDS takes.

The composed RGB stream has no DDS timestamp. The original #207 profiler
therefore matched no commands in the first composed trial. The benchmark
now takes local RGB times from the intra-process publication trace by
exact stamp before applying the existing checks. This also handles
nonzero values in the unused middleware timestamp field. Odometry and target
endpoints below use the publisher's RCL tracepoint for all variants.
This is slightly earlier than a DDS source timestamp. The original #205
probe also subscribed to raw RGB. Absolute figures from the two studies
are therefore not directly interchangeable.

CPU is process or cgroup CPU seconds per wall second. The component
column covers the shared process including any camera component. Total
includes navigation, the simulator, the bridge where applicable, the
validator and tracing. Wall timings below are median / p95 milliseconds.
The results describe individual trials, including scheduling variation.

## Resource use and coverage

| Trial | Simulator | Bridge | Component | Total | Real-time factor | Frames | Gaps |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| A stationary | 0.570 | — | 1.137 | 2.984 | 1.0000 | 589 | 0 |
| A moving | 0.569 | — | 1.253 | 3.520 | 0.9995 | 382 | 0 |
| B stationary | 0.418 | 0.191 | 1.000 | 2.755 | 1.0000 | 589 | 0 |
| B moving | 0.420 | 0.188 | 1.172 | 3.326 | 0.9994 | 383 | 0 |
| C stationary | 0.415 | — | 0.972 | 2.533 | 1.0000 | 589 | 0 |
| C moving | 0.408 | — | 1.131 | 3.160 | 0.9998 | 382 | 0 |
| D stationary | 0.502 | — | 1.070 | 2.718 | 1.0000 | 589 | 0 |
| D moving | 0.547 | — | 1.185 | 3.360 | 1.0000 | 383 | 0 |

| Trial | RGB callbacks | Depth callbacks | External scan callbacks | Scan outputs | Odometry | Poses |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A stationary | 589 | 589 | 589 | 589 | 589 | — |
| A moving | 382 | 382 | 382 | 382 | 382 | 382 |
| B stationary | 589 | 589 | 589 | 589 | 589 | — |
| B moving | 383 | 383 | 383 | 383 | 381 | 383 |
| C stationary | 589 | 589 | 589 | 589 | 589 | — |
| C moving | 382 | 382 | 382 | 382 | 382 | 382 |
| D stationary | 589 | 589 | 589 | 589 | 589 | — |
| D moving | 383 | 383 | 383 | 383 | 383 | 383 |

No 68 ms capture steps were missing within the measured windows. Each
raw stream reached the component and the external scanner produced a
scan for every pair. In B two moving frames lacked matching odometry.
A dash indicates no expected output. Startup and shutdown are excluded.

## Latency from render completion

| Trial | RGB callback | Depth callback | Depth-to-scan input | Odometry | Target pose |
| --- | ---: | ---: | ---: | ---: | ---: |
| A stationary | 8.92 / 10.52 | 13.45 / 14.93 | 13.43 / 14.78 | 34.62 / 39.63 | — |
| A moving | 8.90 / 10.27 | 13.77 / 15.35 | 13.74 / 15.45 | 40.02 / 45.30 | 34.80 / 44.38 |
| B stationary | 10.74 / 11.64 | 14.12 / 15.05 | 14.12 / 15.05 | 33.15 / 37.04 | — |
| B moving | 12.33 / 13.57 | 15.60 / 17.06 | 13.72 / 14.95 | 39.63 / 42.88 | 35.03 / 44.03 |
| C stationary | 1.46 / 3.40 | 4.34 / 6.38 | 5.81 / 7.52 | 24.83 / 29.34 | — |
| C moving | 1.41 / 2.29 | 4.40 / 5.96 | 5.79 / 7.19 | 34.72 / 38.97 | 26.31 / 34.85 |
| D stationary | 7.82 / 9.44 | 11.49 / 12.49 | 10.60 / 12.13 | 31.62 / 35.94 | — |
| D moving | 9.77 / 10.82 | 14.08 / 15.11 | 13.86 / 15.15 | 39.98 / 45.01 | 34.76 / 44.06 |

## Latency from publication

Each input callback uses its own stream as the origin. Odometry and target pose use RGB publication.

| Trial | RGB callback | Depth callback | Odometry | Target pose |
| --- | ---: | ---: | ---: | ---: |
| A stationary | 7.36 / 8.90 | 3.56 / 4.22 | 33.07 / 37.85 | — |
| A moving | 7.31 / 8.49 | 3.67 / 4.54 | 38.40 / 43.76 | 33.29 / 42.75 |
| B stationary | 7.32 / 8.17 | 3.77 / 4.54 | 29.77 / 33.76 | — |
| B moving | 9.01 / 10.11 | 5.83 / 6.93 | 36.26 / 39.43 | 31.59 / 40.87 |
| C stationary | 0.11 / 0.20 | 0.45 / 3.05 | 23.29 / 27.82 | — |
| C moving | 0.12 / 0.23 | 1.87 / 2.50 | 33.40 / 37.68 | 24.96 / 33.61 |
| D stationary | 6.91 / 8.40 | 4.22 / 5.58 | 30.65 / 34.98 | — |
| D moving | 9.05 / 10.01 | 3.61 / 4.82 | 39.17 / 44.16 | 33.98 / 43.40 |

## Preparing and handing off the images

The last column ends when the second Python publish call returns. For B and C that call only sends the descriptor. The publication columns include any time spent waiting for C++ to publish.

| Trial | Depth conversion | Render to RGB publication | Render to depth publication | Render to Python return |
| --- | ---: | ---: | ---: | ---: |
| A stationary | 4.21 / 5.30 | 1.49 / 2.11 | 9.88 / 11.17 | 12.79 / 14.22 |
| A moving | 4.24 / 5.33 | 1.51 / 2.13 | 10.00 / 11.56 | 12.88 / 14.64 |
| B stationary | 1.63 / 2.52 | 3.38 / 4.00 | 10.31 / 11.15 | 2.49 / 3.52 |
| B moving | 1.67 / 2.78 | 3.38 / 3.93 | 10.05 / 11.04 | 2.55 / 3.82 |
| C stationary | 1.76 / 2.81 | 1.34 / 3.32 | 2.93 / 4.40 | 2.62 / 3.75 |
| C moving | 1.76 / 2.91 | 1.28 / 2.08 | 2.82 / 4.16 | 2.60 / 3.81 |
| D stationary | 2.53 / 3.98 | 0.91 / 1.23 | 7.23 / 8.64 | 10.02 / 11.45 |
| D moving | 2.96 / 4.07 | 0.71 / 1.01 | 10.35 / 11.48 | 13.23 / 14.32 |

Python and DDS stages are split at the Python call and RCL entry. D fills the message array directly, so the byte copy is included in message construction.

| Trial | RGB bytes | RGB message | RGB to RCL | RGB RCL to return |
| --- | ---: | ---: | ---: | ---: |
| A stationary | 0.31 / 0.47 | 0.76 / 1.14 | 0.34 / 0.54 | 3.41 / 4.15 |
| A moving | 0.34 / 0.55 | 0.76 / 1.10 | 0.33 / 0.52 | 3.50 / 4.39 |
| D stationary | — | 0.46 / 0.65 | 0.40 / 0.57 | 3.40 / 3.80 |
| D moving | — | 0.33 / 0.48 | 0.32 / 0.49 | 6.28 / 6.83 |

| Trial | Depth bytes | Depth message | Depth to RCL | Depth RCL to return |
| --- | ---: | ---: | ---: | ---: |
| A stationary | 0.10 / 0.20 | 0.26 / 0.46 | 0.13 / 0.25 | 2.90 / 3.40 |
| A moving | 0.10 / 0.20 | 0.26 / 0.46 | 0.14 / 0.26 | 2.88 / 3.43 |
| D stationary | — | 0.13 / 0.25 | 0.11 / 0.19 | 2.74 / 3.17 |
| D moving | — | 0.11 / 0.27 | 0.11 / 0.14 | 2.87 / 3.28 |

Shared-memory stages. Dispatch starts immediately before Python publishes the descriptor and ends at entry to the C++ callback. Ownership includes locking, stamp validation, allocation and the copy. Publish ends on return from the C++ call.

| Trial | RGB write | RGB dispatch | RGB ownership | RGB publish |
| --- | ---: | ---: | ---: | ---: |
| B stationary | 0.44 / 0.69 | 0.18 / 0.24 | 2.64 / 3.23 | 6.46 / 7.18 |
| B moving | 0.45 / 0.71 | 0.17 / 0.22 | 2.63 / 3.13 | 6.36 / 7.13 |
| C stationary | 0.45 / 0.67 | 0.30 / 0.41 | 0.49 / 2.53 | 0.05 / 0.08 |
| C moving | 0.45 / 0.68 | 0.27 / 0.39 | 0.48 / 1.01 | 0.06 / 0.09 |

| Trial | Depth write | Depth dispatch | Depth ownership | Depth publish |
| --- | ---: | ---: | ---: | ---: |
| B stationary | 0.11 / 0.19 | 7.50 / 8.43 | 0.29 / 0.49 | 3.12 / 3.84 |
| B moving | 0.11 / 0.18 | 7.30 / 8.34 | 0.15 / 0.41 | 3.11 / 3.78 |
| C stationary | 0.10 / 0.16 | 0.15 / 1.40 | 0.12 / 0.24 | 2.10 / 3.19 |
| C moving | 0.10 / 0.17 | 0.13 / 0.27 | 0.11 / 0.22 | 2.03 / 2.79 |

The Python message interval includes metadata and the generated ROS
sequence constructor, which copies the supplied bytes. D copies directly
into the message with `frombytes`. Its message interval includes that copy.
In an isolated allocation check with an existing contiguous 1080p RGB
array and a 13 × 7 depth fixture, peak allocations observed by Python
`tracemalloc` during one warmed publish fell from 19.05 MB to 6.61 MB.
This excludes the DDS process and untracked native allocations.

The gap from entering Python publish to the RCL trace includes conversion
to a native message. The rest of the call includes the middleware write
and return. No separate serialization boundary was visible. Serialization,
allocation inside DDS, kernel copies, deserialization and scheduling
cannot be individually attributed. A subscriber can start while publish
is still executing. Summing stage medians would double-count overlap.
The same NumPy conversion ran in all variants. Its measured cost includes
allocation and scheduling in the surrounding pipeline.

## Recovery and tracking

The seed 175 camera outage test uses a 34 ms period and an external RGB-D relay. All variants passed the existing checks. Times are simulation milliseconds.

| Variant | Withheld pairs, straight / turn / pallet | Visual velocity resumed, straight / turn / pallet | Largest EKF gap |
| --- | ---: | ---: | ---: |
| A | 44 / 44 / 45 | 86 / 74 / 68 | 20 |
| B | 44 / 44 / 45 | 96 / 84 / 58 | 20 |
| C | 44 / 44 / 45 | 86 / 54 / 58 | 20 |
| D | 44 / 44 / 45 | 66 / 64 / 68 | 20 |

In B one depth descriptor at 26.86 s was stale during the faster outage trial. The publisher rejected it. Neither B nor C logged an overwritten slot in the 68 ms measurement windows.

The #207 moving profile counts both endpoints inside its time window. Its matched pose totals can differ from the render cohorts above. Every final run passed with zero target losses and zero contacts.

| Variant | Odometry tracked | RGB to pose (matches) | RGB to command (matches / commands) |
| --- | ---: | ---: | ---: |
| A | 100.00% | 33.32 / 42.75 (382) | 71.82 / 102.58 (104/108) |
| B | 99.74% | 31.61 / 40.88 (382) | 70.86 / 101.50 (106/108) |
| C | 100.00% | 24.97 / 33.61 (382) | 58.28 / 91.38 (106/108) |
| D | 100.00% | 33.98 / 43.40 (382) | 71.10 / 102.18 (103/107) |

A separate #207 run with the production Python publisher and no benchmark
overlay passed with 100% odometry tracking, zero contacts and zero target
losses. Across 383 matches, the median time from RGB publication to pose
was 32.66 ms and the p95 was 42.49 ms.

## Reproduction

Build and source the ROS 2 Jazzy workspace in the Linux development
container. From the repository root, run the following in a fresh
container with cgroup v2 and exclusive use of the ROS domains. Choose
a new output directory for each run. The temporary launch overlay
builds the prototype only for B and C. Each workload saves its own logs.
The two performance workloads also write `metrics.json`. The probe
uses the Jazzy C++ tracepoint signatures, a little-endian 64-bit Linux
host and the camera dimensions above. The prototypes are excluded from
regular colcon builds.

```bash
for mode in baseline shared composed direct
do
  bash docs/mapping/transfer/run.sh "$mode" "log/transfer/$mode" stationary moving outage
done
```

To inspect individual counts, medians and p95 values from a completed
run, use the following command.

```bash
python -m docs.mapping.transfer.measure log/transfer/composed/moving
```
