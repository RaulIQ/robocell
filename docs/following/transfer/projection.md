# Public observations for paired trials

`Projection(spawn, grid)` uses the fixed initial alignment of `odom` with
the common scenario and the destination grid. Neither the projection nor
the controller needs the layout, target script or simulated body poses.

- Pass filtered odometry in `odom` for `base_footprint` to `pose`. The
  initial heading rotates both displacement and heading. Positions use
  metres and positive yaw turns left. The benchmark uses planar transforms.
- For `frame` and `scan`, supply a Lite `Stamp` containing the **estimated
  base pose at acquisition** in scenario coordinates. The recorder matches
  each message by header stamp, subtracts the trial epoch in integer
  nanoseconds, then converts to seconds. It supplies the receiving tick
  as delivery time. Projection preserves both times and transforms the
  [Waffle Pi](../../../src/robocell_sim/models/waffle_pi/waffle_pi.urdf)
  mounts at capture. RGB sits 76 mm forward. Depth sits 15 mm right of RGB.
- Pass a single `/target/pose` in `odom` to `frame` as a one-element tuple.
  Native ArUco ID 0 maps to `blue`. Preserve the measured face position.
  A completed miss receives an empty tuple. With no delivered exposure the
  caller omits the frame entirely.
- Pass `/scan/depth` in `camera_depth_frame` to `scan` with a count of 35.
  Choose evenly spaced native indexes, rounding to the nearest beam and
  retaining both endpoints. Keep their measured angles in ascending order.
  For one ray use the beam nearest forward. Only simultaneous beams share
  a single pose. Both range limits count as hits. Lower returns, including
  negative infinity, are blind at the minimum. Higher returns, including
  positive infinity, are misses at the maximum. NaN is invalid at zero.
- Pass `/map` and the current `map` from `odom` transform to `map`.
  Reproject after either changes. Each destination cell centre goes through
  the inverse spawn, the SLAM correction and the inverse map origin.
  Use exact axis directions for multiples of 90° to avoid distance-dependent
  drift at map boundaries. Floor the coordinates in source cells. Snap values
  within eight floating-point spacings of an edge to handle roundoff.
  Both grids use bottom-up rows. Cells outside the source and cells marked
  −1 stay unknown. Following [Floor](../../../src/robocell_sim/robocell_sim/robot/implementations/following/floor.py),
  values 0–64 become free and 65–100 occupied. This uses RTAB-Map evidence
  independently of the depth subsample. Wait for a valid transform before
  projecting a map.

With the Jazzy workspace sourced and Lite's `src` on `PYTHONPATH`, run
`python -m pytest -q docs/following/transfer/test_projection.py`.
