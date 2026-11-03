# Format 1 from the Livox recordings: CustomMsg → PointCloud2

**Status: PROPOSAL from Axis B to Axis A.** Producing Format 1 is Axis A's job; this note only
describes what we found in the first raw recording and what Axis B needs to receive, so the
conversion can be done once, on A's side, and B can keep a single `PointCloud2 → Scan` adapter.

## What the raw recording contains

Recording of 2026-10-30 (5 rosbag2 files, sqlite3, 120 s each, ~8 min 43 s in total, ~8 GB).
The bags were written with the Python `rosbags` library and carry their message definitions, so
they can be read without a ROS installation.

| Topic | Type | Rate | Notes |
|---|---|---|---|
| `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | ~190 packets/s | frame `livox_frame`, `lidar_id` 192 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | ~200 Hz | frame `livox_frame`, acceleration in **g** |
| `/fix` | `sensor_msgs/msg/NavSatFix` | 1 Hz | frame `gps`, **no fix in any bag** (status −1, NaN) |

### `/livox/lidar` in detail

- Each message is a **packet of ~10 ms** (~4 500 points), not a full sweep.
- `header.stamp` equals `timebase` (ns) and is the time of the first point of the packet.
- Per-point time: `timebase + offset_time`, with `offset_time` a `uint32` in **nanoseconds**.
- Packets overlap in time by about 2× and ~25 % of them are stored out of order, so they must
  be **sorted by `timebase`** before being grouped.
- ~25 % of the points are invalid placeholders: `(x, y, z) = (0, 0.463, 0)`, reflectivity 0, tag 0.
- 6 laser lines (`line` 0–5), field of view ~120° × 25°, ~900 000 points/s. Best guess: a
  **Livox HAP in dual-return mode** (to be confirmed by Axis A).
- The sensor is pitched ~11° down; the ground sits at z ≈ −2.1 m in `livox_frame`.
- In CDR each point takes 20 bytes (19 + 1 padding), so the array can be read with `np.frombuffer`.

### `/livox/imu`

- Linear acceleration is in **g** (|a| ≈ 1): multiply by 9.80665 to get m/s².
- Angular velocity looks like rad/s (peaks ~0.5 rad/s in turns).
- `orientation` is all zeros (not provided).
- Gravity reads on **−z**, while the ground in the point cloud is also on −z: the IMU z axis is
  flipped relative to the LiDAR points. An IMU → LiDAR extrinsic is needed.

### Other

- A ~2.9 s gap in both LiDAR and IMU at the start of the last bag.
- No GPS ground truth for this drive.

## What the conversion should do

1. Read `/livox/lidar` and sort the packets by `timebase`.
2. Group packets into **100 ms frames (10 Hz)**, as Format 1 asks.
3. Drop the invalid points (`x == 0 and z == 0`, or reflectivity 0 and tag 0).
4. Optionally keep only one return per firing if dual return is not wanted.
5. Transform the points to the vehicle frame once the extrinsic is known (Format 1 field "Frame").
6. Write one `sensor_msgs/msg/PointCloud2` per frame.

### Proposed PointCloud2 layout

| Field | Type | Unit / meaning |
|---|---|---|
| `x`, `y`, `z` | float32 | metres |
| `intensity` | float32 | Livox reflectivity (0–255) |
| `t` | uint32 | **ns relative to `header.stamp`** |
| `tag` | uint8 | Livox tag, kept for filtering |
| `line` | uint8 | laser line 0–5 |

- `header.stamp` = time of the first point of the frame (frame start).
- `header.frame_id` = the vehicle frame (or `livox_frame` until the extrinsic exists).
- Relative `t` in ns is the convention FAST-LIO / LIO-SAM expect. The alternative used by
  `livox_ros_driver2` when it publishes PointCloud2 directly (`xfer_format: 0`) is an absolute
  `timestamp` float64; either works for Axis B as long as it is written down in Format 1.

## Open questions for Axis A

- LiDAR model, and is dual return on on purpose?
- IMU → LiDAR extrinsic, and LiDAR → vehicle extrinsic.
- Clock source for the stamps (host clock, PTP, PPS).
- A new recording with a valid GPS fix, to have ground truth for odometry.
