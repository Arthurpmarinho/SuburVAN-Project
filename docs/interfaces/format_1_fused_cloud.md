# Format 1: fused point cloud (A → B)

**Status: DRAFT.** Owner of the producer side: Axis A.

| Field | Decision | Status |
|---|---|---|
| Frame | Vehicle frame. Axes and origin to be defined by A (e.g. x forward, y left, z up, origin at rear axle) | open |
| Units | Metres, seconds | open |
| Rate | 10 Hz, one fused cloud per LiDAR sweep | open |
| Timestamp | One timestamp per cloud; clock source (PPS / PTP) to be defined | open |
| Per-point fields | x, y, z, intensity; optional per-point time for motion de-skewing | open |
| File format | To be defined (e.g. rosbag2, or one `.npy`/`.pcd` per scan plus an index file) | open |
