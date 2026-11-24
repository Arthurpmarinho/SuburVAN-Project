# Axis A: reference copy of the ROS 2 code

Axis A (sensor and data) is owned by Philippe Samba Faye. This folder is a **reference copy**, typed out of the guide
`Axis_A_commandes_et_codes.pdf` (17 November 2026), so Axis B can build against the real Format 1 and
be tested end to end. If Axis A publishes its own repository or changes these files, theirs win.

| Folder | What it is |
|---|---|
| `scan_msgs/` | The Format 1 message: `Scan.msg` = `header` + `sensor_msgs/PointCloud2 cloud` (fields `x`, `y`, `z`, `t`; `t` is a float32 in seconds since the start of the scan) + `sensor_msgs/Imu[] imu_samples` |
| `axis_a/` | The node `axis_a`: reads `/livox/lidar` (`livox_ros_driver2/CustomMsg`) and `/livox/imu`, cuts 100 ms scans, applies the extrinsics (`config/axis_a.yaml`, identity for now), attaches the IMU samples of each window and publishes `/axis_a/scan` and `/axis_a/cloud` |

Build (guide, step 3): `colcon build --packages-select scan_msgs axis_a`. The package `livox_ros_driver2`
(messages only) must be in the workspace.

Known limits (see `docs/design/axis_b_uml.md`, section 2.2): invalid Livox points are not removed, IMU samples keep their
original stamps although `imu_offset_ns` is used to pick them, the calibration is the identity,
and a gap of more than 50 ms drops the scan being built.
