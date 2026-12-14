# Axis A: synchronisation and fusion

ROS 2 node (C++) that turns the raw stream of the Livox LiDAR into clean, time-stamped scans
for Axis B (odometry).

## 1. What the code does and what it must achieve

The LiDAR does not send a complete scan. It sends packets (`CustomMsg`) of a few milliseconds
each (86,091 packets in 523 s in the recording, about 165 per second on average). The project
needs a 100 ms scan (10 Hz) where every point has its exact time.

The `axis_a` node:

1. time-stamps each point: `timebase + offset_time`, expressed in seconds since the start of the scan;
2. applies a rigid transformation to the vehicle frame (`extrinsic_R`, `extrinsic_t`);
3. groups the packets into 100 ms scans and drops a scan if there is a gap of more than 50 ms;
4. republishes the IMU with the corrected clock (`imu_offset_ns`).

Goal: deliver **Format 1** (a time-stamped `PointCloud2` cloud) to Axis B, so that B does not
need to know the sensor.

| Input | Type |
|---|---|
| `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` |
| `/livox/imu` | `sensor_msgs/msg/Imu` |

| Output | Content |
|---|---|
| `/axis_a/cloud` | `PointCloud2`, fields `x, y, z, t` (float32). Units: m; `t` in s since the start of the scan. `header.stamp` = start of the scan, `frame_id` = `vehicle` |
| `/axis_a/imu` | IMU with corrected time stamps |

The GPS (`/fix`) does not go through Axis A: it goes directly to Axis C.

## 2. What is already done

- [x] Analysis of the company recording (LiDAR, IMU, GPS; 523 s)
- [x] Livox message package (`scripts/setup_livox_msgs.sh`)
- [x] Time stamp for each point
- [x] Transformation to the vehicle frame (configurable, identity by default)
- [x] Split into 100 ms scans with gap detection
- [x] IMU republished with clock correction
- [x] Check of the LiDAR/IMU clock difference at start
- [x] Parameters in `config/axis_a.yaml`

## 3. What was tested

Test on the first 90 seconds of the `rawlidar_complet` recording (LiDAR + IMU, replayed with
`ros2 bag play`), which is 910 scans. The full recording (523 s) is still to be tested.

- Build with `colcon build --merge-install` (ROS 2 Jazzy)
- Rate of `/axis_a/cloud`: about 10.5 scans per second, estimated on 900 scans from the time stamps in the log (target: 10 Hz; measurement with `ros2 topic hz` to be redone)
- Points per scan: between 76,800 and 91,100 on the scans shown in the log (1 scan out of 10)
- IMU measurements per scan: 20 to 22 in the 100 ms window
- Gaps detected: 0 in the 910 scans of the test (first 90 seconds)
- LiDAR/IMU clock difference at start: -0.008 s (clocks agree)

## 4. What remains to be done

- Get the **extrinsic calibration** of the sensor from the company (identity for now)
- Check that the LiDAR and IMU clocks stay consistent over the whole recording (difference of -0.008 s at start)
- Have Format 1 (field names `x, y, z, t`) validated by Axis B
- Transform the IMU to the vehicle frame (not done)
- Filter invalid points (NaN), not done
- Fusion of several LiDARs if the company provides them (only one `lidar_id` in the current recording)
- Automatic tests
- Measure the computing time on the onboard computer

## Usage

Requirements: ROS 2 Jazzy, `colcon`, `git`, a workspace (here `~/ws_lidar`).

```bash
# 1. Livox messages (once)
mkdir -p ~/ws_lidar/src
bash scripts/setup_livox_msgs.sh ~/ws_lidar

# 2. Put this folder in the workspace and build
cp -r . ~/ws_lidar/src/axis_a
cd ~/ws_lidar
source /opt/ros/jazzy/setup.bash
colcon build --merge-install
source install/setup.bash

# 3. Run the node (terminal 1)
ros2 run axis_a axis_a --ros-args --params-file ~/ws_lidar/src/axis_a/config/axis_a.yaml

# 4. Replay the recording (terminal 2, after both `source` commands)
ros2 bag play <path_to_bag> --topics /livox/lidar /livox/imu

# 5. Check (terminal 3)
ros2 topic hz /axis_a/cloud
```

Parameters (`config/axis_a.yaml`): `window_ms`, `max_gap_ms`, `imu_offset_ns`,
`frame_id`, `extrinsic_R`, `extrinsic_t`.
