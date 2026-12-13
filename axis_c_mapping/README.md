# Axis C: mapping and loop closure

Builds the 3D map of the circuit. What it does, its status and its interfaces are described in the
[Axis C section of the root README](../README.md#axis-c-mapping-and-loop-closure).

## Layout

```
axis_c_mapping/
├── CMakeLists.txt
├── package.xml            # ROS 2 package "axis_c_mapping"
├── src/
│   ├── odometry/          # trajectory from the bags
│   │   ├── gicp_odometry.cpp    # main program: small_gicp, scan-to-last-10-scans, map + trajectory
│   │   └── pcl_odometry.cpp     # first version with PCL GICP
│   ├── map/
│   │   └── export_map.cpp       # levels the map (ground at z = 0), voxel grid, .pcd + .yaml
│   └── tools/
│       ├── read_bag.cpp         # reads one bag and saves the first seconds as .pcd
│       ├── extract_scans.cpp    # saves the first N scans of a bag
│       └── diagnose_bags.cpp    # per bag: messages, valid points, accepted/rejected 100 ms windows
├── legacy/                # older versions of gicp_odometry, kept for reference, not built
└── scripts/               # Python helpers (numpy, matplotlib, open3d)
    ├── analysis/          # statistics on maps, trajectories, GICP log, GPS and IMU
    ├── inspection/        # quick checks of timestamps, alignments, GPS and IMU
    └── plots/             # 2D views of maps and trajectories
```

## Build

Dependencies: ROS 2 (`rclcpp`, `rosbag2_cpp`), `livox_ros_driver2`, PCL, Eigen, `small_gicp`.

```bash
# from the root of a colcon workspace that contains this folder in src/
colcon build --packages-select axis_c_mapping
source install/setup.bash
```

## Usage

```bash
ros2 run axis_c_mapping gicp_odometry <output_dir> <max_scans (0 = all)> <bag1> [bag2 ...]
ros2 run axis_c_mapping export_map [options] <input.pcd> <output.pcd>
```

The output directory must already exist.

## Code style

Same rules as the rest of the repository: English names, one folder per block.
Comments and console messages are still in French; they will be translated later.
