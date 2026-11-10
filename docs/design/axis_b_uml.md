# Axis B — UML

All UML diagrams of Axis B, from the most general to the most detailed:

1. **Overview**: one UML package per folder, with the classes and their public methods, and the arrows between them.
2. **Each package in detail**: attributes and methods of the classes of one folder.
3. **Complete diagram**: everything at once, still divided by folder.
4. **One scan, step by step**: the order in which the classes call each other.

Design decisions are in [axis_b_architecture.md](axis_b_architecture.md); the non-UML diagrams are in [axis_b_diagrams.md](axis_b_diagrams.md).

## 1. Overview (packages)

One folder per reason to change. Each folder is a black box: other folders only use what it exposes in its `__init__.py`. Each box with a title is a folder (UML package). Here each class shows only its public methods, which is what the other folders can use; the private parts are in sections 2 and 3.

```mermaid
---
config:
  layout: elk
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    namespace datatypes {
        class Scan {
        }
        class ImuSample {
        }
        class RegistrationResult {
        }
        class Keyframe {
        }
        class Pose {
            +identity()$ Pose
            +from_matrix(m)$ Pose
            +as_matrix() ndarray 4 x 4
            +translation() ndarray 3
            +rotation() ndarray 3 x 3
            +compose(motion: Motion) Pose
            +motion_to(other: Pose) Motion
            +apply(points) ndarray N x 3
        }
        class Motion {
            +identity()$ Motion
            +from_matrix(m)$ Motion
            +as_matrix() ndarray 4 x 4
            +compose(other: Motion) Motion
            +inverse() Motion
            +interpolate(fraction) Motion
            +apply(points) ndarray N x 3
            +distance() float
            +angle() float
        }
        class NeighborSearch {
            <<interface>>
            +nearest(points) tuple~ndarray, ndarray~*
        }
    }
    namespace input {
        class ScanSource {
            <<interface>>
            +scans() Iterator~Scan~*
        }
        class PointCloud2Adapter {
            +to_scan(cloud_msg, imu_msgs) Scan
            +scans() Iterator~Scan~
        }
        class LivoxRawReader {
            +add_packet(custom_msg) None
            +next_scan() Optional~Scan~
            +scans() Iterator~Scan~
        }
        class KittiReader {
            +scans() Iterator~Scan~
        }
        class Calibration {
            +load(path)$ Calibration
        }
    }
    namespace filtering {
        class ScanFilter {
            +apply(points, center) ndarray
        }
    }
    namespace motion {
        class Initializer {
            +add(scan) None
            +ready() bool
            +initial_pose() Pose
        }
        class MotionPredictor {
            +predict(timestamp_ns) Motion
            +update(motion: Motion, scan) None
        }
        class Deskewer {
            +deskew(scan, motion: Motion) ndarray N x 3
        }
    }
    namespace registration {
        class Registration {
            <<interface>>
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult*
        }
        class KissIcp {
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
        }
        class AdaptiveThreshold {
            +value() float
            +update(guess, result) None
        }
        class DegradationCheck {
            +is_degraded(result) bool
        }
    }
    namespace local_map {
        class LocalMap {
            +add(points, pose: Pose, timestamp_ns) None
            +prune(pose: Pose, timestamp_ns) None
            +nearest(points) tuple~ndarray, ndarray~
        }
    }
    namespace keyframes {
        class KeyframeSelector {
            +is_keyframe(pose: Pose) bool
            +create(pose: Pose, cloud, result) Keyframe
        }
    }
    namespace pipeline {
        class Odometry {
            +process(scan) Optional~Keyframe~
        }
        class Config {
            +load(path)$ Config
        }
    }
    namespace ros_node {
        class OdometryNode {
        }
    }
    Scan o-- ImuSample
    Pose ..> Motion
    ScanSource <|.. PointCloud2Adapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    PointCloud2Adapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
    Odometry --> Config
    Odometry *-- Initializer
    Odometry *-- MotionPredictor
    Odometry *-- Deskewer
    Odometry *-- ScanFilter : icp_filter, keyframe_filter
    Odometry *-- Registration
    Odometry *-- DegradationCheck
    Odometry *-- LocalMap
    Odometry *-- KeyframeSelector
    NeighborSearch <|.. LocalMap
    KissIcp ..> NeighborSearch : uses
    OdometryNode *-- Odometry
    OdometryNode *-- PointCloud2Adapter
```

**How to read the arrows (UML)**

| Arrow | Name | Meaning here |
|---|---|---|
| `A *-- B` (filled diamond) | composition | A creates B and owns it; B dies with A |
| `A o-- B` (empty diamond) | aggregation | A holds B, but B also exists on its own |
| `A <\|.. B` (empty triangle, dashed) | realization | B implements the interface A |
| `A --> B` (solid arrow) | association | A keeps a reference to B as an attribute |
| `A ..> B` (dashed arrow) | dependency | A uses B inside a method, without keeping it |

**Dependency rules**

- Every package may use `datatypes` (those arrows are left out of the diagrams to keep them readable).
- No block package uses another block package. Only `pipeline` knows all of them and calls them in order.
- Nothing inside `src/odometry` imports ROS. `ros_node` lives outside the core (`axis_b_odometry/ros_node/`), converts ROS messages with `input` and calls `pipeline`.
- **ICP and local map stay independent** (decided 2026-11-10): `KissIcp` only knows the `NeighborSearch` interface from `datatypes`; `LocalMap` implements it with a fast search over its own voxels. `pipeline` passes the `LocalMap` as the `reference`. Swapping the map or the ICP does not touch the other.

| Package | Classes | Changes when… |
|---|---|---|
| `datatypes` | Scan, ImuSample, Pose, Motion, RegistrationResult, Keyframe, NeighborSearch | the data contract changes (Format 1 or 2) |
| `input` | ScanSource, PointCloud2Adapter, LivoxRawReader, KittiReader, Calibration | the sensor or input format changes |
| `filtering` | ScanFilter | point-cloud cleaning changes (also used by Axis D) |
| `motion` | Initializer, MotionPredictor, Deskewer | the motion model or the use of the IMU changes |
| `registration` | Registration, KissIcp, AdaptiveThreshold, DegradationCheck | the ICP is replaced or tuned |
| `local_map` | LocalMap | how the local map stores and forgets points changes |
| `keyframes` | KeyframeSelector | the keyframe criterion changes |
| `pipeline` | Odometry, Config | the order of the blocks changes |
| `ros_node` (outside the core) | OdometryNode | ROS or the topics change |

## 2. Each package in detail

Decision: **each block is its own class and owns its own state** (object-oriented design). The `Odometry` class only calls the blocks in order. To swap a block (for example another ICP), write a new class with the same methods; nothing else changes.

**Visibility (the sign before each attribute or method)**

| UML | Name | In Python | Who may use it |
|---|---|---|---|
| `+` | public | `name` | anyone |
| `-` | private | `_name` | only the class itself |
| `#` | protected | `_name` | the class and its subclasses |

Python does not enforce visibility: the leading `_` is a convention that says "do not touch from outside". Private and protected are both written `_name`; the UML sign says which one we mean. No class uses `#` yet.

Other signs: `*` after a method = abstract (the interface declares it, each implementation writes it); `$` = static (called on the class, e.g. `Calibration.load(path)`); `~T~` = generic, e.g. `list~ImuSample~` is `list[ImuSample]`.

Rule used below: in `datatypes` everything is public (they are plain data, frozen dataclasses). In the blocks, parameters and state are private and only the methods that `pipeline` calls are public.

### 2.1 `datatypes`: what travels between blocks

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class Scan {
        +timestamp_ns : int
        +points : ndarray N x 3
        +point_times_ns : ndarray N
        +imu_samples : list~ImuSample~
    }
    class ImuSample {
        +timestamp_ns : int
        +angular_velocity : ndarray 3
        +linear_acceleration : ndarray 3
    }
    class RegistrationResult {
        +pose : Pose
        +fitness : float
        +inliers : int
        +residual : float
        +iterations : int
        +converged : bool
    }
    class Keyframe {
        +id : int
        +timestamp_ns : int
        +pose : Pose
        +cloud : ndarray N x 3
        +fitness : float
        +status : str
    }
    class Pose {
        -matrix : ndarray 4 x 4
        +identity()$ Pose
        +from_matrix(m)$ Pose
        +as_matrix() ndarray 4 x 4
        +translation() ndarray 3
        +rotation() ndarray 3 x 3
        +compose(motion: Motion) Pose
        +motion_to(other: Pose) Motion
        +apply(points) ndarray N x 3
    }
    class Motion {
        -matrix : ndarray 4 x 4
        +identity()$ Motion
        +from_matrix(m)$ Motion
        +as_matrix() ndarray 4 x 4
        +compose(other: Motion) Motion
        +inverse() Motion
        +interpolate(fraction) Motion
        +apply(points) ndarray N x 3
        +distance() float
        +angle() float
    }
    class NeighborSearch {
        <<interface>>
        +nearest(points) tuple~ndarray, ndarray~*
    }
    Scan o-- ImuSample
    Pose ..> Motion
```

- `Scan` is built by the adapter from Format 1, with one timestamp per point. The adapter does all the cleaning once: points and IMU samples are already in the vehicle frame, IMU acceleration is in m/s² (the raw Livox IMU gives g, with the z axis flipped), and invalid points are dropped. No block after the adapter knows about sensor frames or units.
- **Times are integer nanoseconds everywhere**, and every time field says so in its name (`_ns`). A block that multiplies a time by a velocity converts to seconds at that line.
- `Keyframe` leaves for Axis C (Format 2).

Units and frames:

| Field | Unit / frame |
|---|---|
| `Scan.timestamp_ns` | ns, start of the sweep |
| `Scan.points` | m, vehicle frame |
| `Scan.point_times_ns` | ns, relative to `timestamp_ns` |
| `ImuSample.angular_velocity` | rad/s, vehicle frame |
| `ImuSample.linear_acceleration` | m/s², vehicle frame |
| `Pose` (`RegistrationResult.pose`, `Keyframe.pose`, `Odometry.current_pose`) | absolute, `T_map_vehicle`, see below |
| `Motion` (`MotionPredictor.predict()`, deskew) | relative, `T_prev_curr`: how the van moved during one scan |
| `Keyframe.timestamp_ns` | ns, start of the sweep |
| `Keyframe.status` | `ok` or `degraded` |

**Pose convention (Format 2).** A pose is a 4×4 matrix `T_map_vehicle`: it takes a point measured by the van and gives the same point in the map, `p_map = T_map_vehicle · p_vehicle`. Example: van at x = 10 m facing +x, a wall 5 m ahead of it → `p_map = (15, 0, 0)`. This is the same as `poseAbs` in the MATLAB prototype. Metres, float64, rotation in the top-left 3×3 block, translation in the last column.

**`Pose` and `Motion` (decided 2026-11-10).** Two classes instead of raw 4×4 arrays, to keep frame and order mistakes to a minimum. `Pose` is absolute (`T_map_vehicle`), `Motion` is relative (`T_prev_curr`). The types only combine in ways that make sense: `Pose.compose(Motion) → Pose`, `Pose.motion_to(Pose) → Motion`, `Motion.compose(Motion) → Motion`. There is no `Pose.compose(Pose)`, so adding two absolute poses is caught by the signature. Every operation (compose, inverse, interpolate for deskew, apply to points, distance and angle for the keyframe test) is written and tested once. Axis C still receives a plain 4×4 (`pose.as_matrix()`), so Format 2 does not change.

> **Optimisation note.** Both classes keep a NumPy 4×4 inside and `apply()` stays vectorised, so the cost is one Python call per operation, a few per scan at 10 Hz. If profiling on the onboard computer shows this matters, the inside of the classes can change (raw arrays, a library such as Sophus in C++) without changing their methods, so no other block changes.

### 2.2 `input`: where a `Scan` comes from

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class ScanSource {
        <<interface>>
        +scans() Iterator~Scan~*
    }
    class PointCloud2Adapter {
        -calibration : Calibration
        +to_scan(cloud_msg, imu_msgs) Scan
        +scans() Iterator~Scan~
    }
    class LivoxRawReader {
        -calibration : Calibration
        -frame_period_ns : int
        -pending_packets : list
        +add_packet(custom_msg) None
        +next_scan() Optional~Scan~
        +scans() Iterator~Scan~
    }
    class KittiReader {
        -sequence_dir : Path
        +scans() Iterator~Scan~
        -point_times_from_azimuth(points) ndarray
    }
    class Calibration {
        +T_vehicle_lidar : ndarray 4 x 4
        +T_lidar_imu : ndarray 4 x 4
        +imu_accel_scale : float
        +load(path)$ Calibration
    }
    ScanSource <|.. PointCloud2Adapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    PointCloud2Adapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
```

Three sources, one interface. Everything after them only sees `Scan`.

- `PointCloud2Adapter` is the permanent one: it reads Format 1 as Axis A will publish it. Offline it reads rosbags; on the vehicle the same class sits inside a ROS node.
- `LivoxRawReader` is temporary, so B can be tested on our own recording before Axis A delivers Format 1. It follows `format_1_livox_conversion.md`: sort the packets by time, group them into 100 ms frames, drop the `(0, 0.463, 0)` placeholders, scale and rotate the IMU. It is removed (or handed to Axis A) once Format 1 exists.
- `KittiReader` reads the KITTI odometry `.bin` files, to measure accuracy against ground truth. KITTI has no IMU and no per-point time, so the time of each point is computed from its azimuth (the sensor spins at 10 Hz), as KISS-ICP does.
- `Calibration` is the only class that knows the calibration file. The file is separate from the Axis B config, because the extrinsics belong to the van, not to B: Axis A measures them and A, B and D read them.
- **IMU samples per scan:** each `Scan` carries only the samples taken during its own sweep (`timestamp_ns` to `timestamp_ns + 100 ms`). Deskew of scan k uses the samples of scan k; prediction of scan k needs the motion from scan k−1 to scan k, which are the samples of scan k−1, so `MotionPredictor` keeps them from the previous call. No sample is stored in two scans.

### 2.3 `filtering`: cleaning the cloud

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class ScanFilter {
        -min_range : float
        -max_range : float
        -remove_ground : bool
        -voxel_size : float
        +apply(points, center) ndarray
        -crop_range(points, center) ndarray
        -segment_ground(points) ndarray
        -voxel_downsample(points) ndarray
    }
```

Axis D reuses `ScanFilter` as it is. `apply()` runs the steps in order: min/max range around `center` (the sensor position), ground removal if `remove_ground`, voxel grid. The three steps are private methods: from outside only `apply()` exists. (In the code they are module functions today; they become methods when the folder is created.)

### 2.4 `motion`: start, predict and deskew

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class Initializer {
        -min_still_time_ns : int
        -max_wait_ns : int
        -imu_buffer : list~ImuSample~
        +add(scan) None
        +ready() bool
        +initial_pose() Pose
    }
    class MotionPredictor {
        -last_motion : Motion
        -last_timestamp_ns : int
        -last_imu_samples : list~ImuSample~
        +predict(timestamp_ns) Motion
        +update(motion: Motion, scan) None
    }
    class Deskewer {
        +deskew(scan, motion: Motion) ndarray N x 3
    }
```

- **Deskew to the start of the sweep.** All points of a scan are moved to `timestamp_ns`, the same instant as the scan's pose, so pose and cloud in a keyframe always match. KISS-ICP deskews to the middle of the sweep, which halves the effect of a bad prediction; at 10 Hz the difference is a few cm, and consistency with `timestamp_ns` was preferred.
- **`Initializer`** waits about 2 s with the van stopped and estimates roll and pitch from gravity. If the van never stops, after `max_wait_ns` it starts with roll = pitch = 0. Without IMU it starts at identity.

### 2.5 `registration`: ICP and its health check

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class Registration {
        <<interface>>
        +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult*
    }
    class KissIcp {
        -max_iterations : int
        -kernel : str
        -threshold : AdaptiveThreshold
        +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
    }
    class AdaptiveThreshold {
        -recent_errors : list~float~
        +value() float
        +update(guess, result) None
    }
    class DegradationCheck {
        -min_inliers : int
        -max_residual : float
        +is_degraded(result) bool
    }
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
```

- **`AdaptiveThreshold` belongs to `KissIcp`.** It is still its own class in its own file, but only the ICP that needs it owns it. `Odometry` does not know it exists, and swapping the ICP takes the threshold with it.
- **One class decides "degraded".** `Registration` only measures (fitness, inliers, residual, iterations). `DegradationCheck` compares those numbers with the limits from the config and decides. `Odometry` only asks it, so the decision can be tested without running ICP.

### 2.6 `local_map`: the reference cloud for ICP

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class LocalMap {
        -voxels : dict
        -voxel_size : float
        -max_distance : float
        -max_age_ns : int
        +add(points, pose: Pose, timestamp_ns) None
        +prune(pose: Pose, timestamp_ns) None
        +nearest(points) tuple~ndarray, ndarray~
    }
```

Implements `NeighborSearch`: `nearest(points)` returns, for each point, the closest map point and the distance to it, searching only the neighbouring voxels. Keeps the last points around the van in voxels. `prune()` forgets voxels too far from the current pose or too old. Degraded scans are never added.

### 2.7 `keyframes`: what goes to Axis C

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class KeyframeSelector {
        -max_distance : float
        -max_angle : float
        -last_keyframe_pose : Pose
        -next_id : int
        +is_keyframe(pose: Pose) bool
        +create(pose: Pose, cloud, result) Keyframe
    }
```

`is_keyframe()` says yes when the van moved more than `max_distance` (2 m) or turned more than `max_angle` (30°) since the last keyframe. Only then `pipeline` builds the keyframe cloud and calls `create()`, so the second filter pass runs once every ~2 m, not every scan.

### 2.8 `pipeline`: calls the blocks in order

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class Odometry {
        -config : Config
        -current_pose : Pose
        -previous_pose : Pose
        -icp_filter : ScanFilter
        -keyframe_filter : ScanFilter
        -scan_id : int
        +process(scan) Optional~Keyframe~
    }
    class Config {
        +icp_filter : dict
        +keyframe_filter : dict
        +registration : dict
        +local_map : dict
        +keyframes : dict
        +load(path)$ Config
    }
    Odometry --> Config
```

`Odometry` only calls the blocks in the order of section 4 and keeps `current_pose`. **Two `ScanFilter` objects** (decided 2026-11-10): `icp_filter` (crop, ground removal, voxel 0.2 m) feeds the ICP every scan; `keyframe_filter` (crop and voxel, **ground kept**, its own voxel size) builds `Keyframe.cloud` for Axis C. Same class, two parameter sets in the config. **Motion for the predictor** (decided 2026-11-10): after a good ICP, `Odometry` computes `motion = previous_pose.motion_to(current_pose)` and calls `MotionPredictor.update()`. After a degraded ICP it does not call `update()`, so the predictor keeps the last good motion (constant velocity, as KISS-ICP does). `Config` reads the Axis B config file once. All thresholds (ranges, voxel size, map limits, keyframe 2 m / 30°) come from the config file, so they can change without touching the code. Axis D reuses `ScanFilter` as it is.

### 2.9 `ros_node`: ROS wrapper, outside the core

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class OdometryNode {
        -odometry : Odometry
        -adapter : PointCloud2Adapter
        -on_cloud(msg) None
        -publish(keyframe) None
    }
```

Subscribes to the Format 1 topic, turns each message into a `Scan` with `PointCloud2Adapter`, calls `Odometry.process()` and publishes each keyframe (Format 2). It is the only file that imports `rclpy`.

## 3. Complete class diagram

All classes with all their members, divided by folder. Use this one to check the whole picture; edit the sections above first.

```mermaid
---
config:
  layout: elk
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    namespace datatypes {
        class Scan {
            +timestamp_ns : int
            +points : ndarray N x 3
            +point_times_ns : ndarray N
            +imu_samples : list~ImuSample~
        }
        class ImuSample {
            +timestamp_ns : int
            +angular_velocity : ndarray 3
            +linear_acceleration : ndarray 3
        }
        class RegistrationResult {
            +pose : Pose
            +fitness : float
            +inliers : int
            +residual : float
            +iterations : int
            +converged : bool
        }
        class Keyframe {
            +id : int
            +timestamp_ns : int
            +pose : Pose
            +cloud : ndarray N x 3
            +fitness : float
            +status : str
        }
        class Pose {
            -matrix : ndarray 4 x 4
            +identity()$ Pose
            +from_matrix(m)$ Pose
            +as_matrix() ndarray 4 x 4
            +translation() ndarray 3
            +rotation() ndarray 3 x 3
            +compose(motion: Motion) Pose
            +motion_to(other: Pose) Motion
            +apply(points) ndarray N x 3
        }
        class Motion {
            -matrix : ndarray 4 x 4
            +identity()$ Motion
            +from_matrix(m)$ Motion
            +as_matrix() ndarray 4 x 4
            +compose(other: Motion) Motion
            +inverse() Motion
            +interpolate(fraction) Motion
            +apply(points) ndarray N x 3
            +distance() float
            +angle() float
        }
        class NeighborSearch {
            <<interface>>
            +nearest(points) tuple~ndarray, ndarray~*
        }
    }
    namespace input {
        class ScanSource {
            <<interface>>
            +scans() Iterator~Scan~*
        }
        class PointCloud2Adapter {
            -calibration : Calibration
            +to_scan(cloud_msg, imu_msgs) Scan
            +scans() Iterator~Scan~
        }
        class LivoxRawReader {
            -calibration : Calibration
            -frame_period_ns : int
            -pending_packets : list
            +add_packet(custom_msg) None
            +next_scan() Optional~Scan~
            +scans() Iterator~Scan~
        }
        class KittiReader {
            -sequence_dir : Path
            +scans() Iterator~Scan~
            -point_times_from_azimuth(points) ndarray
        }
        class Calibration {
            +T_vehicle_lidar : ndarray 4 x 4
            +T_lidar_imu : ndarray 4 x 4
            +imu_accel_scale : float
            +load(path)$ Calibration
        }
    }
    namespace filtering {
        class ScanFilter {
            -min_range : float
            -max_range : float
            -remove_ground : bool
            -voxel_size : float
            +apply(points, center) ndarray
            -crop_range(points, center) ndarray
            -segment_ground(points) ndarray
            -voxel_downsample(points) ndarray
        }
    }
    namespace motion {
        class Initializer {
            -min_still_time_ns : int
            -max_wait_ns : int
            -imu_buffer : list~ImuSample~
            +add(scan) None
            +ready() bool
            +initial_pose() Pose
        }
        class MotionPredictor {
            -last_motion : Motion
            -last_timestamp_ns : int
            -last_imu_samples : list~ImuSample~
            +predict(timestamp_ns) Motion
            +update(motion: Motion, scan) None
        }
        class Deskewer {
            +deskew(scan, motion: Motion) ndarray N x 3
        }
    }
    namespace registration {
        class Registration {
            <<interface>>
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult*
        }
        class KissIcp {
            -max_iterations : int
            -kernel : str
            -threshold : AdaptiveThreshold
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
        }
        class AdaptiveThreshold {
            -recent_errors : list~float~
            +value() float
            +update(guess, result) None
        }
        class DegradationCheck {
            -min_inliers : int
            -max_residual : float
            +is_degraded(result) bool
        }
    }
    namespace local_map {
        class LocalMap {
            -voxels : dict
            -voxel_size : float
            -max_distance : float
            -max_age_ns : int
            +add(points, pose: Pose, timestamp_ns) None
            +prune(pose: Pose, timestamp_ns) None
            +nearest(points) tuple~ndarray, ndarray~
        }
    }
    namespace keyframes {
        class KeyframeSelector {
            -max_distance : float
            -max_angle : float
            -last_keyframe_pose : Pose
            -next_id : int
            +is_keyframe(pose: Pose) bool
            +create(pose: Pose, cloud, result) Keyframe
        }
    }
    namespace pipeline {
        class Odometry {
            -config : Config
            -current_pose : Pose
            -previous_pose : Pose
            -icp_filter : ScanFilter
            -keyframe_filter : ScanFilter
            -scan_id : int
            +process(scan) Optional~Keyframe~
        }
        class Config {
            +icp_filter : dict
            +keyframe_filter : dict
            +registration : dict
            +local_map : dict
            +keyframes : dict
            +load(path)$ Config
        }
    }
    namespace ros_node {
        class OdometryNode {
            -odometry : Odometry
            -adapter : PointCloud2Adapter
            -on_cloud(msg) None
            -publish(keyframe) None
        }
    }
    Scan o-- ImuSample
    Pose ..> Motion
    ScanSource <|.. PointCloud2Adapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    PointCloud2Adapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
    Odometry --> Config
    Odometry *-- Initializer
    Odometry *-- MotionPredictor
    Odometry *-- Deskewer
    Odometry *-- ScanFilter : icp_filter, keyframe_filter
    Odometry *-- Registration
    Odometry *-- DegradationCheck
    Odometry *-- LocalMap
    Odometry *-- KeyframeSelector
    NeighborSearch <|.. LocalMap
    KissIcp ..> NeighborSearch : uses
    OdometryNode *-- Odometry
    OdometryNode *-- PointCloud2Adapter
```

## 4. One scan, step by step (UML sequence)

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
    signalColor: '#9aa0a6'
    signalTextColor: '#9aa0a6'
    actorLineColor: '#9aa0a6'
    loopTextColor: '#9aa0a6'
    labelTextColor: '#000000'
---
sequenceDiagram
    participant S as ScanSource
    participant O as Odometry
    participant I as Initializer
    participant MP as MotionPredictor
    participant DS as Deskewer
    participant F as ScanFilter (ICP)
    participant KF as ScanFilter (keyframe)
    participant R as Registration
    participant LM as LocalMap
    participant DC as DegradationCheck
    participant K as KeyframeSelector
    participant C as Axis C
    S->>O: process(scan)
    alt not initialised yet
        O->>I: add(scan)
        I-->>O: ready? then initial_pose
        O->>O: when ready, current_pose = previous_pose = initial_pose
        Note over O: scan only feeds the Initializer, process() returns None
    else initialised
        O->>MP: predict(scan.timestamp_ns)
        MP-->>O: motion
            O->>O: guess = current_pose.compose(motion)
        O->>DS: deskew(scan, motion)
        DS-->>O: points
        O->>F: apply(points)
        F-->>O: filtered points
        O->>R: register(points, local map, guess)
        Note over R: KissIcp reads and updates its own AdaptiveThreshold
        R-->>O: result
        O->>DC: is_degraded(result)
        DC-->>O: degraded or ok
        alt ICP ok
            O->>O: current_pose = result.pose
            O->>O: motion = previous_pose.motion_to(current_pose)
            O->>MP: update(motion, scan)
            O->>LM: add(points, pose) and prune(pose, timestamp)
        else ICP degraded
            O->>O: current_pose = guess, flag degraded
            Note over O,MP: no update(): MotionPredictor keeps the last good motion
        end
        O->>O: previous_pose = current_pose
        O->>K: is_keyframe(current_pose)
        K-->>O: yes or no
        opt moved > 2 m or turned > 30 deg
            O->>KF: apply(deskewed points)
            KF-->>O: cloud with ground
            O->>K: create(current_pose, cloud, result)
            K-->>O: Keyframe
            O-->>C: Keyframe (Format 2)
        end
    end
```

**How to read it.** Each column is one object; time goes down. A solid arrow `->>` is a method call, a dashed arrow `-->>` is the value it returns. `opt` is an `if` without `else`, `alt … else` is an `if … else`. `Note` is only a comment.

So, for each scan: `ScanSource` hands the scan to `Odometry`; while the `Initializer` is not ready the scan is only used to estimate gravity; then `MotionPredictor` guesses the motion, `Deskewer` corrects the points with it, `ScanFilter` cleans them, `Registration` aligns them with the `LocalMap`, `DegradationCheck` says if the result can be trusted, and `KeyframeSelector` decides if a keyframe goes to Axis C.
