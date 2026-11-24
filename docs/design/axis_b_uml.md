# Axis B — UML

All UML diagrams of Axis B, from the most general to the most detailed:

1. **Overview**: one UML package per folder, with the classes and their public methods, and the arrows between them.
2. **Each package in detail**: attributes and methods of the classes of one folder.
3. **Complete diagram**: everything at once, still divided by folder.
4. **One scan, step by step**: the tracking states and the order in which the classes call each other.
5. **Changes after the design review** of 2026-11-14.
6. **Changes after reading the Axis A guide** (2026-11-24): C++17 and the real Format 1.

Design decisions are in [axis_b_architecture.md](axis_b_architecture.md); the non-UML diagrams are in [axis_b_diagrams.md](axis_b_diagrams.md).

> **Revised 2026-11-16.** The first version designed the blocks well but not the time and state between scans (first scan, degraded scans, dropped frames, gaps, a stopped van). Section 5 lists what changed and why.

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
        class ScanResult {
        }
        class TrackingStatus {
            <<enumeration>>
        }
        class KeyframeStatus {
            <<enumeration>>
        }
        class Pose {
            +identity()$ Pose
            +from_matrix(m)$ Pose
            +as_matrix() Matrix4d
            +translation() Vector3d
            +rotation() Matrix3d
            +compose(motion: Motion) Pose
            +motion_to(other: Pose) Motion
            +apply(points) Points
        }
        class Motion {
            +identity()$ Motion
            +from_matrix(m)$ Motion
            +as_matrix() Matrix4d
            +compose(other: Motion) Motion
            +inverse() Motion
            +scale(factor) Motion
            +apply(points) Points
            +apply_scaled(points, factors) Points
            +distance() float
            +angle() float
        }
        class NeighborSearch {
            <<interface>>
            +nearest(points, max_distance) NearestResult*
        }
    }
    namespace input {
        class ScanSource {
            <<interface>>
            +scans() Iterator~Scan~*
        }
        class AxisAScanAdapter {
            +to_scan(msg: scan_msgs/Scan) Scan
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
            +apply(points) Points
        }
    }
    namespace motion {
        class Initializer {
            +add(scan) None
            +ready() bool
            +initial_pose() Pose
        }
        class MotionPredictor {
            +predict(dt_ns) Motion
            +update(motion: Motion, duration_ns) None
        }
        class Deskewer {
            +deskew(scan, motion: Motion, duration_ns) Points
        }
    }
    namespace registration {
        class Registration {
            <<interface>>
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult*
            +reset() None*
        }
        class KissIcp {
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
            +reset() None
        }
        class AdaptiveThreshold {
            +value() float
            +update(guess, result) None
        }
        class DegradationCheck {
            +is_degraded(result) bool
            +enough_points(n) bool
        }
    }
    namespace local_map {
        class LocalMap {
            +add(points, pose: Pose, timestamp_ns) None
            +prune(pose: Pose, timestamp_ns) None
            +clear() None
            +nearest(points, max_distance) NearestResult
        }
    }
    namespace keyframes {
        class KeyframeSelector {
            +record(status: KeyframeStatus) None
            +is_keyframe(pose: Pose) bool
            +create(timestamp_ns, pose: Pose, cloud, fitness) Keyframe
            +reset() None
        }
        class KeyframeSink {
            <<interface>>
            +write(keyframe: Keyframe) None*
            +close() None*
        }
        class KeyframeFileWriter {
            +write(keyframe: Keyframe) None
            +close() None
        }
    }
    namespace pipeline {
        class Odometry {
            +process(scan) ScanResult
        }
        class TrackingState {
            +status() TrackingStatus
            +initialised() None
            +check_gap(dt_ns) TrackingStatus
            +update(degraded: bool) TrackingStatus
            +restart() None
            +seeded() None
        }
        class Config {
            +load(path)$ Config
        }
    }
    namespace ros_node {
        class OdometryNode {
        }
        class RosKeyframePublisher {
            +write(keyframe: Keyframe) None
            +close() None
        }
    }
    Scan o-- ImuSample
    Pose ..> Motion
    ScanSource <|.. AxisAScanAdapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    AxisAScanAdapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
    Odometry --> Config
    Odometry --> Calibration
    Odometry *-- TrackingState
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
    KeyframeSink <|.. KeyframeFileWriter
    KeyframeSink <|.. RosKeyframePublisher
    OdometryNode *-- Odometry
    OdometryNode *-- AxisAScanAdapter
    OdometryNode *-- RosKeyframePublisher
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

- Every package may use `datatypes` (those arrows are left out of the diagrams to keep them readable). `datatypes` uses nobody.
- No block package uses another block package. Only `pipeline` knows all of them and calls them in order.
- Nothing inside `src/odometry` imports ROS. `ros_node` lives outside the core (`axis_b_odometry/ros_node/`). It and the offline scripts are the only other places that use the blocks: they read with `input`, call `pipeline` and write with a `KeyframeSink`.
- **ICP and local map stay independent** (decided 2026-11-10): `KissIcp` only knows the `NeighborSearch` interface from `datatypes`; `LocalMap` implements it. `pipeline` passes the `LocalMap` as the `reference`. Swapping the map or the ICP does not touch the other.
- **Deciding and acting are separate** (2026-11-16): `DegradationCheck` and `TrackingState` only decide; `Odometry` acts on their answer (keeps or drops a pose, clears the map, seeds it). The decisions can be tested without running ICP.

| Package | Classes | Changes when… |
|---|---|---|
| `datatypes` | Scan, ImuSample, Pose, Motion, RegistrationResult, Keyframe, ScanResult, TrackingStatus, KeyframeStatus, NeighborSearch | the data contract changes (Format 1 or 2) |
| `input` | ScanSource, AxisAScanAdapter, LivoxRawReader, KittiReader, Calibration | the sensor or input format changes |
| `filtering` | ScanFilter (+ module functions) | point-cloud cleaning changes (also used by Axis D) |
| `motion` | Initializer, MotionPredictor, Deskewer | the motion model or the use of the IMU changes |
| `registration` | Registration, KissIcp, AdaptiveThreshold, DegradationCheck | the ICP is replaced or tuned |
| `local_map` | LocalMap | how the local map stores and forgets points changes |
| `keyframes` | KeyframeSelector, KeyframeSink, KeyframeFileWriter | the keyframe criterion or the Format 2 file changes |
| `pipeline` | Odometry, TrackingState, Config | the order of the blocks or the tracking rules change |
| `ros_node` (outside the core) | OdometryNode, RosKeyframePublisher | ROS or the topics change |

## 2. Each package in detail

Decision: **each block is its own class and owns its own state** (object-oriented design). The `Odometry` class only calls the blocks in order. To swap a block (for example another ICP), write a new class with the same methods; nothing else changes.

**Visibility (the sign before each attribute or method)**

| UML | Name | In C++ | Who may use it |
|---|---|---|---|
| `+` | public | `public:` | anyone |
| `-` | private | `private:` | only the class itself |
| `#` | protected | `protected:` | the class and its subclasses |

The compiler enforces visibility. No class uses `#` yet.

Other signs: `*` after a method = abstract (a pure virtual method, `virtual ... = 0`; each implementation writes it); `$` = static (called on the class, e.g. `Calibration::load(path)`); `~T~` = template argument, e.g. `vector~ImuSample~` is `std::vector<ImuSample>`; `<<enumeration>>` = a fixed list of named values (an `enum class`).

**Types (implementation language: C++17, decided 2026-11-24).** The diagrams use short names that map to C++ like this:

| In the diagrams | In C++ |
|---|---|
| `int`, `float`, `bool`, `str` | `int64_t`, `double`, `bool`, `std::string` |
| `Optional~T~` | `std::optional<T>` |
| `vector~T~`, `unordered_map`, `map~K, V~` | `std::vector<T>`, `std::unordered_map`, `std::map<K, V>` |
| `Matrix4d`, `Matrix3d`, `Vector3d` | `Eigen::Matrix4d`, `Eigen::Matrix3d`, `Eigen::Vector3d` |
| `Points` | N points in 3D: `Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>`, one point per row (decided 2026-11-24, in `datatypes/points.hpp`). `TimesNs` is `Eigen::Matrix<int64_t, Eigen::Dynamic, 1>` |
| `NearestResult` | the neighbours (`Points`) and their distances (`std::vector<double>`) |
| `KdTree` | a KD-tree library (for example nanoflann or the one in `small_gicp`), chosen when `LocalMap` is written |
| `Iterator~Scan~` | a `next()` method that returns `std::optional<Scan>` |
| `Path` | `std::filesystem::path` |

The classes in `datatypes` are plain structs or `const` classes; the blocks are classes with private state.

Rule used below: in `datatypes` everything is public (they are plain data, frozen dataclasses and enums). In the blocks, parameters and state are private and only the methods that `pipeline` calls are public.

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
        +points : Points
        +point_times_ns : vector~int64_t~
        +imu_samples : vector~ImuSample~
    }
    class ImuSample {
        +timestamp_ns : int
        +angular_velocity : Vector3d
        +linear_acceleration : Vector3d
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
        +cloud : Points
        +fitness : Optional~float~
        +status : KeyframeStatus
    }
    class ScanResult {
        +scan_id : int
        +timestamp_ns : int
        +tracking : TrackingStatus
        +pose : Optional~Pose~
        +degraded : bool
        +reset : bool
        +registration : Optional~RegistrationResult~
        +timings_ms : map~string, double~
        +keyframe : Optional~Keyframe~
    }
    class TrackingStatus {
        <<enumeration>>
        INITIALISING
        FIRST_SCAN
        TRACKING
        LOST
    }
    class KeyframeStatus {
        <<enumeration>>
        OK
        DEGRADED
        RESET
    }
    class Pose {
        -matrix : Matrix4d
        +identity()$ Pose
        +from_matrix(m)$ Pose
        +as_matrix() Matrix4d
        +translation() Vector3d
        +rotation() Matrix3d
        +compose(motion: Motion) Pose
        +motion_to(other: Pose) Motion
        +apply(points) Points
    }
    class Motion {
        -matrix : Matrix4d
        +identity()$ Motion
        +from_matrix(m)$ Motion
        +as_matrix() Matrix4d
        +compose(other: Motion) Motion
        +inverse() Motion
        +scale(factor) Motion
        +apply(points) Points
        +apply_scaled(points, factors) Points
        +distance() float
        +angle() float
    }
    class NeighborSearch {
        <<interface>>
        +nearest(points, max_distance) NearestResult*
    }
    Scan o-- ImuSample
    Pose ..> Motion
    ScanResult o-- Keyframe
    ScanResult --> TrackingStatus
    Keyframe --> KeyframeStatus
```

- `Scan` is built by the adapter from Format 1, with one timestamp per point. The adapter does all the cleaning once: points and IMU samples are already in the vehicle frame, IMU acceleration is in m/s² (the raw Livox IMU gives g, with the z axis flipped), and invalid points are dropped. No block after the adapter knows about sensor frames or units.
- **Times are integer nanoseconds everywhere**, and every time field says so in its name (`_ns`). A block that multiplies a time by a velocity converts to seconds at that line.
- `ScanResult` is what `Odometry.process()` returns for **every** scan: the pose, the tracking state at the end of the call, whether the scan was degraded or caused a reset, the ICP numbers, the time spent in each stage, and the keyframe when there is one. It is what KITTI evaluation and timing measurements read.
- `Keyframe` leaves for Axis C (Format 2). `fitness` is `None` for a keyframe made from a seeding scan (keyframe 0 and `RESET` keyframes), which has no ICP.

Units and frames:

| Field | Unit / frame |
|---|---|
| `Scan.timestamp_ns` | ns, start of the sweep |
| `Scan.points` | m, vehicle frame |
| `Scan.point_times_ns` | ns, relative to `timestamp_ns` |
| `ImuSample.angular_velocity` | rad/s, vehicle frame |
| `ImuSample.linear_acceleration` | m/s², vehicle frame |
| `Pose` (`RegistrationResult.pose`, `Keyframe.pose`, `ScanResult.pose`) | absolute, `T_map_vehicle`, see below |
| `Motion` (`MotionPredictor.predict()`, deskew) | relative, `T_prev_curr`, always together with its duration in ns |
| `Keyframe.timestamp_ns` | ns, start of the sweep |
| `Keyframe.cloud` | m, **vehicle frame** at `Keyframe.timestamp_ns` (deskewed, ground kept) |
| `Keyframe.status` | worst status since the previous keyframe: `RESET` > `DEGRADED` > `OK` |
| `ScanResult.tracking` | state at the **end** of the call (`LOST` lasts zero scans, so a reset shows as `reset = True`) |

**Pose convention (Format 2).** A pose is a 4×4 matrix `T_map_vehicle`: it takes a point measured by the van and gives the same point in the map, `p_map = T_map_vehicle · p_vehicle`. Example: van at x = 10 m facing +x, a wall 5 m ahead of it → `p_map = (15, 0, 0)`. This is the same as `poseAbs` in the MATLAB prototype. Metres, float64, rotation in the top-left 3×3 block, translation in the last column. The origin of the map is `Initializer.initial_pose()`.

**`Pose` and `Motion` (decided 2026-11-10).** Two classes instead of raw 4×4 arrays, to keep frame and order mistakes to a minimum. `Pose` is absolute (`T_map_vehicle`), `Motion` is relative (`T_prev_curr`). The types only combine in ways that make sense: `Pose.compose(Motion) → Pose`, `Pose.motion_to(Pose) → Motion`, `Motion.compose(Motion) → Motion`. There is no `Pose.compose(Pose)`, so adding two absolute poses is caught by the signature. Axis C still receives a plain 4×4 (`pose.as_matrix()`).

**Scaling a motion (2026-11-16).** A `Motion` only means something together with the time it took, so every block that stores or passes one also passes its duration in ns. `scale(factor)` stretches it in time (factor 2 = the same velocity for twice as long; used by the predictor). `apply_scaled(points, factors)` moves each point with its own factor in one call over all points (used by deskew; one loop in C++, no per-point Python-style overhead).

**Status of a keyframe = status of the link.** `Keyframe.status` describes the path from the previous keyframe to this one, not only this scan: a keyframe whose own ICP was good is `DEGRADED` if a scan between the two keyframes was degraded, and `RESET` if the map was reset in between. A `RESET` keyframe tells Axis C not to trust the link to the previous keyframe.

**`NeighborSearch.nearest(points, max_distance)`.** Returns, for each point, the nearest reference point and the distance to it. A point with no neighbour within `max_distance` gets the neighbour `NaN` and the distance `inf`, so the caller can mask it. An empty reference answers `inf` for every point.

> **Optimisation note.** `Pose` and `Motion` keep an Eigen 4×4 matrix inside (`Eigen::Isometry3d` is an option) and `apply()` / `apply_scaled()` work on all points at once, so the cost is a few calls per scan at 10 Hz. If profiling on the onboard computer shows this matters, the inside of the classes can change without changing their methods, so no other block changes.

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
    class AxisAScanAdapter {
        -calibration : Calibration
        +to_scan(msg: scan_msgs/Scan) Scan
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
    }
    class Calibration {
        +T_vehicle_lidar : Matrix4d
        +T_lidar_imu : Matrix4d
        +imu_accel_scale : float
        +load(path)$ Calibration
    }
    ScanSource <|.. AxisAScanAdapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    AxisAScanAdapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
```

Three sources, one interface. Everything after them only sees `Scan`.

- `AxisAScanAdapter` is the permanent one: it reads Format 1 as Axis A publishes it (`scan_msgs/Scan` on `/axis_a/scan`, see the table below). `to_scan()` converts one message (used by `OdometryNode` on the vehicle); `scans()` reads a rosbag offline (with `rosbag2_cpp`) and calls `to_scan()` for each message.
- `LivoxRawReader` is temporary, so B can be tested on our own recording before Axis A's node is validated. It follows `format_1_livox_conversion.md`: sort the packets by time, group them into 100 ms frames, drop the `(0, 0.463, 0)` placeholders, scale and rotate the IMU. Axis A now has a node that does this (`axis_a`); once it is validated, `LivoxRawReader` is removed.
- `KittiReader` reads the KITTI odometry `.bin` files, to measure accuracy against ground truth. **Every point time is zero**: KITTI odometry clouds are already motion-compensated, so deskew must not correct them again (the KISS-ICP KITTI loader also gives no point times). KITTI has no IMU.
- `Calibration` is the only class that knows the calibration file. The file is separate from the Axis B config, because the extrinsics belong to the van, not to B: Axis A measures them and A, B and D read them.
- **IMU samples per scan:** each `Scan` carries only the samples taken during its own sweep (`timestamp_ns` to `timestamp_ns + 100 ms`). The IMU is optional and not used in v1; when it is, `MotionPredictor.update()` receives the samples of the scan. No sample is stored in two scans.

**Format 1 as Axis A delivers it** (from `Axis_A_commandes_et_codes.pdf`, 2026-11-17, and the mid-term slides). Axis A publishes `scan_msgs/Scan` on `/axis_a/scan` at about 10 Hz (and the cloud alone on `/axis_a/cloud`):

| Field of `scan_msgs/Scan` | What Axis A puts there | What `AxisAScanAdapter` does |
|---|---|---|
| `header.stamp` | start of the 100 ms window | `Scan.timestamp_ns = sec * 1e9 + nanosec` |
| `cloud` fields `x`, `y`, `z` | `float32`, metres, frame `vehicle` (Axis A applies `extrinsic_R` / `extrinsic_t`, still the identity) | copies to `Scan.points`; applies `Calibration.T_vehicle_lidar` until Axis A's extrinsics are real |
| `cloud` field `t` | `float32`, **seconds** since the start of the scan | `point_times_ns = round(t * 1e9)`. `float32` resolves about 7 ns over 0.1 s, enough |
| `cloud`, invalid points | **not removed**: the Livox placeholder `(0, 0.463, 0)` is still there | drops them |
| `imu_samples` | raw `sensor_msgs/Imu` of the window: acceleration in **g**, z flipped, original stamps | converts to m/s² and the vehicle frame (`Calibration`) |
| a gap of more than 50 ms in the LiDAR packets | Axis A throws the scan being built away | none; B sees a time jump and `check_gap()` decides |

Open with Axis A: (1) the clock offset between LiDAR and IMU is still being validated; Axis A uses `imu_offset_ns` only to **choose** the samples of a window, but publishes them with their **original stamps**, so B cannot know the offset: Axis A should publish corrected stamps. (2) The calibration is still the identity. (3) The ROS 2 distribution: the Axis A guide uses Jazzy, the slides say Lyrical.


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
        -center : Vector3d
        +apply(points) Points
    }
```

Axis D reuses `ScanFilter` as it is. `apply()` runs the steps in order: min/max range around `center`, ground removal if `remove_ground`, voxel grid.

- **The steps are public module functions** of `filtering` (`crop_range(points, center, min_range, max_range)`, `segment_ground(points) → (plane, ground_mask)`, `voxel_downsample(points, voxel_size)`), and `ScanFilter` only composes them. Each function keeps its own tests, and `ScanFilter` is tested once for the order.
- **`center`** is the LiDAR position in the vehicle frame (translation of `Calibration.T_vehicle_lidar`). It is given once to the constructor, so `apply()` takes only points.
- **Ground is kept for ICP by default** (`icp_filter.remove_ground: false`, decided 2026-11-16, replaces the 2026-11-10 decision). The Livox sees about 25° vertically and is pitched 11° down: the ground is what constrains height, roll and pitch. Removal stays available in the config, to compare both on our data.
- `segment_ground` with fewer than 3 points does not raise: it returns a plane of `NaN` and a mask that is all `False`, so a nearly empty scan cannot crash the live node.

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
        -imu_buffer : vector~ImuSample~
        +add(scan) None
        +ready() bool
        +initial_pose() Pose
    }
    class MotionPredictor {
        -last_motion : Optional~Motion~
        -last_duration_ns : Optional~int~
        +predict(dt_ns) Motion
        +update(motion: Motion, duration_ns) None
    }
    class Deskewer {
        +deskew(scan, motion: Motion, duration_ns) Points
    }
```

- **`Initializer`** waits about 2 s with the van stopped and estimates roll and pitch from gravity. If the van never stops, after `max_wait_ns` it starts with roll = pitch = 0. **Without IMU samples it is ready after the first `add()`, and `initial_pose()` is the identity**, so on KITTI the first scan already seeds the map and no pose is lost.
- **`MotionPredictor` keeps no time** (decided 2026-11-16). It stores the last good `Motion` and the time it took. `predict(dt_ns)` returns `last_motion.scale(dt_ns / last_duration_ns)`, so a dropped frame (dt = 200 ms) gives twice the motion. It returns the identity before the first `update()` or when `dt_ns` is 0.
- **`Deskewer`** moves each point to the start of the sweep with `factor_i = point_times_ns[i] / duration_ns`, using `Motion.apply_scaled()`. `motion` and `duration_ns` together are a velocity, so this is right even when the interval between scans is not 100 ms. If the motion is the identity or `duration_ns` is 0, the points are returned unchanged.
- **Deskew to the start of the sweep.** All points of a scan are moved to `timestamp_ns`, the same instant as the scan's pose, so pose and cloud in a keyframe always match. KISS-ICP deskews to the end of the sweep; at 10 Hz the difference is a few cm, and consistency with `timestamp_ns` was preferred.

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
        +reset() None*
    }
    class KissIcp {
        -max_iterations : int
        -kernel : str
        -threshold : AdaptiveThreshold
        +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
        +reset() None
    }
    class AdaptiveThreshold {
        -initial_threshold : float
        -min_motion : float
        -max_range : float
        -recent_errors : list~float~
        +value() float
        +update(guess, result) None
    }
    class DegradationCheck {
        -min_inliers : int
        -max_residual : float
        -require_converged : bool
        +is_degraded(result) bool
        +enough_points(n) bool
    }
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
```

- **`AdaptiveThreshold` belongs to `KissIcp`.** It is still its own class in its own file, but only the ICP that needs it owns it. `Odometry` does not know it exists, and swapping the ICP takes the threshold with it. As in KISS-ICP, `value()` is the kernel scale σ (starts at `initial_threshold` = 2.0 m) and `KissIcp` searches for neighbours with `max_distance = 3 · σ`.
- **`reset()`** (2026-11-16): after a map reset the guess is the least reliable of the whole run, so `KissIcp.reset()` creates a new `AdaptiveThreshold` back at `initial_threshold`. Without this the threshold would stay tight and the ICP would fail again right after the reset.
- **Empty or poor reference:** if fewer than `min_inliers` points find a neighbour, `KissIcp` returns `pose = guess`, `inliers` as counted and `converged = False`.
- **One class decides "degraded".** `Registration` only measures (fitness, inliers, residual, iterations, converged). `DegradationCheck` compares those numbers with the limits from the config and decides: too few inliers, residual too high, or not converged (hit `max_iterations`). `enough_points(n)` uses the same `min_inliers` to say whether a scan has enough points to seed the map. `Odometry` only asks it, so the decision can be tested without running ICP.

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
        -voxels : unordered_map
        -tree : KdTree
        -tree_dirty : bool
        -voxel_size : float
        -max_points_per_voxel : int
        -max_distance : float
        -max_age_ns : int
        +add(points, pose: Pose, timestamp_ns) None
        +prune(pose: Pose, timestamp_ns) None
        +clear() None
        +nearest(points, max_distance) NearestResult
    }
```

Implements `NeighborSearch`. Two structures inside, each doing what it does well (decided 2026-11-16):

- **`voxels`** (a `dict` from voxel index to its points and its last-observed time) stores the map: voxels of 1.0 m with at most 20 points each (KISS-ICP values, in the config). This is the storage density of the map, not the 0.2 m voxel of the scan filter. `add()` moves the points to the map frame, inserts them, and **refreshes the last-observed time of every voxel a point falls in, even when the voxel is already full**.
- **`tree`** (a KD-tree over all stored points, for example nanoflann or the one in `small_gicp`) answers `nearest()` with the radius given by `max_distance`. `add()`, `prune()` and `clear()` only mark the tree as dirty; `nearest()` rebuilds it once when it is dirty. Building the tree is the expensive part, so it happens at most once per scan.
- **`prune()`** forgets voxels farther than `max_distance` (80 m) from the current pose, or **not observed for more than `max_age_ns`**. Age counts from the last observation, not from creation, so a van stopped at a light keeps its map, and only what was left behind gets old.
- **Degraded scans are never added.** The way out of a long failure is the reset in section 4 (`clear()`, then a new seed).
- Time per stage is measured from the first end-to-end run (`ScanResult.timings_ms`). Everything is behind `NeighborSearch`, so if it does not fit in 100 ms only the inside of `LocalMap` changes (for example, rebuilding the tree every k scans).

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
        -last_keyframe_pose : Optional~Pose~
        -worst_status : KeyframeStatus
        -next_id : int
        +record(status: KeyframeStatus) None
        +is_keyframe(pose: Pose) bool
        +create(timestamp_ns, pose: Pose, cloud, fitness) Keyframe
        +reset() None
    }
    class KeyframeSink {
        <<interface>>
        +write(keyframe: Keyframe) None*
        +close() None*
    }
    class KeyframeFileWriter {
        -out_dir : Path
        +write(keyframe: Keyframe) None
        +close() None
    }
    KeyframeSink <|.. KeyframeFileWriter
```

- `is_keyframe()` says yes when there is no keyframe yet (keyframe 0), or when the van moved more than `max_distance` (2 m) or turned more than `max_angle` (30°) since the last keyframe. Only then `pipeline` builds the keyframe cloud and calls `create()`, so the second filter pass runs once every ~2 m, not every scan.
- `record()` is called on every tracked scan and keeps the worst status seen since the last keyframe; `create()` puts it in the keyframe and goes back to `OK`. `reset()` forgets the last keyframe pose (so the next tracked scan is a keyframe) and records `RESET`.
- **Output mirrors input** (2026-11-16): `KeyframeSink` is the interface for "where keyframes go". `KeyframeFileWriter` writes them offline; `RosKeyframePublisher` (in `ros_node`) publishes them. `close()` ends the run (the file writer writes an end-of-run marker). `Odometry` never calls a sink: whoever runs it passes `ScanResult.keyframe` on. The file layout is to be agreed with Axis C (proposal: one `.npz` per keyframe plus a `keyframes.csv` index).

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
        -tracking : TrackingState
        -current_pose : Pose
        -last_good_pose : Optional~Pose~
        -last_good_timestamp_ns : Optional~int~
        -previous_timestamp_ns : Optional~int~
        -icp_filter : ScanFilter
        -keyframe_filter : ScanFilter
        -scan_id : int
        +Odometry(config: Config, calibration: Calibration)
        +process(scan) ScanResult
    }
    class TrackingState {
        -status : TrackingStatus
        -degraded_in_a_row : int
        -max_degraded_scans : int
        -max_dt_ns : int
        +status() TrackingStatus
        +initialised() None
        +check_gap(dt_ns) TrackingStatus
        +update(degraded: bool) TrackingStatus
        +restart() None
        +seeded() None
    }
    class Config {
        +input : dict
        +icp_filter : dict
        +keyframe_filter : dict
        +initializer : dict
        +tracking : dict
        +registration : dict
        +degradation : dict
        +local_map : dict
        +keyframes : dict
        +output : dict
        +load(path)$ Config
    }
    Odometry --> Config
    Odometry *-- TrackingState
```

- `Odometry` only calls the blocks in the order of section 4 and keeps the pose and the time. It receives `Calibration` to give `center` to both filters.
- **`Odometry` is the only owner of time** (2026-11-16). It keeps `previous_timestamp_ns` and computes `dt_ns` once per scan, good or degraded (`dt_ns = 0` on the very first scan; a negative `dt_ns` raises `ValueError`). It passes `dt_ns` to the blocks that need it; none of them stores time, so none can miss a scan.
- **Motion for the predictor** (2026-11-16, replaces the 2026-11-10 rule). `Odometry` keeps the last pose measured by a good ICP (or by seeding) and its time. After each good ICP it calls `MotionPredictor.update(last_good_pose.motion_to(current_pose), timestamp − last_good_timestamp)`. Both ends are measured poses, so the correction jump that follows degraded scans (whose poses were only predicted) never enters the predictor, and no good scan is wasted.
- **Two `ScanFilter` objects** (2026-11-10): `icp_filter` (crop, voxel 0.2 m, ground kept by default) feeds the ICP every scan; `keyframe_filter` (crop and voxel, ground kept, its own voxel size) builds `Keyframe.cloud` for Axis C.
- **`TrackingState` only decides; `Odometry` acts** (2026-11-16). States and transitions are in section 4.1. `max_degraded_scans` (5) and `max_dt` (1 s) come from the config.
- **`Config`** reads the Axis B config file once. All thresholds come from it, so they can change without touching the code. Starting values:

| Section | Key | Start value |
|---|---|---|
| `input` | `source`, `path` | `kitti` / `rosbag` / `livox_raw`, path |
| `icp_filter` | `min_range`, `max_range`, `remove_ground`, `voxel_size` | tune, 80 m, **false**, 0.2 m |
| `keyframe_filter` | `min_range`, `max_range`, `remove_ground`, `voxel_size` | tune, 80 m, false, tune |
| `initializer` | `min_still_time`, `max_wait` | 2 s, tune |
| `tracking` | `max_degraded_scans`, `max_dt` | 5, 1 s |
| `registration` | `max_iterations`, `kernel`, `initial_threshold`, `min_motion` | tune, Geman-McClure, 2.0 m, 0.1 m |
| `degradation` | `min_inliers`, `max_residual`, `require_converged` | tune, tune, true |
| `local_map` | `voxel_size`, `max_points_per_voxel`, `max_distance`, `max_age` | 1.0 m, 20, 80 m, tune |
| `keyframes` | `max_distance`, `max_angle` | 2 m, 30° |
| `output` | `out_dir` | path |

`center` is not in this file: it comes from the calibration file (`Calibration.T_vehicle_lidar`), which Axis A owns. `AdaptiveThreshold.max_range` is `icp_filter.max_range`.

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
        -adapter : AxisAScanAdapter
        -publisher : RosKeyframePublisher
        -on_cloud(msg) None
    }
    class RosKeyframePublisher {
        -topic : str
        +write(keyframe: Keyframe) None
        +close() None
    }
    OdometryNode *-- RosKeyframePublisher
```

`OdometryNode` subscribes to the Format 1 topic (`/axis_a/scan`), turns each message into a `Scan` with `AxisAScanAdapter.to_scan()`, calls `Odometry.process()`, and passes `result.keyframe` (when there is one) to `RosKeyframePublisher`, which implements `KeyframeSink`. The Format 2 message type is to be agreed with Axis C. This folder is the only one that includes `rclcpp` and `scan_msgs`.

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
            +points : Points
            +point_times_ns : vector~int64_t~
            +imu_samples : vector~ImuSample~
        }
        class ImuSample {
            +timestamp_ns : int
            +angular_velocity : Vector3d
            +linear_acceleration : Vector3d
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
            +cloud : Points
            +fitness : Optional~float~
            +status : KeyframeStatus
        }
        class ScanResult {
            +scan_id : int
            +timestamp_ns : int
            +tracking : TrackingStatus
            +pose : Optional~Pose~
            +degraded : bool
            +reset : bool
            +registration : Optional~RegistrationResult~
            +timings_ms : map~string, double~
            +keyframe : Optional~Keyframe~
        }
        class TrackingStatus {
            <<enumeration>>
            INITIALISING
            FIRST_SCAN
            TRACKING
            LOST
        }
        class KeyframeStatus {
            <<enumeration>>
            OK
            DEGRADED
            RESET
        }
        class Pose {
            -matrix : Matrix4d
            +identity()$ Pose
            +from_matrix(m)$ Pose
            +as_matrix() Matrix4d
            +translation() Vector3d
            +rotation() Matrix3d
            +compose(motion: Motion) Pose
            +motion_to(other: Pose) Motion
            +apply(points) Points
        }
        class Motion {
            -matrix : Matrix4d
            +identity()$ Motion
            +from_matrix(m)$ Motion
            +as_matrix() Matrix4d
            +compose(other: Motion) Motion
            +inverse() Motion
            +scale(factor) Motion
            +apply(points) Points
            +apply_scaled(points, factors) Points
            +distance() float
            +angle() float
        }
        class NeighborSearch {
            <<interface>>
            +nearest(points, max_distance) NearestResult*
        }
    }
    namespace input {
        class ScanSource {
            <<interface>>
            +scans() Iterator~Scan~*
        }
        class AxisAScanAdapter {
            -calibration : Calibration
            +to_scan(msg: scan_msgs/Scan) Scan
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
        }
        class Calibration {
            +T_vehicle_lidar : Matrix4d
            +T_lidar_imu : Matrix4d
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
            -center : Vector3d
            +apply(points) Points
        }
    }
    namespace motion {
        class Initializer {
            -min_still_time_ns : int
            -max_wait_ns : int
            -imu_buffer : vector~ImuSample~
            +add(scan) None
            +ready() bool
            +initial_pose() Pose
        }
        class MotionPredictor {
            -last_motion : Optional~Motion~
            -last_duration_ns : Optional~int~
            +predict(dt_ns) Motion
            +update(motion: Motion, duration_ns) None
        }
        class Deskewer {
            +deskew(scan, motion: Motion, duration_ns) Points
        }
    }
    namespace registration {
        class Registration {
            <<interface>>
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult*
            +reset() None*
        }
        class KissIcp {
            -max_iterations : int
            -kernel : str
            -threshold : AdaptiveThreshold
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
            +reset() None
        }
        class AdaptiveThreshold {
            -initial_threshold : float
            -min_motion : float
            -max_range : float
            -recent_errors : list~float~
            +value() float
            +update(guess, result) None
        }
        class DegradationCheck {
            -min_inliers : int
            -max_residual : float
            -require_converged : bool
            +is_degraded(result) bool
            +enough_points(n) bool
        }
    }
    namespace local_map {
        class LocalMap {
            -voxels : unordered_map
            -tree : KdTree
            -tree_dirty : bool
            -voxel_size : float
            -max_points_per_voxel : int
            -max_distance : float
            -max_age_ns : int
            +add(points, pose: Pose, timestamp_ns) None
            +prune(pose: Pose, timestamp_ns) None
            +clear() None
            +nearest(points, max_distance) NearestResult
        }
    }
    namespace keyframes {
        class KeyframeSelector {
            -max_distance : float
            -max_angle : float
            -last_keyframe_pose : Optional~Pose~
            -worst_status : KeyframeStatus
            -next_id : int
            +record(status: KeyframeStatus) None
            +is_keyframe(pose: Pose) bool
            +create(timestamp_ns, pose: Pose, cloud, fitness) Keyframe
            +reset() None
        }
        class KeyframeSink {
            <<interface>>
            +write(keyframe: Keyframe) None*
            +close() None*
        }
        class KeyframeFileWriter {
            -out_dir : Path
            +write(keyframe: Keyframe) None
            +close() None
        }
    }
    namespace pipeline {
        class Odometry {
            -config : Config
            -tracking : TrackingState
            -current_pose : Pose
            -last_good_pose : Optional~Pose~
            -last_good_timestamp_ns : Optional~int~
            -previous_timestamp_ns : Optional~int~
            -icp_filter : ScanFilter
            -keyframe_filter : ScanFilter
            -scan_id : int
            +process(scan) ScanResult
        }
        class TrackingState {
            -status : TrackingStatus
            -degraded_in_a_row : int
            -max_degraded_scans : int
            -max_dt_ns : int
            +status() TrackingStatus
            +initialised() None
            +check_gap(dt_ns) TrackingStatus
            +update(degraded: bool) TrackingStatus
            +restart() None
            +seeded() None
        }
        class Config {
            +input : dict
            +icp_filter : dict
            +keyframe_filter : dict
            +initializer : dict
            +tracking : dict
            +registration : dict
            +degradation : dict
            +local_map : dict
            +keyframes : dict
            +output : dict
            +load(path)$ Config
        }
    }
    namespace ros_node {
        class OdometryNode {
            -odometry : Odometry
            -adapter : AxisAScanAdapter
            -publisher : RosKeyframePublisher
            -on_cloud(msg) None
        }
        class RosKeyframePublisher {
            -topic : str
            +write(keyframe: Keyframe) None
            +close() None
        }
    }
    Scan o-- ImuSample
    Pose ..> Motion
    ScanResult o-- Keyframe
    ScanSource <|.. AxisAScanAdapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    AxisAScanAdapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
    Odometry --> Config
    Odometry --> Calibration
    Odometry *-- TrackingState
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
    KeyframeSink <|.. KeyframeFileWriter
    KeyframeSink <|.. RosKeyframePublisher
    OdometryNode *-- Odometry
    OdometryNode *-- AxisAScanAdapter
    OdometryNode *-- RosKeyframePublisher
```

## 4. One scan, step by step

### 4.1 Tracking states (UML state diagram)

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
stateDiagram-v2
    [*] --> INITIALISING
    INITIALISING --> FIRST_SCAN : initialised()
    FIRST_SCAN --> FIRST_SCAN : too few points to seed
    FIRST_SCAN --> TRACKING : seeded()
    TRACKING --> TRACKING : update(degraded) below the limit
    TRACKING --> LOST : check_gap(dt_ns) with dt over max_dt
    TRACKING --> LOST : update(degraded) for the 5th time in a row
    LOST --> FIRST_SCAN : restart()
```

- `INITIALISING`: scans only feed the `Initializer`. When it is ready (immediately without IMU), `initialised()`.
- `FIRST_SCAN`: no ICP. The scan is added to the map at the predicted pose and becomes keyframe 0 (or a `RESET` keyframe). This is **the only way the map is ever seeded**, at start and after `LOST`. A scan with fewer than `min_inliers` points does not seed (`DegradationCheck.enough_points()`), and the next scan tries again.
- `TRACKING`: normal ICP. `check_gap()` before the ICP, `update(degraded)` after it. `seeded()` and every good scan reset the count of degraded scans in a row.
- `LOST`: after a gap longer than `max_dt` (1 s) or 5 degraded scans in a row. It lasts zero scans: in the same call `Odometry` clears the map, resets the ICP threshold and the keyframe selector, calls `restart()`, and the same scan seeds the new map.
- **Reset pose.** The new map is seeded at the pose predicted with constant velocity, even after a long gap (decided 2026-11-16: a van rarely stops exactly during a sensor dropout). That pose is only an extrapolation, which is why the next keyframe is `RESET` and Axis C must not trust its link to the previous keyframe. The `MotionPredictor` is not cleared: the last good velocity is still the best guess.

### 4.2 One call of `process(scan)` (UML sequence)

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
    participant O as Odometry
    participant TS as TrackingState
    participant I as Initializer
    participant MP as MotionPredictor
    participant DS as Deskewer
    participant F as ScanFilter (ICP)
    participant R as Registration
    participant DC as DegradationCheck
    participant LM as LocalMap
    participant K as KeyframeSelector
    participant KF as ScanFilter (keyframe)
    Note over O: dt_ns = scan.timestamp_ns - previous_timestamp_ns (0 on the first scan)
    opt TS.status() == INITIALISING
        O->>I: add(scan)
        opt I.ready()
            O->>O: current_pose = I.initial_pose()
            O->>TS: initialised()
        end
    end
    opt TS.status() != INITIALISING
        O->>MP: predict(dt_ns)
        MP-->>O: motion
        O->>O: guess = current_pose.compose(motion)
        O->>DS: deskew(scan, motion, dt_ns)
        DS-->>O: points (vehicle frame, sweep start)
        O->>F: apply(points)
        F-->>O: filtered
        opt TS.status() == TRACKING
            O->>TS: check_gap(dt_ns)
            TS-->>O: TRACKING or LOST
            opt still TRACKING
                O->>R: register(filtered, local map, guess)
                R-->>O: result
                O->>DC: is_degraded(result)
                DC-->>O: degraded
                O->>TS: update(degraded)
                TS-->>O: TRACKING or LOST
                alt ICP ok
                    O->>O: current_pose = result.pose
                    opt last_good_pose exists
                        O->>MP: update(last_good_pose.motion_to(current_pose), t - last_good_t)
                    end
                    O->>O: last_good_pose, last_good_t = current_pose, t
                    O->>LM: add(filtered, current_pose, t) then prune(current_pose, t)
                    O->>K: record(OK)
                else ICP degraded
                    O->>O: current_pose = guess
                    O->>K: record(DEGRADED)
                end
            end
        end
        opt TS.status() == LOST
            Note over O,K: gap over max_dt, or 5 degraded in a row
            O->>O: current_pose = guess
            O->>LM: clear()
            O->>R: reset()
            O->>K: reset()
            O->>TS: restart()
        end
        opt TS.status() == FIRST_SCAN
            O->>DC: enough_points(len(filtered))
            DC-->>O: yes or no
            O->>O: current_pose = guess
            opt enough points
                Note over O,LM: no ICP: this scan seeds the map
                O->>LM: add(filtered, current_pose, t)
                O->>O: last_good_pose, last_good_t = current_pose, t
                O->>TS: seeded()
            end
        end
        opt TS.status() == TRACKING and K.is_keyframe(current_pose)
            O->>KF: apply(points)
            KF-->>O: cloud (ground kept, vehicle frame)
            O->>K: create(t, current_pose, cloud, fitness or None)
            K-->>O: Keyframe
        end
    end
    Note over O: previous_timestamp_ns = t, on every scan
    Note over O: return ScanResult (pose, tracking, degraded, reset, timings, keyframe or None)
```

**How to read it.** Each column is one object; time goes down. A solid arrow `->>` is a method call, a dashed arrow `-->>` is the value it returns. `opt` is an `if` without `else`, `alt … else` is an `if … else`. `Note` is only a comment. `t` is `scan.timestamp_ns`.

The `opt` blocks are checked **one after the other in the same call**, and each one reads the state that the previous one may have changed. That is how one scan can go through several states:

- The scan that makes the `Initializer` ready also seeds the map (`INITIALISING` → `FIRST_SCAN` → `TRACKING`), so KITTI gives one pose per scan.
- A scan that ends in `LOST` is reset and immediately seeds the new map (`TRACKING` → `LOST` → `FIRST_SCAN` → `TRACKING`).

Some cases, step by step:

- **Dropped frame** (dt = 200 ms): `predict()` returns twice the last motion, deskew uses `factor = point_time / 200 ms`, so both stay right.
- **One degraded scan:** the pose stays at the guess, the map and the predictor are not touched, the next keyframe is `DEGRADED`. On the next good scan, the predictor is updated from the last good pose over 200 ms, so the correction jump does not enter it.
- **Gap of 2.9 s:** `check_gap()` gives `LOST`; no ICP; reset at the extrapolated pose; `RESET` keyframe.
- **Van stopped:** the same voxels are observed every scan, so nothing gets old and nothing is pruned; no keyframe because the van does not move.

The caller (offline script or `OdometryNode`) passes `ScanResult.keyframe` to a `KeyframeSink`; `Odometry` never writes files or publishes.

## 5. Changes after the design review (2026-11-16)

The design was reviewed on 2026-11-14 by a defender, an attacker and a neutral jury; the fixes were then checked by an independent reviewer. The 9 packages, the dependency rule, `Pose`/`Motion`, the integer-ns times, the input interface, the ICP interface and the two filters were kept.

| Finding | Fix | Where |
|---|---|---|
| Local map never seeded; no way back after degraded scans | `TrackingState` with `FIRST_SCAN` and `LOST`; the reset clears the map and the ICP threshold | 2.5, 2.8, 4 |
| Time handling in the predictor and deskew | `Motion` always with its duration; `Odometry` sole owner of time; predictor updated between two measured poses | 2.1, 2.4, 2.8 |
| `process()` returned only `Optional[Keyframe]` | `ScanResult` for every scan | 2.1 |
| Format 2 in three versions; status hid degraded scans | One convention in 2.1; keyframe status = worst since previous keyframe; cloud in vehicle frame | 2.1, 2.7 |
| No output side | `KeyframeSink`, `KeyframeFileWriter`, `RosKeyframePublisher` | 2.7, 2.9 |
| `nearest()` had no radius; map voxel unspecified; `dict` vs KD-tree | `nearest(points, max_distance)`; voxel 1.0 m / 20 points; voxel map + lazy KD-tree | 2.1, 2.6 |
| Voxel "age" undefined | Age = time since last observation | 2.6 |
| Ground removal contradiction | Ground kept for ICP by default | 2.3 |
| `KittiReader` + deskew would correct KITTI twice | Zero point times on KITTI | 2.2 |
| `converged` ignored | `DegradationCheck.require_converged` | 2.5 |
| Filter steps as private methods; `center` with no source | Public module functions; `center` from `Calibration` in the constructor | 2.3 |
| Start-up not specified | `dt_ns = 0` on the first scan; `Initializer` ready at once without IMU; same scan seeds | 2.4, 4 |

**Implementation order: a thin end-to-end slice on KITTI first** (decided 2026-11-16), so the risky parts (ICP, local map, the 100 ms budget) are measured early:

1. `Pose` and `Motion` (incl. `scale`, `apply_scaled`) with tests.
2. `KittiReader` and a minimal `ScanFilter` (crop + voxel).
3. `LocalMap` and `KissIcp` with a fixed threshold.
4. `MotionPredictor`, `TrackingState`, `Odometry` returning `ScanResult`.
5. Run one KITTI sequence end to end; compare with the ground truth and with the `kiss-icp` package; read `timings_ms`.
6. Then complete each block: `AdaptiveThreshold`, `DegradationCheck`, `Deskewer` on our Livox data, `KeyframeSelector` + `KeyframeFileWriter`, `Initializer` with IMU, `segment_ground`, `AxisAScanAdapter` / `LivoxRawReader`, `OdometryNode`.

**Still open with other axes:** Axis C — poses of every scan or keyframes only, the `RESET` status, the Format 2 file and message type. Axis A — whether A already removes the van body from the cloud (affects `min_range` / `center`), and the IMU in Format 1 (later).

## 6. Changes after reading the Axis A guide (2026-11-24)

| Finding | Change | Where |
|---|---|---|
| The team's constraint is C++17 (the slides) and the decision of 2026-11-24 is to implement Axis B in C++17 | Visibility table and type table in C++; `ndarray` notation replaced by `Matrix4d`, `Points`, `NearestResult`; `cKDTree` replaced by a KD-tree library; the Python datatypes become the executable specification | 2, 2.1, 2.6 |
| Axis A publishes `scan_msgs/Scan`, not a bare `PointCloud2` | `PointCloud2Adapter` renamed `AxisAScanAdapter`; Format 1 table with what Axis A really sends | 2.2 |
| Axis A still leaves invalid points, raw IMU in g and an identity calibration | The adapter drops, converts and calibrates, as already planned | 2.2 |
| The recordings are 5 segments with gaps of 14 to 44 s, at about 12 m/s (45 km/h), about 63 000 points per scan | `max_dt_ns` = 1 s resets the map at each segment; at 12 m/s a keyframe (2 m) comes about every 2 scans; Axis C gets no link between segments (`RESET`) | 4 |
| The team's prototype uses small_gicp (GICP), 0.5 to 60 m, voxel 25 cm | `Registration` is an interface, so GICP is one more implementation; these numbers are config values | 2.3, 2.5 |
