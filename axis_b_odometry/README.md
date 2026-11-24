# Axis B: odometry (C++17)

Core of Axis B, written in C++17 with Eigen, following `docs/design/axis_b_uml.md`.
The core does not depend on ROS; the ROS node will live in its own folder later.

## Layout

One folder per package of the UML:

| Folder | What is in it | Status |
|---|---|---|
| `include/odometry/datatypes/`, `src/datatypes/` | `Pose`, `Motion`, `Scan`, `ImuSample`, `RegistrationResult`, `Keyframe`, `ScanResult`, `TrackingStatus`, `KeyframeStatus`, `NeighborSearch` | **closed** (2026-11-24): all 10 classes of the package, 81 tests |
| `include/odometry/filtering/`, `src/filtering/` | `crop_range`, `voxel_downsample` | done, tested |
| `segment_ground`, `ScanFilter` | RANSAC ground plane, the class that composes the filters | not yet |
| `input`, `motion`, `registration`, `local_map`, `keyframes`, `pipeline` | | not yet |

Types used in the UML are mapped to C++ in section 2 of the UML document. `Points` is an
`Eigen::Matrix<double, Dynamic, 3, RowMajor>` (one point per row).

## Build and test

Needs CMake 3.16+, Eigen 3.3+ and GoogleTest (on Ubuntu: `sudo apt install cmake libeigen3-dev libgtest-dev`).

```
cmake -S . -B build
cmake --build build -j
cd build && ctest --output-on-failure
```

## What changed from the Python version

The classes were ported from the Python prototype (branch `axis-b-uml-update`) and its tests. On the way:

- `Pose` and `Motion` now reject a matrix that is not a rotation (R^T R = I, det = +1). The Python
  version accepted any 4x4 with last row `[0, 0, 0, 1]`, and `inverse()` was wrong for a scaled matrix.
- `Scan`, `Keyframe` and `ImuSample` own copies of their data and have no setters. The Python version
  made the caller's own array read-only, and left the arrays of `ImuSample` editable.
- Added from the UML: `Motion::scale`, `Motion::apply_scaled`, `ScanResult`, `NeighborSearch`.
- `crop_range` takes a `center` (the LiDAR position), as the UML says.

## Code style

- Comments in English, in Doxygen style (`/** @brief ... */`), only in the `.hpp` files.
- Names must explain the code. Comment only what a name cannot say: units and frames,
  preconditions, thrown exceptions, and the reason for a non-obvious choice.
- Use `@param` and `@return` only when the name and the type are not enough; use `@throws` for every
  exception a function can raise. Enum values use `///<`.
