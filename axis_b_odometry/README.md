# Axis B: LiDAR odometry (C++17)

C++17 code of Axis B. Axis B estimates how the van moved since the previous scan by aligning each
LiDAR scan to a small map of the last metres (ICP). It reads the scans of Axis A (Format 1) and
sends keyframes with their poses to Axis C (Format 2).

Documentation, in `docs/design/`:

- [`axis_b_architecture.md`](../docs/design/axis_b_architecture.md): the idea, the pipeline, the
  design decisions, and the status of each package and class (what is done and tested, what is missing).
- [`axis_b_uml.md`](../docs/design/axis_b_uml.md): the UML diagrams (packages, classes, states, sequence).

Status on 2026-12-12 (branch `axis-b-update`): `datatypes` and `filtering` done, `input` and
`local_map` in progress, the other packages not started. 153 tests, 152 pass, 1 disabled on purpose.
Details in the status tables of `axis_b_architecture.md`.

## Folder layout

One folder per UML package. Headers (`.hpp`, the public part) are in `include/`, code (`.cpp`) in `src/`, tests in `tests/`.

```
axis_b_odometry/
├── CMakeLists.txt
├── include/odometry/<package>/*.hpp   # what other packages may use
├── src/<package>/*.cpp                # implementation
└── tests/<package>/test_*.cpp         # GoogleTest tests, one file per class
```

The core library (`odometry`) does not depend on ROS. Only `ros_node` (not written yet) will.

## Build and test

Tested on Ubuntu (also works in WSL). You need CMake 3.16+, a C++17 compiler, Eigen 3.3+ and GoogleTest:

```bash
sudo apt install build-essential cmake libeigen3-dev libgtest-dev
```

From the `axis_b_odometry/` folder:

```bash
cmake -S . -B build                 # configure (once)
cmake --build build -j              # compile the library and the tests
cd build && ctest --output-on-failure
```

Useful variants:

```bash
./build/odometry_tests --gtest_filter='ScanFilter*'   # run only some tests
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug          # debug build (default is Release)
```

When you add a `.cpp` file or a test file, add it to `CMakeLists.txt` (`add_library` or `add_executable(odometry_tests ...)`).

## Code style

- Code, comments and docs in English.
- Comments in Doxygen style (`/** @brief ... */`), only in the `.hpp` files.
- Names must explain the code. Comment only what a name cannot say: units and frames,
  preconditions, thrown exceptions, and the reason for a non-obvious choice.
- Use `@param` and `@return` only when the name and the type are not enough; use `@throws` for
  every exception a function can raise. Enum values use `///<`.
- Every new class comes with its test file. A package is Done only when all its classes have tests and they pass.
