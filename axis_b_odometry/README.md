# Axis B: odometry

Answers one question: **how far has the vehicle moved since the previous scan?**

- **Input:** [Format 1](../docs/interfaces/format_1_fused_cloud.md), the fused cloud from Axis A at 10 Hz.
  Until Axis A delivers, we use public datasets (MathWorks/Udacity, KITTI).
- **Output:** [Format 2](../docs/interfaces/format_2_keyframe_poses.md), relative poses between
  consecutive scans plus keyframes and their clouds.
- **Out of scope:** drift correction. Axis B accumulates error and accepts it; Axis C corrects it.

## Pipeline

```
scan ─▶ filtering ─▶ ICP (seeded by motion model, adaptive threshold) ─▶ pose ─▶ keyframes ─▶ Format 2
        voxel 0.2 m        every scan at 10 Hz, not one in ten
        ROI 80 m
        ground / moving objects out
```

Key decision (from KISS-ICP): register **every** scan at 10 Hz. The motion between two scans is then
ten times smaller, so the constant-velocity guess is good even in turns.

## Layout

```
axis_b_odometry/
├── pyproject.toml          # package definition and dependencies
├── src/odometry/           # the library: small, pure, testable functions (no plotting)
│   ├── io.py               # read Format 1 / public datasets, write Format 2
│   ├── filtering.py        # voxel downsample, ROI crop, ground removal
│   ├── motion_model.py     # constant-velocity prediction of the next pose
│   ├── adaptive_threshold.py
│   ├── registration.py     # ICP
│   ├── keyframes.py        # keyframe selection
│   └── pipeline.py         # glues everything for one sequence
├── scripts/                # command-line entry points that use the library
├── notebooks/              # experiments and plots for learning
└── tests/                  # pytest tests, one file per module
```

Why `src/` is separate from `scripts/` and `notebooks/`: the library only computes, so every
function can be tested on its own, and scripts/notebooks only call it. No more "run steps 1 to 5
again to test one line".

## Setup

```bash
cd axis_b_odometry
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -e ".[dev,viz]"      # -e: editable, your code changes are picked up without reinstalling
pytest
```
