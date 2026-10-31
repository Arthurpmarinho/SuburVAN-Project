# SuburVAN-Project

Localise the SuburVAN shuttle on a closed circuit with **< 5 cm** error, using LiDAR (and GPS while mapping).

The work is split in two phases and four axes. The full rationale is in
[`docs/proposal/work_split_four_axes.pdf`](docs/proposal/work_split_four_axes.pdf).

- **Phase 1, mapping:** offline, once per circuit, no time limit per frame.
- **Phase 2, localisation:** online at 10 Hz on the vehicle, 100 ms per scan.

## Repository layout

| Folder | Axis | Responsibility |
|---|---|---|
| [`axis_a_sensors/`](axis_a_sensors/) | A, sensors and data | Sync and calibrate the LiDARs, fuse them into one cloud, record reference datasets |
| [`axis_b_odometry/`](axis_b_odometry/) | B, odometry | Filter each scan and estimate the motion between consecutive scans with ICP |
| [`axis_c_mapping/`](axis_c_mapping/) | C, map and loop closure | Scan Context, pose graph with GPS factors, global map |
| [`axis_d_localization/`](axis_d_localization/) | D, localisation and tests | Scan-to-map ICP, relocalisation, accuracy and timing report |
| [`docs/interfaces/`](docs/interfaces/) | all | The three data contracts between axes (Format 1, 2, 3) |
| [`docs/`](docs/) | all | Proposal and references |
| `data/` | all | Local datasets, **ignored by git** (see [`data/README.md`](data/README.md)) |

```
A ──Format 1──▶ B ──Format 2──▶ C ──Format 3──▶ D
```

Each axis only depends on the formats it reads and writes, never on another axis's code.
If you need to change a format, change its file in `docs/interfaces/` in the same pull request.

## How we work with git

- `main` is always in a working state. Nobody commits to it directly; everything goes through a pull request.
- Create one short-lived branch per task, prefixed with your axis, from an up-to-date `main`:

  ```bash
  git switch main
  git pull
  git switch -c b/voxel-filter
  ```

  Prefixes: `a/`, `b/`, `c/`, `d/`, and `docs/` for shared documentation.
- Commit messages: short, present tense, axis first. Examples: `B: add voxel filter`, `docs: define Format 2`.
- Open a pull request to `main` when the task is done, and merge after review.
- Never commit datasets, bags or `.mat` files. Put them in `data/`, which git ignores.
