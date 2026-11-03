# data/

Local datasets live here. **Everything in this folder except this README is ignored by git**,
because the files are large (hundreds of MB) and git keeps every version forever.

Suggested layout:

```
data/
├── mathworks_udacity/   # public dataset used for the first prototypes
├── kitti/               # public dataset, optional
└── suburvan/            # recordings from Axis A, once available
```

## Public datasets

- MathWorks / Udacity drive segment (LiDAR HDL-32E 10 Hz, IMU, GPS):
  https://github.com/mathworks/udacity-self-driving-data-subset (folder `drive_segment_11_18_16`)
- KITTI Odometry: https://www.cvlibs.net/datasets/kitti/eval_odometry.php
