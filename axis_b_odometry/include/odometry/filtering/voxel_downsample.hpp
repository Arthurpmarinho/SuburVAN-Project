#pragma once

#include "odometry/datatypes/points.hpp"

namespace odometry {

// Replaces all the points that fall in the same cubic voxel by their mean.
// The voxel of a point is floor(point / voxel_size) (floor, not truncation, so negative
// coordinates are not squeezed into voxel 0). The output is sorted by voxel index.
//
// Throws std::invalid_argument if voxel_size <= 0.
Points voxel_downsample(const Points& points, double voxel_size);

}  // namespace odometry
