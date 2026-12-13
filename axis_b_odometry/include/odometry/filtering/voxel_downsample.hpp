#pragma once

#include "odometry/datatypes/points.hpp"

namespace odometry {

/**
 * @brief Replaces the points that fall in the same cubic voxel by their mean.
 * @return One point per occupied voxel, sorted by voxel index.
 * @throws std::invalid_argument If voxel_size <= 0.
 */
Points voxel_downsample(const Points& points, double voxel_size);

}  // namespace odometry
