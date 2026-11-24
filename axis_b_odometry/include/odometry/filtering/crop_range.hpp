#pragma once

#include <Eigen/Dense>

#include "odometry/datatypes/points.hpp"

namespace odometry {

// Keeps the points whose distance to `center` is between min_range and max_range
// (both inclusive), in their original order.
//
// `center` is the LiDAR position in the vehicle frame: in that frame the origin is not the
// sensor, so the distance must be measured from the sensor.
//  - max_range (80 m in our pipeline): far points are noisy, and a small angle error
//    becomes a large position error far away.
//  - min_range (a few metres): very close points usually hit the vehicle itself, which
//    moves with the sensor and would tell ICP that "nothing moved".
//
// Throws std::invalid_argument if max_range <= 0, min_range < 0 or min_range >= max_range.
Points crop_range(const Points& points, const Eigen::Vector3d& center, double min_range,
                  double max_range);

}  // namespace odometry
