#pragma once

#include <Eigen/Dense>

#include "odometry/datatypes/points.hpp"

namespace odometry {

/**
 * @brief Keeps the points between min_range and max_range (inclusive) from `center`, in order.
 * @param center LiDAR position in the vehicle frame (the vehicle origin is not the sensor).
 * @note min_range removes points on the vehicle itself; max_range removes noisy far points.
 * @throws std::invalid_argument If max_range <= 0, min_range < 0 or min_range >= max_range.
 */
Points crop_range(const Points& points, const Eigen::Vector3d& center, double min_range,
                  double max_range);

}  // namespace odometry
