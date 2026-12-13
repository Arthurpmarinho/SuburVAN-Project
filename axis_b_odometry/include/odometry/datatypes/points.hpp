#pragma once

#include <Eigen/Dense>
#include <cstdint>

namespace odometry {

/** @brief N points in 3D, one point (x, y, z) per row, in metres. */
using Points = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;

/** @brief One time per point, in integer nanoseconds. */
using TimesNs = Eigen::Matrix<std::int64_t, Eigen::Dynamic, 1>;

}  // namespace odometry
