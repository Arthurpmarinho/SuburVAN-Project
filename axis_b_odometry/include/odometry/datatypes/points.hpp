#pragma once

#include <Eigen/Dense>
#include <cstdint>

namespace odometry {

// N points in 3D, one point per row (x, y, z), in metres.
using Points = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;

// One time per point, in integer nanoseconds.
using TimesNs = Eigen::Matrix<std::int64_t, Eigen::Dynamic, 1>;

}  // namespace odometry
