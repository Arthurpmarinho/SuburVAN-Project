#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>
#include <string>

namespace odometry::detail {

// Checks that `m` is a valid rigid transform: finite, last row [0, 0, 0, 1], and a real
// rotation in the top-left 3x3 block (R^T R = I and det R = +1).
//
// Why check the rotation: Motion::inverse() uses R^T as the inverse of R, which is only
// true for a rotation. A scaled or sheared matrix would give a wrong inverse without any
// warning.
inline void check_rigid(const Eigen::Matrix4d& m, const std::string& who) {
  constexpr double kTol = 1e-6;
  if (!m.allFinite()) {
    throw std::invalid_argument(who + ": matrix must contain only finite values");
  }
  Eigen::RowVector4d expected_last(0.0, 0.0, 0.0, 1.0);
  if ((m.row(3) - expected_last).cwiseAbs().maxCoeff() > 1e-8) {
    throw std::invalid_argument(who + ": last row of matrix must be [0, 0, 0, 1]");
  }
  const Eigen::Matrix3d r = m.topLeftCorner<3, 3>();
  const bool orthonormal =
      (r.transpose() * r - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() <= kTol;
  if (!orthonormal || std::abs(r.determinant() - 1.0) > kTol) {
    throw std::invalid_argument(who + ": top-left 3x3 block must be a rotation");
  }
}

inline void check_points(const Eigen::Index cols, const std::string& who) {
  if (cols != 3) {
    throw std::invalid_argument(who + ": points must have shape (N, 3)");
  }
}

}  // namespace odometry::detail
