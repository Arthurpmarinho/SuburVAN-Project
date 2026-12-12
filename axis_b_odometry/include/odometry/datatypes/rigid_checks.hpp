#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>
#include <string>

namespace odometry::detail {

/**
 * @brief Checks that a 4x4 matrix is a rigid transform.
 * @note The 3x3 block must be a rotation (R^T R = I, det R = +1) because
 *       Motion::inverse() uses R^T as the inverse of R.
 * @throws std::invalid_argument If a value is not finite, the last row is not
 *         [0, 0, 0, 1], or the 3x3 block is not a rotation.
 */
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

}  // namespace odometry::detail
