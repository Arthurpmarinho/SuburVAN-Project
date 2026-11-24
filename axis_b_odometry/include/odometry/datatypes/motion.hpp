#pragma once

#include <Eigen/Dense>

#include "odometry/datatypes/points.hpp"

namespace odometry {

/**
 * @brief Relative motion T_prev_curr between two instants.
 * @note A Motion only means something together with the time it took, so blocks that
 *       store or pass one also pass its duration in ns.
 */
class Motion {
 public:
  /** @throws std::invalid_argument If `matrix` is not a rigid transform. */
  explicit Motion(const Eigen::Matrix4d& matrix);

  static Motion identity();
  static Motion from_matrix(const Eigen::Matrix4d& matrix);

  Eigen::Matrix4d as_matrix() const { return matrix_; }

  /** @brief this * other: first `other`, then `this`. */
  Motion compose(const Motion& other) const;
  Motion inverse() const;

  /**
   * @brief Stretches the motion in time at constant velocity.
   * @param factor 2 = same velocity for twice as long, 0 = identity, -1 = inverse.
   * @throws std::invalid_argument If `factor` is not finite.
   */
  Motion scale(double factor) const;

  Points apply(const Points& points) const;

  /**
   * @brief Moves point i by scale(factors[i]).
   * @throws std::invalid_argument If there is not one factor per point.
   */
  Points apply_scaled(const Points& points, const Eigen::VectorXd& factors) const;

  /** @return Metres travelled. */
  double distance() const;
  /** @return Rotation angle in radians, in [0, pi]. */
  double angle() const;

 private:
  Eigen::Matrix4d matrix_;
};

}  // namespace odometry
