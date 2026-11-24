#pragma once

#include <Eigen/Dense>

#include "odometry/datatypes/points.hpp"

namespace odometry {

// Relative motion T_prev_curr: how the vehicle moved between two instants.
// A Motion only means something together with the time it took, so every block that stores
// or passes one also passes its duration in ns (see docs/design/axis_b_uml.md, section 2.1).
class Motion {
 public:
  // Throws std::invalid_argument if `matrix` is not a valid rigid transform.
  explicit Motion(const Eigen::Matrix4d& matrix);

  static Motion identity();
  static Motion from_matrix(const Eigen::Matrix4d& matrix);

  Eigen::Matrix4d as_matrix() const { return matrix_; }

  // this * other: first `other`, then `this`.
  Motion compose(const Motion& other) const;
  Motion inverse() const;

  // Stretches the motion in time. factor 2 = the same velocity for twice as long,
  // factor 0 = identity, factor -1 = the inverse. Done on the screw motion (log, multiply,
  // exp), so a curve stays a curve: scale(0.5).compose(scale(0.5)) gives back the motion.
  Motion scale(double factor) const;

  // Moves every point by `matrix`.
  Points apply(const Points& points) const;
  // Moves point i by scale(factors[i]). Same result as calling scale() for each point, but
  // the logarithm is computed once.
  Points apply_scaled(const Points& points, const Eigen::VectorXd& factors) const;

  // Metres travelled (length of the translation).
  double distance() const;
  // Rotation angle in radians, in [0, pi].
  double angle() const;

 private:
  Eigen::Matrix4d matrix_;
};

}  // namespace odometry
