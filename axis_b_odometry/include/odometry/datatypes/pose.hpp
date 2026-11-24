#pragma once

#include <Eigen/Dense>

#include "odometry/datatypes/motion.hpp"
#include "odometry/datatypes/points.hpp"

namespace odometry {

/**
 * @brief Absolute pose T_map_vehicle, so that p_map = T_map_vehicle * p_vehicle.
 * @note Pose and Motion are separate types: there is no Pose::compose(Pose).
 */
class Pose {
 public:
  /** @throws std::invalid_argument If `matrix` is not a rigid transform. */
  explicit Pose(const Eigen::Matrix4d& matrix);

  static Pose identity();
  static Pose from_matrix(const Eigen::Matrix4d& matrix);

  Eigen::Matrix4d as_matrix() const { return matrix_; }
  Eigen::Vector3d translation() const { return matrix_.topRightCorner<3, 1>(); }
  Eigen::Matrix3d rotation() const { return matrix_.topLeftCorner<3, 3>(); }

  /** @brief Moves points from the vehicle frame to the map frame. */
  Points apply(const Points& points) const;

  /** @brief The pose after moving by `motion`: this * motion. */
  Pose compose(const Motion& motion) const;

  /** @brief The motion that takes this pose to `other`: inverse(this) * other. */
  Motion motion_to(const Pose& other) const;

 private:
  Eigen::Matrix4d matrix_;
};

}  // namespace odometry
