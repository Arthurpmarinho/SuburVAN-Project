#pragma once

#include <Eigen/Dense>

#include "odometry/datatypes/motion.hpp"
#include "odometry/datatypes/points.hpp"

namespace odometry {

// Absolute pose T_map_vehicle: p_map = T_map_vehicle * p_vehicle.
// Pose and Motion are two classes so that frame and order mistakes do not compile:
// Pose::compose takes a Motion, and there is no Pose::compose(Pose).
class Pose {
 public:
  // Throws std::invalid_argument if `matrix` is not a valid rigid transform.
  explicit Pose(const Eigen::Matrix4d& matrix);

  static Pose identity();
  static Pose from_matrix(const Eigen::Matrix4d& matrix);

  Eigen::Matrix4d as_matrix() const { return matrix_; }
  Eigen::Vector3d translation() const { return matrix_.topRightCorner<3, 1>(); }
  Eigen::Matrix3d rotation() const { return matrix_.topLeftCorner<3, 3>(); }

  // Moves points from the vehicle frame to the map frame.
  Points apply(const Points& points) const;

  // The pose after moving by `motion` (seen from the vehicle): this * motion.
  Pose compose(const Motion& motion) const;

  // The motion that takes this pose to `other`, seen from the vehicle at this pose:
  // M = inverse(this) * other. Like a subtraction: other - this = motion.
  Motion motion_to(const Pose& other) const;

 private:
  Eigen::Matrix4d matrix_;
};

}  // namespace odometry
