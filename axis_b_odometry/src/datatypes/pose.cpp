#include "odometry/datatypes/pose.hpp"

#include "odometry/datatypes/rigid_checks.hpp"

namespace odometry {

Pose::Pose(const Eigen::Matrix4d& matrix) : matrix_(matrix) {
  detail::check_rigid(matrix_, "Pose");
}

Pose Pose::identity() { return Pose(Eigen::Matrix4d::Identity()); }

Pose Pose::from_matrix(const Eigen::Matrix4d& matrix) { return Pose(matrix); }

Points Pose::apply(const Points& points) const {
  const Eigen::Matrix3d r = matrix_.topLeftCorner<3, 3>();
  const Eigen::RowVector3d t = matrix_.topRightCorner<3, 1>().transpose();
  Points out = points * r.transpose();
  out.rowwise() += t;
  return out;
}

Pose Pose::compose(const Motion& motion) const { return Pose(matrix_ * motion.as_matrix()); }

Motion Pose::motion_to(const Pose& other) const {
  // Solving  this * M = other  for M gives  M = inverse(this) * other.
  // inverse(this) with the rigid-body trick (no general matrix inverse): R^T, -R^T t.
  const Eigen::Matrix3d r = matrix_.topLeftCorner<3, 3>();
  const Eigen::Vector3d t = matrix_.topRightCorner<3, 1>();
  Eigen::Matrix4d inv_this = Eigen::Matrix4d::Identity();
  inv_this.topLeftCorner<3, 3>() = r.transpose();
  inv_this.topRightCorner<3, 1>() = -r.transpose() * t;
  return Motion(inv_this * other.matrix_);
}

}  // namespace odometry
