#include "odometry/datatypes/motion.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "odometry/datatypes/rigid_checks.hpp"

namespace odometry {

namespace {

Eigen::Matrix3d skew(const Eigen::Vector3d& w) {
  Eigen::Matrix3d m;
  m << 0.0, -w.z(), w.y(),
       w.z(), 0.0, -w.x(),
      -w.y(), w.x(), 0.0;
  return m;
}

// The screw motion of a rigid transform: rotation vector w and the vector v such that
// the transform is exp(w, v). Scaling (w, v) by s and applying exp gives a motion that
// is s times as long with the same velocity.
struct Twist {
  Eigen::Vector3d axis;  // unit rotation axis
  double theta;          // rotation angle, in [0, pi]
  Eigen::Vector3d v;
};

Twist log_of(const Eigen::Matrix4d& m) {
  const Eigen::Matrix3d r = m.topLeftCorner<3, 3>();
  const Eigen::Vector3d t = m.topRightCorner<3, 1>();
  const Eigen::AngleAxisd aa(r);
  Twist tw;
  tw.theta = aa.angle();
  tw.axis = aa.axis();
  const Eigen::Matrix3d wx = skew(tw.axis * tw.theta);
  Eigen::Matrix3d v_inv = Eigen::Matrix3d::Identity() - 0.5 * wx;
  if (tw.theta > 1e-6) {
    const double th = tw.theta;
    const double k = (1.0 - th * std::sin(th) / (2.0 * (1.0 - std::cos(th)))) / (th * th);
    v_inv += k * wx * wx;
  } else {
    v_inv += (1.0 / 12.0) * wx * wx;  // limit of k when theta -> 0
  }
  tw.v = v_inv * t;
  return tw;
}

Eigen::Matrix4d exp_of(const Twist& tw, double s) {
  const double phi = std::fabs(s) * tw.theta;  // rotation angle after scaling
  const Eigen::Matrix3d wx = skew(tw.axis * (s * tw.theta));
  Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();
  if (tw.theta > 1e-12) rot = Eigen::AngleAxisd(s * tw.theta, tw.axis).toRotationMatrix();
  Eigen::Matrix3d v_mat = Eigen::Matrix3d::Identity();
  if (phi > 1e-6) {
    v_mat += ((1.0 - std::cos(phi)) / (phi * phi)) * wx +
             ((phi - std::sin(phi)) / (phi * phi * phi)) * wx * wx;
  } else {
    v_mat += 0.5 * wx + (1.0 / 6.0) * wx * wx;  // limit when phi -> 0
  }
  Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
  out.topLeftCorner<3, 3>() = rot;
  out.topRightCorner<3, 1>() = v_mat * (s * tw.v);
  return out;
}

Points transform(const Eigen::Matrix4d& m, const Points& points) {
  const Eigen::Matrix3d r = m.topLeftCorner<3, 3>();
  const Eigen::RowVector3d t = m.topRightCorner<3, 1>().transpose();
  Points out = points * r.transpose();
  out.rowwise() += t;
  return out;
}

}  // namespace

Motion::Motion(const Eigen::Matrix4d& matrix) : matrix_(matrix) {
  detail::check_rigid(matrix_, "Motion");
}

Motion Motion::identity() { return Motion(Eigen::Matrix4d::Identity()); }

Motion Motion::from_matrix(const Eigen::Matrix4d& matrix) { return Motion(matrix); }

Motion Motion::compose(const Motion& other) const { return Motion(matrix_ * other.matrix_); }

Motion Motion::inverse() const {
  // p' = R p + t  =>  p = R^T p' - R^T t, so R_inv = R^T and t_inv = -R^T t.
  const Eigen::Matrix3d r = matrix_.topLeftCorner<3, 3>();
  const Eigen::Vector3d t = matrix_.topRightCorner<3, 1>();
  Eigen::Matrix4d inv = Eigen::Matrix4d::Identity();
  inv.topLeftCorner<3, 3>() = r.transpose();
  inv.topRightCorner<3, 1>() = -r.transpose() * t;
  return Motion(inv);
}

Motion Motion::scale(double factor) const {
  if (!std::isfinite(factor)) throw std::invalid_argument("factor must be finite");
  return Motion(exp_of(log_of(matrix_), factor));
}

Points Motion::apply(const Points& points) const { return transform(matrix_, points); }

Points Motion::apply_scaled(const Points& points, const Eigen::VectorXd& factors) const {
  if (factors.size() != points.rows()) {
    throw std::invalid_argument("factors must have one value per point");
  }
  const Twist tw = log_of(matrix_);
  Points out(points.rows(), 3);
  for (Eigen::Index i = 0; i < points.rows(); ++i) {
    const Eigen::Matrix4d m = exp_of(tw, factors(i));
    out.row(i) = (m.topLeftCorner<3, 3>() * points.row(i).transpose() +
                  m.topRightCorner<3, 1>())
                     .transpose();
  }
  return out;
}

double Motion::distance() const { return matrix_.topRightCorner<3, 1>().norm(); }

double Motion::angle() const {
  const double cos_angle = (matrix_.topLeftCorner<3, 3>().trace() - 1.0) / 2.0;
  return std::acos(std::max(-1.0, std::min(1.0, cos_angle)));
}

}  // namespace odometry
