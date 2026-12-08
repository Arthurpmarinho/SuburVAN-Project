#include "odometry/filtering/segment_ground.hpp"

#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>

namespace odometry {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

GroundSegmentation not_found(Eigen::Index n) {
  return {Plane{Eigen::Vector3d::Constant(kNaN), kNaN},
          std::vector<bool>(static_cast<std::size_t>(n), false)};
}
}  // namespace

GroundSegmentation segment_ground(const Points& points, const GroundOptions& options) {
  if (options.iterations < 1) {
    throw std::invalid_argument("iterations must be >= 1");
  }
  if (!(options.distance_tolerance > 0.0)) {
    throw std::invalid_argument("distance_tolerance must be > 0");
  }
  if (!(options.max_tilt_deg > 0.0 && options.max_tilt_deg <= 90.0)) {
    throw std::invalid_argument("max_tilt_deg must be in (0, 90]");
  }

  const Eigen::Index n = points.rows();
  if (n < 3) return not_found(n);

  // At 90 degrees every plane is allowed; cos(90 deg) is not exactly 0 in floating point,
  // so a perfectly vertical plane (n.z = 0) would be rejected by mistake.
  const double min_nz = options.max_tilt_deg >= 90.0 ? 0.0 : std::cos(options.max_tilt_deg * kPi / 180.0);
  std::mt19937 rng(options.seed);
  std::uniform_int_distribution<Eigen::Index> pick(0, n - 1);

  Plane best{Eigen::Vector3d::Constant(kNaN), kNaN};
  Eigen::Index best_count = 0;

  for (int it = 0; it < options.iterations; ++it) {
    const Eigen::Index a = pick(rng), b = pick(rng), c = pick(rng);
    if (a == b || a == c || b == c) continue;

    const Eigen::Vector3d pa = points.row(a).transpose();
    Eigen::Vector3d normal = (points.row(b).transpose() - pa).cross(points.row(c).transpose() - pa);
    const double norm = normal.norm();
    if (norm < 1e-9) continue;  // collinear points: no plane
    normal /= norm;
    if (normal.z() < 0.0) normal = -normal;
    if (normal.z() < min_nz) continue;  // too tilted: a wall, not the ground

    const double d = -normal.dot(pa);
    const Eigen::Index count =
        (((points * normal).array() + d).abs() <= options.distance_tolerance).count();
    if (count > best_count) {
      best_count = count;
      best = Plane{normal, d};
    }
  }

  if (best_count == 0) return not_found(n);

  GroundSegmentation result{best, std::vector<bool>(static_cast<std::size_t>(n), false)};
  const Eigen::ArrayXd dist = ((points * best.normal).array() + best.d).abs();
  for (Eigen::Index i = 0; i < n; ++i) {
    result.ground_mask[static_cast<std::size_t>(i)] = dist(i) <= options.distance_tolerance;
  }
  return result;
}

}  // namespace odometry
