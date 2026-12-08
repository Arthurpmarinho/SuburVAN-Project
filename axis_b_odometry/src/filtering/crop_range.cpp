#include "odometry/filtering/crop_range.hpp"

#include <stdexcept>
#include <string>
#include <vector>

namespace odometry {

Points crop_range(const Points& points, const Eigen::Vector3d& center, double min_range,
                  double max_range) {
  if (!(max_range > 0.0)) {
    throw std::invalid_argument("max_range must be positive, got " + std::to_string(max_range));
  }
  if (!(min_range >= 0.0)) {
    throw std::invalid_argument("min_range cannot be negative, got " +
                                std::to_string(min_range));
  }
  if (min_range >= max_range) {
    throw std::invalid_argument("min_range (" + std::to_string(min_range) +
                                ") must be smaller than max_range (" +
                                std::to_string(max_range) + ")");
  }

  const double min_sq = min_range * min_range;
  const double max_sq = max_range * max_range;
  std::vector<Eigen::Index> kept;
  kept.reserve(static_cast<std::size_t>(points.rows()));
  for (Eigen::Index i = 0; i < points.rows(); ++i) {
    const double d_sq = (points.row(i) - center.transpose()).squaredNorm();
    if (d_sq >= min_sq && d_sq <= max_sq) kept.push_back(i);
  }
  Points out(static_cast<Eigen::Index>(kept.size()), 3);
  for (std::size_t k = 0; k < kept.size(); ++k) {
    out.row(static_cast<Eigen::Index>(k)) = points.row(kept[k]);
  }
  return out;
}

}  // namespace odometry
