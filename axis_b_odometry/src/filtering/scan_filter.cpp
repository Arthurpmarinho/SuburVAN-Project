#include "odometry/filtering/scan_filter.hpp"

#include <stdexcept>
#include <string>

#include "odometry/filtering/crop_range.hpp"
#include "odometry/filtering/segment_ground.hpp"
#include "odometry/filtering/voxel_downsample.hpp"

namespace odometry {

ScanFilter::ScanFilter(double min_range, double max_range, bool remove_ground,
                       double voxel_size, const Eigen::Vector3d& center)
    : min_range_(min_range),
      max_range_(max_range),
      remove_ground_(remove_ground),
      voxel_size_(voxel_size),
      center_(center) {
  if (!(min_range >= 0.0)) {
    throw std::invalid_argument("min_range must be >= 0, got " + std::to_string(min_range));
  }
  if (!(max_range > 0.0)) {
    throw std::invalid_argument("max_range must be > 0, got " + std::to_string(max_range));
  }
  if (!(min_range < max_range)) {
    throw std::invalid_argument("min_range must be < max_range, got " +
                                std::to_string(min_range) + " >= " + std::to_string(max_range));
  }
  if (!(voxel_size > 0.0)) {
    throw std::invalid_argument("voxel_size must be > 0, got " + std::to_string(voxel_size));
  }
  if (!center.allFinite()) {
    throw std::invalid_argument("center must be finite (no NaN or inf)");
  }
}

Points ScanFilter::apply(const Points& points) const {
  const Points cropped = crop_range(points, center_, min_range_, max_range_);
  if (!remove_ground_) return voxel_downsample(cropped, voxel_size_);

  const GroundSegmentation ground = segment_ground(cropped);
  Eigen::Index non_ground = 0;
  for (bool g : ground.ground_mask) non_ground += g ? 0 : 1;
  Points kept(non_ground, 3);
  Eigen::Index k = 0;
  for (Eigen::Index i = 0; i < cropped.rows(); ++i) {
    if (!ground.ground_mask[static_cast<std::size_t>(i)]) kept.row(k++) = cropped.row(i);
  }
  return voxel_downsample(kept, voxel_size_);
}

}