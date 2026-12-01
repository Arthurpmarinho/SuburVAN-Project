#include "odometry/filtering/scan_filter.hpp"

#include <stdexcept>
#include <string>

#include "odometry/filtering/crop_range.hpp"
#include "odometry/filtering/voxel_downsample.hpp"

namespace odometry {

ScanFilter::ScanFilter(double min_range, double max_range, bool remove_ground,
                       double voxel_size, const Eigen::Vector3d& center)
    : min_range_(min_range),
      max_range_(max_range),
      remove_ground_(remove_ground),
      voxel_size_(voxel_size),
      center_(center) {
  if (min_range < 0.0) {
    throw std::invalid_argument("min_range must be >= 0, got " + std::to_string(min_range));
  }
  if (max_range <= 0.0) {
    throw std::invalid_argument("max_range must be > 0, got " + std::to_string(max_range));
  }
  if (min_range >= max_range) {
    throw std::invalid_argument("min_range must be < max_range, got " +
                                std::to_string(min_range) + " >= " + std::to_string(max_range));
  }
  if (voxel_size <= 0.0) {
    throw std::invalid_argument("voxel_size must be > 0, got " + std::to_string(voxel_size));
  }
  if (remove_ground) {
    throw std::invalid_argument("remove_ground is not implemented yet");
  }
}

Points ScanFilter::apply(const Points& points) const {
  const Points cropped = crop_range(points, center_, min_range_, max_range_);
  return voxel_downsample(cropped, voxel_size_);
}

}