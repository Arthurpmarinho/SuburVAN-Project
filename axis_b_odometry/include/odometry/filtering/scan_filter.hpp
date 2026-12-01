#pragma once

#include <Eigen/Dense>

#include "odometry/datatypes/points.hpp"

namespace odometry {

/**
 * @brief Cleans one scan before ICP or before a keyframe: range crop, then ground removal
 *        if enabled, then voxel grid. Composes the functions of the filtering package.
 * @note The parameters come from the config once and never change; to filter with other
 *       values, build another ScanFilter (Odometry has two: icp_filter and keyframe_filter).
 */
class ScanFilter {
 public:
  /**
   * @param center LiDAR position in the vehicle frame (translation of
   *        Calibration::T_vehicle_lidar); ranges are measured from it.
   * @throws std::invalid_argument If min_range < 0, max_range <= 0, min_range >= max_range
   *         or voxel_size <= 0.
   * @throws std::invalid_argument If remove_ground is true: segment_ground is not
   *         implemented yet.
   */
  ScanFilter(double min_range, double max_range, bool remove_ground, double voxel_size,
             const Eigen::Vector3d& center);

  /** @brief Returns the filtered copy of `points`; the input is not changed. */
  Points apply(const Points& points) const;

 private:
  const double min_range_;
  const double max_range_;
  const bool remove_ground_;
  const double voxel_size_;
  const Eigen::Vector3d center_;
};

}  // namespace odometry