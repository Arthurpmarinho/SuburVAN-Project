#pragma once

#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

#include "odometry/datatypes/imu_sample.hpp"
#include "odometry/datatypes/points.hpp"

namespace odometry {

// One LiDAR sweep (about 100 ms), built by the input adapter from Format 1.
//  - timestamp_ns: start of the sweep, in ns
//  - points: metres, vehicle frame
//  - point_times_ns: ns, relative to timestamp_ns, one per point
//  - imu_samples: only the samples taken during this sweep
// The Scan owns copies of its data and has no setters, so nobody can change it afterwards
// (and it never freezes an array that belongs to the caller).
class Scan {
 public:
  // Throws std::invalid_argument if a point is not finite or the times do not match the points.
  Scan(std::int64_t timestamp_ns, Points points, TimesNs point_times_ns,
       std::vector<ImuSample> imu_samples)
      : timestamp_ns_(timestamp_ns),
        points_(std::move(points)),
        point_times_ns_(std::move(point_times_ns)),
        imu_samples_(std::move(imu_samples)) {
    if (!points_.allFinite()) {
      throw std::invalid_argument("points must contain only finite values");
    }
    if (point_times_ns_.size() != points_.rows()) {
      throw std::invalid_argument("point_times_ns must have one value per point");
    }
  }

  std::int64_t timestamp_ns() const { return timestamp_ns_; }
  const Points& points() const { return points_; }
  const TimesNs& point_times_ns() const { return point_times_ns_; }
  const std::vector<ImuSample>& imu_samples() const { return imu_samples_; }

 private:
  std::int64_t timestamp_ns_;
  Points points_;
  TimesNs point_times_ns_;
  std::vector<ImuSample> imu_samples_;
};

}  // namespace odometry
