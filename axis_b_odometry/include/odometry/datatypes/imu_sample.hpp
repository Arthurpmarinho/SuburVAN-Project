#pragma once

#include <Eigen/Dense>
#include <cstdint>
#include <stdexcept>

namespace odometry {

/** @brief One IMU measurement in the vehicle frame (rad/s and m/s^2). */
class ImuSample {
 public:
  /** @throws std::invalid_argument If a vector has a non-finite value. */
  ImuSample(std::int64_t timestamp_ns, const Eigen::Vector3d& angular_velocity,
            const Eigen::Vector3d& linear_acceleration)
      : timestamp_ns_(timestamp_ns),
        angular_velocity_(angular_velocity),
        linear_acceleration_(linear_acceleration) {
    if (!angular_velocity_.allFinite()) {
      throw std::invalid_argument("angular_velocity must contain only finite values");
    }
    if (!linear_acceleration_.allFinite()) {
      throw std::invalid_argument("linear_acceleration must contain only finite values");
    }
  }

  std::int64_t timestamp_ns() const { return timestamp_ns_; }
  const Eigen::Vector3d& angular_velocity() const { return angular_velocity_; }
  const Eigen::Vector3d& linear_acceleration() const { return linear_acceleration_; }

 private:
  std::int64_t timestamp_ns_;
  Eigen::Vector3d angular_velocity_;
  Eigen::Vector3d linear_acceleration_;
};

}  // namespace odometry
