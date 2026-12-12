#pragma once

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>

#include "odometry/datatypes/keyframe_status.hpp"
#include "odometry/datatypes/points.hpp"
#include "odometry/datatypes/pose.hpp"

namespace odometry {

/**
 * @brief What leaves for Axis C (Format 2).
 * @note cloud is in the vehicle frame at timestamp_ns (deskewed, ground kept). fitness is
 *       empty for a keyframe made from a seeding scan, which has no ICP.
 */
class Keyframe {
 public:
  /** @throws std::invalid_argument If id is negative, the cloud is not finite, or fitness
   *          is outside [0, 1]. */
  Keyframe(std::int64_t id, std::int64_t timestamp_ns, Pose pose, Points cloud,
           KeyframeStatus status, std::optional<double> fitness = std::nullopt)
      : id_(id),
        timestamp_ns_(timestamp_ns),
        pose_(std::move(pose)),
        cloud_(std::move(cloud)),
        status_(status),
        fitness_(fitness) {
    if (id_ < 0) throw std::invalid_argument("id must be a non-negative integer");
    if (!cloud_.allFinite()) {
      throw std::invalid_argument("cloud must contain only finite values");
    }
    if (fitness_ && !(*fitness_ >= 0.0 && *fitness_ <= 1.0)) {
      throw std::invalid_argument("fitness must be empty or in [0, 1]");
    }
  }

  std::int64_t id() const { return id_; }
  std::int64_t timestamp_ns() const { return timestamp_ns_; }
  const Pose& pose() const { return pose_; }
  const Points& cloud() const { return cloud_; }
  KeyframeStatus status() const { return status_; }
  const std::optional<double>& fitness() const { return fitness_; }

 private:
  std::int64_t id_;
  std::int64_t timestamp_ns_;
  Pose pose_;
  Points cloud_;
  KeyframeStatus status_;
  std::optional<double> fitness_;
};

}  // namespace odometry
