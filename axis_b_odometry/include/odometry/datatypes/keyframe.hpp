#pragma once

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>

#include "odometry/datatypes/keyframe_status.hpp"
#include "odometry/datatypes/points.hpp"
#include "odometry/datatypes/pose.hpp"

namespace odometry {

// What leaves for Axis C (Format 2).
//  - cloud: metres, vehicle frame at timestamp_ns (deskewed, ground kept)
//  - fitness: empty for a keyframe made from a seeding scan (it has no ICP)
class Keyframe {
 public:
  // Throws std::invalid_argument for a negative id, a non-finite cloud or a fitness
  // outside [0, 1].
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
