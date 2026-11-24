#pragma once

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>

#include "odometry/datatypes/pose.hpp"

namespace odometry {

/** @brief What the ICP returns: the pose it found and how good the alignment was. */
class RegistrationResult {
 public:
  /** @throws std::invalid_argument If fitness is outside [0, 1], residual is negative or
   *          not finite, or a count is negative. */
  RegistrationResult(Pose pose, double fitness, std::int64_t inliers, double residual,
                     std::int64_t iterations, bool converged)
      : pose_(std::move(pose)),
        fitness_(fitness),
        inliers_(inliers),
        residual_(residual),
        iterations_(iterations),
        converged_(converged) {
    if (!(fitness_ >= 0.0 && fitness_ <= 1.0)) {  // also false for NaN
      throw std::invalid_argument("fitness must be in [0, 1]");
    }
    if (inliers_ < 0) throw std::invalid_argument("inliers must be a non-negative integer");
    if (!(std::isfinite(residual_) && residual_ >= 0.0)) {
      throw std::invalid_argument("residual must be a finite number >= 0");
    }
    if (iterations_ < 0) {
      throw std::invalid_argument("iterations must be a non-negative integer");
    }
  }

  const Pose& pose() const { return pose_; }
  double fitness() const { return fitness_; }
  std::int64_t inliers() const { return inliers_; }
  double residual() const { return residual_; }
  std::int64_t iterations() const { return iterations_; }
  bool converged() const { return converged_; }

 private:
  Pose pose_;
  double fitness_;
  std::int64_t inliers_;
  double residual_;
  std::int64_t iterations_;
  bool converged_;
};

}  // namespace odometry
