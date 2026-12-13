#pragma once

#include <Eigen/Dense>
#include <cstdint>
#include <vector>

#include "odometry/datatypes/points.hpp"

namespace odometry {

/** @brief Plane n.p + d = 0, with a unit normal n pointing up (n.z >= 0). NaN when not found. */
struct Plane {
  Eigen::Vector3d normal;
  double d;
};

/** @brief Plane and one flag per input point (true = ground), same order as the input. */
struct GroundSegmentation {
  Plane plane;
  std::vector<bool> ground_mask;
};

/** @brief RANSAC settings for segment_ground. */
struct GroundOptions {
  int iterations = 100;
  double distance_tolerance = 0.15;  ///< m; a point closer than this to the plane is ground.
  double max_tilt_deg = 20.0;        ///< Max angle between the plane normal and the z axis.
  std::uint32_t seed = 42;           ///< Fixed seed: the same cloud gives the same result.
};

/**
 * @brief Finds the ground plane with RANSAC: tries random planes through 3 points, discards the
 *        ones tilted more than max_tilt_deg from horizontal, keeps the one with most points
 *        within distance_tolerance.
 * @note Points must be in the vehicle frame (z up). With fewer than 3 points, or when no
 *       acceptable plane is found, it does not throw: the plane is NaN and the mask all false.
 * @throws std::invalid_argument If iterations < 1, distance_tolerance <= 0 or max_tilt_deg is
 *         not in (0, 90].
 */
GroundSegmentation segment_ground(const Points& points, const GroundOptions& options = {});

}  // namespace odometry
