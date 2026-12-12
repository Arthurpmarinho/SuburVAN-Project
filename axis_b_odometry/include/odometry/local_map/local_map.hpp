#pragma once

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "odometry/datatypes/neighbor_search.hpp"
#include "odometry/datatypes/points.hpp"
#include "odometry/datatypes/pose.hpp"

namespace odometry {

/**
 * @brief The points seen near the vehicle, in the map frame, stored in voxels. ICP asks it
 *        for the nearest map point of each scan point. Odometry decides what to add; the
 *        LocalMap only stores and forgets.
 */
class LocalMap : public NeighborSearch {
 public:
  /**
   * @param voxel_size Side of a voxel, in metres (1.0 in the config).
   * @param max_points_per_voxel A voxel that already has this many points accepts no more.
   * @param max_distance Prune forgets voxels farther than this from the vehicle, in metres.
   * @param max_age_ns Prune forgets voxels not observed for longer than this.
   * @throws std::invalid_argument If voxel_size <= 0, max_points_per_voxel < 1,
   *         max_distance <= 0 or max_age_ns <= 0.
   */
  LocalMap(double voxel_size, int max_points_per_voxel, double max_distance,
           std::int64_t max_age_ns);

  /**
   * @brief Moves the points (vehicle frame) to the map frame with `pose` and inserts them.
   * @note A full voxel takes no new point, but its last-observed time is still updated.
   */
  void add(const Points& points, const Pose& pose, std::int64_t timestamp_ns);

  /** @brief Forgets the voxels farther than max_distance from `pose`, or not seen for max_age_ns. */
  void prune(const Pose& pose, std::int64_t timestamp_ns);

  /** @brief Forgets everything. */
  void clear();

  /** @brief See NeighborSearch. The map is not changed. */
  NearestResult nearest(const Points& points, double max_distance) const override;

 private:
  /** @brief Address of a voxel: how many voxels from the origin, in x, y and z. */
  using VoxelKey = std::array<std::int64_t, 3>;

  /** @brief Turns a VoxelKey into a number, so it can be used as a dictionary key. */
  struct KeyHash {
    std::size_t operator()(const VoxelKey& key) const {
      std::size_t h = 1469598103934665603ULL;
      for (std::int64_t v : key) {
        h ^= static_cast<std::size_t>(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
      }
      return h;
    }
  };

  /** @brief What one voxel stores. */
  struct Voxel {
    std::vector<Eigen::Vector3d> points;  ///< Map frame, at most max_points_per_voxel_.
    std::int64_t last_seen_ns = 0;        ///< Last time a point fell in this voxel.
  };

  /** @brief The voxel that contains `point` (map frame). */
  VoxelKey key_of(const Eigen::Vector3d& point) const;

  const double voxel_size_;
  const int max_points_per_voxel_;
  const double max_distance_;
  const std::int64_t max_age_ns_;
  std::unordered_map<VoxelKey, Voxel, KeyHash> voxels_;
};

}  // namespace odometry