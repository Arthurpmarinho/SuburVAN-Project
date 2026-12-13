#include "odometry/local_map/local_map.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace odometry {

    LocalMap::LocalMap(double voxel_size, int max_points_per_voxel, double max_distance,
             std::int64_t max_age_ns)
        : voxel_size_(voxel_size),
          max_points_per_voxel_(max_points_per_voxel),
          max_distance_(max_distance),
          max_age_ns_(max_age_ns) {
      if (!(voxel_size > 0.0)) {
        throw std::invalid_argument("voxel_size must be > 0");
      }
      if (max_points_per_voxel < 1) {
        throw std::invalid_argument("max_points_per_voxel must be >= 1");
      }
      if (!(max_distance > 0.0)) {
        throw std::invalid_argument("max_distance must be > 0");
      }
      if (max_age_ns <= 0) {
        throw std::invalid_argument("max_age_ns must be > 0");
      }
    }

    LocalMap::VoxelKey LocalMap::key_of(const Eigen::Vector3d& point) const {
        std::int64_t x = static_cast<std::int64_t>(std::floor(point.x() / voxel_size_));
        std::int64_t y = static_cast<std::int64_t>(std::floor(point.y() / voxel_size_));
        std::int64_t z = static_cast<std::int64_t>(std::floor(point.z() / voxel_size_));

    return {x, y, z};
    }

    void LocalMap::clear() { voxels_.clear(); }

    void LocalMap::add(const Points&, const Pose&, std::int64_t) {}

    void LocalMap::prune(const Pose&, std::int64_t) {}
    
    NearestResult LocalMap::nearest(const Points&, double) const { return {}; }

}