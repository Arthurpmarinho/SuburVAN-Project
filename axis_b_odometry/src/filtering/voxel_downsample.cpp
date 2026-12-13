#include "odometry/filtering/voxel_downsample.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace odometry {

namespace {

using VoxelKey = std::array<std::int64_t, 3>;

struct KeyHash {
  std::size_t operator()(const VoxelKey& k) const {
    std::size_t h = 1469598103934665603ULL;
    for (std::int64_t v : k) {
      h ^= static_cast<std::size_t>(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
    }
    return h;
  }
};

struct Accumulator {
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  std::int64_t count = 0;
};

}  // namespace

Points voxel_downsample(const Points& points, double voxel_size) {
  if (!(voxel_size > 0.0)) {
    throw std::invalid_argument("voxel_size must be positive, got " +
                                std::to_string(voxel_size));
  }
  if (points.rows() == 0) return Points(0, 3);
  if (!points.allFinite()) {
    throw std::invalid_argument("voxel_downsample: points must be finite (no NaN or inf)");
  }
  // The voxel index is a 64-bit integer: reject sizes so small that it would overflow.
  if (points.cwiseAbs().maxCoeff() / voxel_size >= 4.0e18) {
    throw std::invalid_argument("voxel_downsample: voxel_size " + std::to_string(voxel_size) +
                                " is too small for the coordinates of the cloud");
  }

  std::unordered_map<VoxelKey, Accumulator, KeyHash> voxels;
  voxels.reserve(static_cast<std::size_t>(points.rows()));
  for (Eigen::Index i = 0; i < points.rows(); ++i) {
    const VoxelKey key{static_cast<std::int64_t>(std::floor(points(i, 0) / voxel_size)),
                       static_cast<std::int64_t>(std::floor(points(i, 1) / voxel_size)),
                       static_cast<std::int64_t>(std::floor(points(i, 2) / voxel_size))};
    Accumulator& acc = voxels[key];
    acc.sum += points.row(i).transpose();
    ++acc.count;
  }

  std::vector<VoxelKey> keys;
  keys.reserve(voxels.size());
  for (const auto& entry : voxels) keys.push_back(entry.first);
  std::sort(keys.begin(), keys.end());

  Points out(static_cast<Eigen::Index>(keys.size()), 3);
  for (std::size_t k = 0; k < keys.size(); ++k) {
    const Accumulator& acc = voxels.at(keys[k]);
    out.row(static_cast<Eigen::Index>(k)) =
        (acc.sum / static_cast<double>(acc.count)).transpose();
  }
  return out;
}

}  // namespace odometry
