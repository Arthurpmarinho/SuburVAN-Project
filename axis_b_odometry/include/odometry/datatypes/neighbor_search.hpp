#pragma once

#include <Eigen/Dense>

#include "odometry/datatypes/points.hpp"

namespace odometry {

// For each query point: its nearest reference point and the distance to it.
// A point with no neighbour within max_distance gets a NaN neighbour and an infinite
// distance, so the caller can mask it. An empty reference answers infinity for every point.
struct NearestResult {
  Points neighbours;           // N x 3
  Eigen::VectorXd distances;   // N
};

// What ICP needs from a reference cloud. LocalMap implements it; a previous scan could too.
class NeighborSearch {
 public:
  virtual ~NeighborSearch() = default;
  virtual NearestResult nearest(const Points& points, double max_distance) const = 0;
};

}  // namespace odometry
