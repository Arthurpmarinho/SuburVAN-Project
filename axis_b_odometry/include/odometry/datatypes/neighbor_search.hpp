#pragma once

#include <Eigen/Dense>

#include "odometry/datatypes/points.hpp"

namespace odometry {

/** @brief For each query point: its nearest reference point and the distance to it. */
struct NearestResult {
  Points neighbours;
  Eigen::VectorXd distances;
};

/** @brief What ICP needs from a reference cloud. LocalMap implements it. */
class NeighborSearch {
 public:
  virtual ~NeighborSearch() = default;

  /**
   * @brief Finds the nearest reference point of each query point.
   * @param max_distance Search radius in metres.
   * @return A point with no neighbour within `max_distance` gets a NaN neighbour and an
   *         infinite distance. An empty reference gives infinity for every point.
   */
  virtual NearestResult nearest(const Points& points, double max_distance) const = 0;
};

}  // namespace odometry
