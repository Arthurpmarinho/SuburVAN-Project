#include <gtest/gtest.h>

#include "../test_helpers.hpp"
#include "odometry/datatypes/neighbor_search.hpp"

using namespace odometry;
using namespace odometry::testing;

namespace {
// The simplest possible reference: a list of points, checked one by one.
class BruteForce : public NeighborSearch {
 public:
  explicit BruteForce(Points ref) : ref_(std::move(ref)) {}
  NearestResult nearest(const Points& q, double max_distance) const override {
    NearestResult out{Points::Constant(q.rows(), 3, kNaN), Eigen::VectorXd::Constant(q.rows(), kInf)};
    for (Eigen::Index i = 0; i < q.rows(); ++i) {
      for (Eigen::Index j = 0; j < ref_.rows(); ++j) {
        const double d = (q.row(i) - ref_.row(j)).norm();
        if (d <= max_distance && d < out.distances(i)) {
          out.distances(i) = d;
          out.neighbours.row(i) = ref_.row(j);
        }
      }
    }
    return out;
  }

 private:
  Points ref_;
};
}  // namespace

TEST(NeighborSearch, CanBeUsedThroughTheInterface) {
  BruteForce impl(make_points({{0, 0, 0}, {10, 0, 0}}));
  const NeighborSearch& ns = impl;
  NearestResult r = ns.nearest(make_points({{1, 0, 0}, {50, 0, 0}}), 5.0);
  EXPECT_DOUBLE_EQ(r.distances(0), 1.0);
  EXPECT_TRUE(r.neighbours.row(0).isApprox(Eigen::RowVector3d(0, 0, 0)));
  // No neighbour within max_distance: NaN neighbour and infinite distance.
  EXPECT_TRUE(std::isinf(r.distances(1)));
  EXPECT_TRUE(r.neighbours.row(1).array().isNaN().all());
}

TEST(NeighborSearch, EmptyReferenceAnswersInfinity) {
  BruteForce impl(Points(0, 3));
  NearestResult r = impl.nearest(make_points({{1, 1, 1}}), 5.0);
  EXPECT_TRUE(std::isinf(r.distances(0)));
}
