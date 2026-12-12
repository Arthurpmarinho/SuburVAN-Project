#include <gtest/gtest.h>

#include "odometry/local_map/local_map.hpp"

using namespace odometry;

TEST(LocalMap, AValidMapIsCreated) {
  EXPECT_NO_THROW(LocalMap(1.0, 20, 80.0, 1000000000));
}
