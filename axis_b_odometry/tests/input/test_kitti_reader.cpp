#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "../test_helpers.hpp"
#include "odometry/input/kitti_reader.hpp"

using namespace odometry;
using namespace odometry::testing;

namespace fs = std::filesystem;

namespace {

// Builds a tiny KITTI sequence in a temporary folder, removed at the end of each test.
class KittiReaderTest : public ::testing::Test {
 protected:
  void SetUp() override {
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    dir_ = fs::temp_directory_path() / (std::string("kitti_reader_") + info->name());
    fs::remove_all(dir_);
    fs::create_directories(dir_ / "velodyne");
  }

  void TearDown() override { fs::remove_all(dir_); }

  void write_times(const std::string& text) {
    std::ofstream(dir_ / "times.txt") << text;
  }

  // Each point is x, y, z, reflectance, as in the KITTI .bin files.
  void write_bin(int index, const std::vector<float>& values) {
    char name[16];
    std::snprintf(name, sizeof(name), "%06d.bin", index);
    std::ofstream file(dir_ / "velodyne" / name, std::ios::binary);
    file.write(reinterpret_cast<const char*>(values.data()),
               static_cast<std::streamsize>(values.size() * sizeof(float)));
  }

  fs::path dir_;
};

}  // namespace

TEST_F(KittiReaderTest, ReadsTheScansInOrderWithTimesInNanoseconds) {
  write_times("0.000000e+00\n1.036000e-01\n");
  write_bin(0, {1, 2, 3, 0.5f});
  write_bin(1, {4, 5, 6, 0.5f});
  KittiReader reader(dir_);

  auto first = reader.next();
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(first->timestamp_ns(), 0);

  auto second = reader.next();
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(second->timestamp_ns(), 103600000);
  EXPECT_TRUE(second->points().isApprox(make_points({{4, 5, 6}})));
}

TEST_F(KittiReaderTest, KeepsXyzAndDropsReflectance) {
  write_times("0.0\n");
  write_bin(0, {1.5f, -2.0f, 0.25f, 0.9f, 10.0f, 20.0f, -1.0f, 0.1f});
  KittiReader reader(dir_);

  auto scan = reader.next();
  ASSERT_TRUE(scan.has_value());
  ASSERT_EQ(scan->points().rows(), 2);
  EXPECT_TRUE(scan->points().isApprox(make_points({{1.5, -2.0, 0.25}, {10.0, 20.0, -1.0}})));
}

TEST_F(KittiReaderTest, PointTimesAreZeroAndThereIsNoImu) {
  write_times("0.0\n");
  write_bin(0, {1, 2, 3, 0, 4, 5, 6, 0});
  KittiReader reader(dir_);

  auto scan = reader.next();
  ASSERT_TRUE(scan.has_value());
  ASSERT_EQ(scan->point_times_ns().size(), 2);
  EXPECT_TRUE((scan->point_times_ns().array() == 0).all());
  EXPECT_TRUE(scan->imu_samples().empty());
}

TEST_F(KittiReaderTest, ReturnsNulloptAfterTheLastScanAndKeepsDoingSo) {
  write_times("0.0\n");
  write_bin(0, {1, 2, 3, 0});
  KittiReader reader(dir_);

  EXPECT_TRUE(reader.next().has_value());
  EXPECT_FALSE(reader.next().has_value());
  EXPECT_FALSE(reader.next().has_value());
}

TEST_F(KittiReaderTest, AnEmptyBinGivesAnEmptyScan) {
  write_times("0.0\n");
  write_bin(0, {});
  KittiReader reader(dir_);

  auto scan = reader.next();
  ASSERT_TRUE(scan.has_value());
  EXPECT_EQ(scan->points().rows(), 0);
}

TEST_F(KittiReaderTest, MissingTimesFileThrowsOnConstruction) {
  EXPECT_THROW(KittiReader reader(dir_), std::runtime_error);
}

TEST_F(KittiReaderTest, MissingVelodyneFolderThrowsOnConstruction) {
  write_times("0.0\n");
  fs::remove_all(dir_ / "velodyne");
  EXPECT_THROW(KittiReader reader(dir_), std::runtime_error);
}

TEST_F(KittiReaderTest, MissingBinFileThrowsOnNext) {
  write_times("0.0\n");
  KittiReader reader(dir_);
  EXPECT_THROW(reader.next(), std::runtime_error);
}

TEST_F(KittiReaderTest, TruncatedBinFileThrowsOnNext) {
  // 5 floats: not a whole number of points (4 floats each).
  write_times("0.0\n");
  write_bin(0, {1, 2, 3, 0, 7});
  KittiReader reader(dir_);
  EXPECT_THROW(reader.next(), std::runtime_error);
}

// ---------- edge cases: try to break the reader ----------

TEST_F(KittiReaderTest, TimesFileWithWindowsLineEndingsAndBlankLinesIsRead) {
  write_times("0.0\r\n0.1\r\n\r\n0.2\r\n");
  write_bin(0, {1, 2, 3, 0});
  write_bin(1, {1, 2, 3, 0});
  write_bin(2, {1, 2, 3, 0});
  KittiReader reader(dir_);
  EXPECT_TRUE(reader.next().has_value());
  EXPECT_TRUE(reader.next().has_value());
  auto third = reader.next();
  ASSERT_TRUE(third.has_value());
  EXPECT_EQ(third->timestamp_ns(), 200000000);
  EXPECT_FALSE(reader.next().has_value());
}

TEST_F(KittiReaderTest, GarbageInTimesFileThrowsInsteadOfSilentlyDroppingScans) {
  // "abc" is not a time. Reading must not stop quietly and lose the scans after it.
  write_times("0.0\n0.1\nabc\n0.3\n");
  EXPECT_THROW(KittiReader reader(dir_), std::runtime_error);
}

TEST_F(KittiReaderTest, EmptyTimesFileGivesNoScans) {
  write_times("");
  KittiReader reader(dir_);
  EXPECT_FALSE(reader.next().has_value());
}

TEST_F(KittiReaderTest, ExtraBinFilesWithoutATimeAreIgnored) {
  write_times("0.0\n");
  write_bin(0, {1, 2, 3, 0});
  write_bin(1, {4, 5, 6, 0});
  KittiReader reader(dir_);
  EXPECT_TRUE(reader.next().has_value());
  EXPECT_FALSE(reader.next().has_value());
}

TEST_F(KittiReaderTest, MoreTimesThanBinFilesThrowsWhenTheMissingScanIsReached) {
  write_times("0.0\n0.1\n");
  write_bin(0, {1, 2, 3, 0});
  KittiReader reader(dir_);
  EXPECT_TRUE(reader.next().has_value());
  EXPECT_THROW(reader.next(), std::runtime_error);
}

TEST_F(KittiReaderTest, TheSameErrorIsRaisedAgainIfNextIsCalledAgain) {
  // A failed read must not skip the scan: it is still the one that is read next.
  write_times("0.0\n");
  KittiReader reader(dir_);
  EXPECT_THROW(reader.next(), std::runtime_error);
  EXPECT_THROW(reader.next(), std::runtime_error);
  write_bin(0, {1, 2, 3, 0});
  EXPECT_TRUE(reader.next().has_value());
}

TEST_F(KittiReaderTest, ANanInTheBinFileIsReportedAsAnError) {
  write_times("0.0\n");
  write_bin(0, {1, 2, 3, 0, std::nanf(""), 0, 0, 0});
  KittiReader reader(dir_);
  EXPECT_ANY_THROW(reader.next());
}

TEST_F(KittiReaderTest, SequenceFolderThatIsAFileThrows) {
  std::ofstream(dir_ / "not_a_folder.txt") << "x";
  EXPECT_THROW(KittiReader reader(dir_ / "not_a_folder.txt"), std::runtime_error);
}

TEST_F(KittiReaderTest, NonExistentSequenceFolderThrows) {
  EXPECT_THROW(KittiReader reader(dir_ / "nope"), std::runtime_error);
}

TEST_F(KittiReaderTest, ManyScansAreReadInOrderWithoutMixingFiles) {
  std::string times;
  for (int i = 0; i < 25; ++i) {
    times += std::to_string(i * 0.1) + "\n";
    write_bin(i, {static_cast<float>(i), 0, 0, 0});
  }
  write_times(times);
  KittiReader reader(dir_);
  for (int i = 0; i < 25; ++i) {
    auto scan = reader.next();
    ASSERT_TRUE(scan.has_value()) << "scan " << i;
    EXPECT_NEAR(scan->points()(0, 0), i, 1e-6) << "scan " << i;
  }
  EXPECT_FALSE(reader.next().has_value());
}

TEST_F(KittiReaderTest, TimesThatGoBackwardsAreRejected) {
  // Odometry assumes time increases (a negative dt raises). Better to fail at the source.
  write_times("0.0\n0.2\n0.1\n");
  EXPECT_THROW(KittiReader reader(dir_), std::runtime_error);
}

TEST_F(KittiReaderTest, ALargeCloudIsReadCompletely) {
  write_times("0.0\n");
  std::vector<float> values;
  for (int i = 0; i < 120000; ++i) {
    values.insert(values.end(), {static_cast<float>(i % 100), static_cast<float>(i % 50), 1.0f, 0.2f});
  }
  write_bin(0, values);
  KittiReader reader(dir_);
  auto scan = reader.next();
  ASSERT_TRUE(scan.has_value());
  EXPECT_EQ(scan->points().rows(), 120000);
  EXPECT_EQ(scan->point_times_ns().size(), 120000);
}
