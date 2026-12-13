#include "odometry/input/kitti_reader.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>

namespace odometry {

namespace fs = std::filesystem;

KittiReader::KittiReader(const fs::path& sequence_dir) : sequence_dir_(sequence_dir) {
  if (!fs::is_directory(sequence_dir_ / "velodyne")) {
    throw std::runtime_error("KITTI velodyne folder not found in " + sequence_dir_.string());
  }
  std::ifstream times_file(sequence_dir_ / "times.txt");
  if (!times_file) {
    throw std::runtime_error("cannot read times.txt in " + sequence_dir_.string());
  }
  // One time per line, in seconds since the first scan (for example 1.036000e-01).
  // Blank lines are skipped; any other line that is not a number is an error, so a damaged
  // file cannot silently lose the scans after the damage.
  std::string line;
  int line_number = 0;
  while (std::getline(times_file, line)) {
    ++line_number;
    const auto first = line.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) continue;
    double seconds;
    std::size_t used = 0;
    try {
      seconds = std::stod(line.substr(first), &used);
    } catch (const std::exception&) {
      throw std::runtime_error("times.txt line " + std::to_string(line_number) + " is not a number: " + line);
    }
    if (line.find_first_not_of(" \t\r\n", first + used) != std::string::npos || !std::isfinite(seconds)) {
      throw std::runtime_error("times.txt line " + std::to_string(line_number) + " is not a number: " + line);
    }
    const std::int64_t ns = static_cast<std::int64_t>(std::llround(seconds * 1e9));
    if (!timestamps_ns_.empty() && ns < timestamps_ns_.back()) {
      throw std::runtime_error("times.txt line " + std::to_string(line_number) + ": time goes backwards");
    }
    timestamps_ns_.push_back(ns);
  }
}

std::optional<Scan> KittiReader::next() {
  if (next_index_ >= timestamps_ns_.size()) return std::nullopt;

  char name[32];
  std::snprintf(name, sizeof(name), "%06zu.bin", next_index_);
  const fs::path bin_path = sequence_dir_ / "velodyne" / name;

  std::ifstream bin(bin_path, std::ios::binary | std::ios::ate);
  if (!bin) throw std::runtime_error("cannot open " + bin_path.string());

  // Each point is 4 floats: x, y, z, reflectance.
  const std::streamsize bytes = bin.tellg();
  constexpr std::streamsize kBytesPerPoint = 4 * sizeof(float);
  if (bytes % kBytesPerPoint != 0) {
    throw std::runtime_error(bin_path.string() + " is truncated: size is not a multiple of 16 bytes");
  }
  const Eigen::Index n = static_cast<Eigen::Index>(bytes / kBytesPerPoint);
  std::vector<float> raw(static_cast<std::size_t>(n) * 4);
  bin.seekg(0);
  bin.read(reinterpret_cast<char*>(raw.data()), bytes);
  if (!bin && bytes > 0) throw std::runtime_error("cannot read " + bin_path.string());

  Points points(n, 3);
  for (Eigen::Index i = 0; i < n; ++i) {
    points.row(i) << raw[4 * i], raw[4 * i + 1], raw[4 * i + 2];  // drop reflectance
  }

  // KITTI clouds are already motion-compensated: every point time is zero, no IMU.
  Scan scan(timestamps_ns_[next_index_], std::move(points), TimesNs::Zero(n), {});
  ++next_index_;
  return scan;
}

}  // namespace odometry
