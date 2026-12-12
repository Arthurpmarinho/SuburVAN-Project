#pragma once

#include <optional>

#include "odometry/datatypes/scan.hpp"

namespace odometry {

/**
 * @brief Where scans come from. Odometry reads any source through this interface;
 *        KittiReader, AxisAScanAdapter and LivoxRawReader implement it.
 */
class ScanSource {
 public:
  virtual ~ScanSource() = default;

  /** @brief Returns the next scan, or std::nullopt if there are no more scans. */
  virtual std::optional<Scan> next() = 0;
};

}  // namespace odometry