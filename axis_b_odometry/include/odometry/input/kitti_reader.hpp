#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <vector>

#include "odometry/input/scan_source.hpp"

namespace odometry {

    /**
     * @brief Reads a KITTI odometry sequence (velodyne/NNNNNN.bin and times.txt), one scan per call.
     * @note KITTI clouds are already motion-compensated, so every point time is zero; there is no IMU.
     */
    class KittiReader : public ScanSource {

    public:
        /** @throws std::runtime_error If times.txt or the velodyne folder cannot be read. */
        explicit KittiReader(const std::filesystem::path& sequence_dir);
        
        /** @throws std::runtime_error If the .bin file of the scan is missing or truncated. */
        std::optional<Scan> next() override;

    private:
        std::filesystem::path sequence_dir_;
        std::size_t next_index_ = 0;
        std::vector<std::int64_t> timestamps_ns_;
    };


}  // namespace odometry