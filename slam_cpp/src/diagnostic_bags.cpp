
#include <algorithm>
#include <cstdint>
#include <iostream>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rosbag2_cpp/converter_options.hpp"
#include "rosbag2_cpp/readers/sequential_reader.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"

static constexpr uint64_t PERIODE = 100000000ULL;
static constexpr uint64_t MARGE = 20000000ULL;
static constexpr double PORTEE_MAX = 60.0;

struct Stats {
    uint64_t premier_timebase = 0;
    uint64_t dernier_timebase = 0;
    uint64_t messages = 0;
    uint64_t points_valides = 0;
    uint64_t points_hors_limites = 0;

    uint64_t fenetres = 0;
    uint64_t acceptees = 0;
    uint64_t rejetees = 0;

    uint64_t somme_points = 0;
    uint64_t min_points = UINT64_MAX;
    uint64_t max_points = 0;

    std::map<int64_t, uint64_t> comptage;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    if (argc < 2) {
        std::cerr << "Usage : diagnostic_bags bag1 bag2 ... bag5\n";
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> ser;
    uint64_t dernier_timebase_global = 0;
    bool premier_bag = true;

    for (int b = 1; b < argc; ++b) {
        Stats s;

        rosbag2_storage::StorageOptions so;
        so.uri = argv[b];
        so.storage_id = "sqlite3";

        rosbag2_cpp::ConverterOptions co;
        co.input_serialization_format = "cdr";
        co.output_serialization_format = "cdr";

        rosbag2_cpp::readers::SequentialReader reader;
        reader.open(so, co);

        std::cout << "\n====================================\n";
        std::cout << "BAG : " << argv[b] << "\n";

        while (reader.has_next()) {
            auto m = reader.read_next();

            if (m->topic_name != "/livox/lidar")
                continue;

            livox_ros_driver2::msg::CustomMsg msg;
            rclcpp::SerializedMessage sm(*m->serialized_data);
            ser.deserialize_message(&sm, &msg);

            if (s.messages == 0)
                s.premier_timebase = msg.timebase;

            s.dernier_timebase = msg.timebase;
            s.messages++;

            for (const auto & p : msg.points) {
                if (!std::isfinite(p.x) ||
                    !std::isfinite(p.y) ||
                    !std::isfinite(p.z))
                    continue;

                double r2 = double(p.x) * p.x
                          + double(p.y) * p.y
                          + double(p.z) * p.z;

                if (r2 < 0.25 || r2 > PORTEE_MAX * PORTEE_MAX) {
                    s.points_hors_limites++;
                    continue;
                }

                s.points_valides++;

                uint64_t t = msg.timebase + p.offset_time;

                if (s.premier_timebase == 0)
                    continue;

                int64_t k = (t - s.premier_timebase) / PERIODE;
                s.comptage[k]++;
            }
        }

        for (const auto & item : s.comptage) {
            uint64_t n = item.second;

            s.fenetres++;
            s.somme_points += n;
            s.min_points = std::min(s.min_points, n);
            s.max_points = std::max(s.max_points, n);

            if (n < 20000)
                s.rejetees++;
            else
                s.acceptees++;
        }

        std::cout << "Messages LiDAR : " << s.messages << "\n";
        std::cout << "Premier timebase : " << s.premier_timebase << "\n";
        std::cout << "Dernier timebase : " << s.dernier_timebase << "\n";

        if (!premier_bag) {
            if (s.premier_timebase >= dernier_timebase_global) {
                std::cout << "Ecart avec le bag precedent : "
                          << (s.premier_timebase - dernier_timebase_global)
                          << " ns\n";
            } else {
                std::cout << "ATTENTION : timebase en recul de "
                          << (dernier_timebase_global - s.premier_timebase)
                          << " ns\n";
            }
        }

        std::cout << "Points valides : " << s.points_valides << "\n";
        std::cout << "Points hors limites : " << s.points_hors_limites << "\n";
        std::cout << "Fenêtres mesurées : " << s.fenetres << "\n";

        if (s.fenetres > 0) {
            std::cout << "Points/fenêtre :\n";
            std::cout << "  Minimum : " << s.min_points << "\n";
            std::cout << "  Moyenne : "
                      << double(s.somme_points) / s.fenetres << "\n";
            std::cout << "  Maximum : " << s.max_points << "\n";
            std::cout << "Fenêtres >= 20000 points : "
                      << s.acceptees << "\n";
            std::cout << "Fenêtres < 20000 points : "
                      << s.rejetees << "\n";
        }

        dernier_timebase_global = s.dernier_timebase;
        premier_bag = false;
    }

    rclcpp::shutdown();
    return 0;
}
