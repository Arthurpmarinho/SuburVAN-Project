#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rosbag2_cpp/converter_options.hpp"
#include "rosbag2_cpp/readers/sequential_reader.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cout << "Usage: lecteur_bag <dossier_bag> [duree_s=1.0] [sortie.pcd]\n";
    return 1;
  }
  const std::string bag = argv[1];
  const double duree = (argc > 2) ? std::stod(argv[2]) : 1.0;
  const std::string sortie = (argc > 3) ? argv[3] : "resultats/test.pcd";

  rosbag2_storage::StorageOptions so;
  so.uri = bag;
  so.storage_id = "sqlite3";
  rosbag2_cpp::ConverterOptions co;
  co.input_serialization_format = "cdr";
  co.output_serialization_format = "cdr";

  rosbag2_cpp::readers::SequentialReader reader;
  reader.open(so, co);

  rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> ser;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);

  size_t nb_lidar = 0, nb_imu = 0, nb_gps = 0;
  int64_t t0 = -1;

  while (reader.has_next()) {
    auto m = reader.read_next();
    if (m->topic_name == "/livox/lidar" && t0 < 0) t0 = m->recv_timestamp;
    if (t0 < 0) continue;
    const double t = (m->recv_timestamp - t0) * 1e-9;
    if (t > duree) break;

    if (m->topic_name == "/livox/lidar") {
      livox_ros_driver2::msg::CustomMsg msg;
      rclcpp::SerializedMessage sm(*m->serialized_data);
      ser.deserialize_message(&sm, &msg);

      if (nb_lidar < 5) {
        float mn = 1e9f, mx = -1e9f;
        uint32_t max_off = 0;
        for (const auto & p : msg.points) {
          if (!std::isfinite(p.x)) continue;
          mn = std::min(mn, std::min(p.x, std::min(p.y, p.z)));
          mx = std::max(mx, std::max(p.x, std::max(p.y, p.z)));
          max_off = std::max(max_off, p.offset_time);
        }
        std::cout << "msg " << nb_lidar << " : " << msg.point_num << " pts, lidar_id="
                  << int(msg.lidar_id) << ", timebase=" << msg.timebase
                  << ", offset max=" << max_off * 1e-6 << " ms, coord min/max=" << mn
                  << " / " << mx << " m\n";
      }
      for (const auto & p : msg.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        if (p.x == 0.f && p.y == 0.f && p.z == 0.f) continue;
        //filtre  de distances
        const float r2 = p.x * p.x + p.y * p.y + p.z * p.z;
        if (r2 < 0.25f || r2 > 100.f * 100.f) continue;   // garder 0,5 m à 100 m
        pcl::PointXYZI q;
        q.x = p.x; q.y = p.y; q.z = p.z; q.intensity = p.reflectivity;
        cloud->push_back(q);
      }
      ++nb_lidar;
    } else if (m->topic_name == "/livox/imu") {
      ++nb_imu;
    } else if (m->topic_name == "/fix") {
      ++nb_gps;
    }
  }

  std::cout << "Sur " << duree << " s : " << nb_lidar << " msg LiDAR, "
            << nb_imu << " msg IMU, " << nb_gps << " msg GPS\n";
  std::cout << "Points avant filtrage : " << cloud->size() << "\n";

  pcl::PointCloud<pcl::PointXYZI>::Ptr filtre(new pcl::PointCloud<pcl::PointXYZI>);
  pcl::VoxelGrid<pcl::PointXYZI> vg;
  vg.setInputCloud(cloud);
  vg.setLeafSize(0.1f, 0.1f, 0.1f);
  vg.filter(*filtre);
  std::cout << "Points apres voxel 10 cm : " << filtre->size() << "\n";

  pcl::io::savePCDFileBinary(sortie, *filtre);
  std::cout << "Enregistre : " << sortie << "\n";
  return 0;
}
