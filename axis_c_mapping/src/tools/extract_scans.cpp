#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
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

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

struct Pt { float x, y, z, i; uint64_t t; };

static const uint64_t PERIODE = 100000000ULL;  // 100 ms en ns
static const uint64_t MARGE = 20000000ULL;     // 20 ms de tolerance

static void ecrire(const std::vector<Pt> & v, int idx, const std::string & dir)
{
  if (v.empty()) return;
  pcl::PointCloud<pcl::PointXYZI>::Ptr c(new pcl::PointCloud<pcl::PointXYZI>);
  pcl::PointCloud<pcl::PointXYZI>::Ptr f(new pcl::PointCloud<pcl::PointXYZI>);
  uint64_t tmin = ~0ULL, tmax = 0;
  for (const auto & p : v) {
    pcl::PointXYZI q; q.x = p.x; q.y = p.y; q.z = p.z; q.intensity = p.i;
    c->push_back(q);
    tmin = std::min(tmin, p.t); tmax = std::max(tmax, p.t);
  }
  pcl::VoxelGrid<pcl::PointXYZI> vg;
  vg.setInputCloud(c);
  vg.setLeafSize(0.1f, 0.1f, 0.1f);
  vg.filter(*f);
  std::cout << "scan " << idx << " : " << v.size() << " pts, duree reelle "
            << (tmax - tmin) * 1e-6 << " ms, apres voxel 10 cm : " << f->size() << "\n";
  char nom[512];
  std::snprintf(nom, sizeof(nom), "%s/scan_%03d.pcd", dir.c_str(), idx);
  pcl::io::savePCDFileBinary(nom, *f);
}

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cout << "Usage: extract_scans <dossier_bag> [nb_scans=10] [dossier_sortie=resultats]\n";
    return 1;
  }
  const int n_max = (argc > 2) ? std::stoi(argv[2]) : 10;
  const std::string dir = (argc > 3) ? argv[3] : "resultats";

  rosbag2_storage::StorageOptions so;
  so.uri = argv[1];
  so.storage_id = "sqlite3";
  rosbag2_cpp::ConverterOptions co;
  co.input_serialization_format = "cdr";
  co.output_serialization_format = "cdr";
  rosbag2_cpp::readers::SequentialReader reader;
  reader.open(so, co);

  rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> ser;
  std::map<int64_t, std::vector<Pt>> fenetres;
  uint64_t t0 = 0, t_vu = 0;
  int emis = 0;

  while (reader.has_next() && emis < n_max) {
    auto m = reader.read_next();
    if (m->topic_name != "/livox/lidar") continue;
    livox_ros_driver2::msg::CustomMsg msg;
    rclcpp::SerializedMessage sm(*m->serialized_data);
    ser.deserialize_message(&sm, &msg);

    if (t0 == 0) t0 = msg.timebase;
    t_vu = std::max(t_vu, msg.timebase);

    for (const auto & p : msg.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      const float r2 = p.x * p.x + p.y * p.y + p.z * p.z;
      if (r2 < 0.25f || r2 > 100.f * 100.f) continue;
      const uint64_t t = msg.timebase + p.offset_time;
      if (t < t0) continue;
      fenetres[(t - t0) / PERIODE].push_back({p.x, p.y, p.z, float(p.reflectivity), t});
    }

    while (!fenetres.empty() && emis < n_max) {
      auto it = fenetres.begin();
      const uint64_t fin = t0 + (it->first + 1) * PERIODE + MARGE;
      if (t_vu < fin) break;
      ecrire(it->second, emis++, dir);
      fenetres.erase(it);
    }
  }
  std::cout << emis << " scans ecrits dans " << dir << "\n";
  return 0;
} 
