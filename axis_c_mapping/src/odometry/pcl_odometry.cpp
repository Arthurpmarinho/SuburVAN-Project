#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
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

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>

using Cloud = pcl::PointCloud<pcl::PointXYZI>;
struct Pt { float x, y, z, i; uint64_t t; };

static const uint64_t PERIODE = 100000000ULL;
static const uint64_t MARGE = 20000000ULL;
static const float VOX = 0.5f;
static const size_t TAILLE_LOCALE = 10;

static Cloud::Ptr vox(const Cloud::Ptr & in, float leaf)
{
  Cloud::Ptr out(new Cloud);
  pcl::VoxelGrid<pcl::PointXYZI> vg;
  vg.setInputCloud(in);
  vg.setLeafSize(leaf, leaf, leaf);
  vg.filter(*out);
  return out;
}

// Ramene chaque point dans le repere du debut du scan, en supposant que le mouvement
// pendant le scan est d (interpolation lineaire selon l'heure du point).
static Cloud::Ptr corriger(const std::vector<Pt> & v, uint64_t tmin, uint64_t tmax,
                           const Eigen::Matrix4f & d)
{
  Cloud::Ptr out(new Cloud);
  out->reserve(v.size());
  Eigen::Quaternionf q1(Eigen::Matrix3f(d.block<3, 3>(0, 0)));
  q1.normalize();
  const Eigen::Quaternionf q0 = Eigen::Quaternionf::Identity();
  const Eigen::Vector3f t1 = d.block<3, 1>(0, 3);
  const double span = double(tmax - tmin);
  for (const auto & p : v) {
    const float s = span > 0 ? float(double(p.t - tmin) / span) : 0.f;
    Eigen::Vector3f x(p.x, p.y, p.z);
    x = q0.slerp(s, q1) * x + s * t1;
    pcl::PointXYZI o;
    o.x = x.x(); o.y = x.y(); o.z = x.z(); o.intensity = p.i;
    out->push_back(o);
  }
  return out;
}

struct Odo {
  Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
  Eigen::Matrix4f delta = Eigen::Matrix4f::Identity();
  std::deque<Cloud::Ptr> local;
  Cloud::Ptr carte{new Cloud};
  std::ofstream traj;
  int n = 0, echecs = 0;
  uint64_t t0 = 0;
  bool deskew = true;
  double somme_score = 0;
  int nb_score = 0;

  void traiter(const std::vector<Pt> & v)
  {
    if (v.size() < 1000) return;
    uint64_t tmin = ~0ULL, tmax = 0;
    for (const auto & p : v) {
      tmin = std::min(tmin, p.t);
      tmax = std::max(tmax, p.t);
    }

    Cloud::Ptr src;
    double score = 0;

    if (n == 0) {
      src = vox(corriger(v, tmin, tmax, Eigen::Matrix4f::Identity()), VOX);
    } else {
      Cloud::Ptr cible(new Cloud);
      for (const auto & c : local) *cible += *c;
      cible = vox(cible, VOX);

      Eigen::Matrix4f d_est = delta;
      const int passes = deskew ? 2 : 1;
      for (int k = 0; k < passes; ++k) {
        const Eigen::Matrix4f d_corr = deskew ? d_est : Eigen::Matrix4f::Identity();
        src = vox(corriger(v, tmin, tmax, d_corr), VOX);

        pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> g;
        g.setInputSource(src);
        g.setInputTarget(cible);
        g.setMaxCorrespondenceDistance(1.0);
        g.setMaximumIterations(20);
        g.setTransformationEpsilon(1e-5);
        Cloud aligne;
        const Eigen::Matrix4f prediction = pose * d_est;
        g.align(aligne, prediction);
        if (g.hasConverged()) {
          d_est = pose.inverse() * g.getFinalTransformation();
          score = g.getFitnessScore();
        } else if (k == passes - 1) {
          ++echecs;
        }
      }
      delta = d_est;
      pose = pose * delta;
      somme_score += score;
      ++nb_score;
    }

    Cloud::Ptr mondial(new Cloud);
    pcl::transformPointCloud(*src, *mondial, pose);
    local.push_back(mondial);
    if (local.size() > TAILLE_LOCALE) local.pop_front();
    *carte += *mondial;
    if (n % 50 == 49) carte = vox(carte, 0.3f);

    const double t = (tmin - t0) * 1e-9;
    traj << t << "," << pose(0, 3) << "," << pose(1, 3) << "," << pose(2, 3) << "," << score << "\n";
    if (n % 10 == 0) {
      std::cout << "scan " << n << " t=" << t << " s  pos=(" << pose(0, 3) << ", "
                << pose(1, 3) << ", " << pose(2, 3) << ")  score=" << score
                << "  echecs=" << echecs << std::endl;
    }
    ++n;
  }
};

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cout << "Usage: pcl_odometry <dossier_bag> [nb_scans=100] [dossier_sortie=resultats] [deskew=1]\n";
    return 1;
  }
  const int n_max = (argc > 2) ? std::stoi(argv[2]) : 100;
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
  Odo odo;
  odo.deskew = (argc > 4) ? (std::stoi(argv[4]) != 0) : true;
  std::cout << "Deskew : " << (odo.deskew ? "oui" : "non") << std::endl;
  odo.traj.open(dir + "/trajectoire.csv");
  odo.traj << "t_s,x,y,z,score\n";
  uint64_t t_vu = 0;

  while (reader.has_next() && odo.n < n_max) {
    auto m = reader.read_next();
    if (m->topic_name != "/livox/lidar") continue;
    livox_ros_driver2::msg::CustomMsg msg;
    rclcpp::SerializedMessage sm(*m->serialized_data);
    ser.deserialize_message(&sm, &msg);

    if (odo.t0 == 0) odo.t0 = msg.timebase;
    t_vu = std::max(t_vu, msg.timebase);

    for (const auto & p : msg.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      const float r2 = p.x * p.x + p.y * p.y + p.z * p.z;
      if (r2 < 0.25f || r2 > 100.f * 100.f) continue;
      const uint64_t t = msg.timebase + p.offset_time;
      if (t < odo.t0) continue;
      fenetres[(t - odo.t0) / PERIODE].push_back({p.x, p.y, p.z, float(p.reflectivity), t});
    }

    while (!fenetres.empty() && odo.n < n_max) {
      auto it = fenetres.begin();
      if (t_vu < odo.t0 + (it->first + 1) * PERIODE + MARGE) break;
      odo.traiter(it->second);
      fenetres.erase(it);
    }
  }

  Cloud::Ptr finale = vox(odo.carte, 0.3f);
  pcl::io::savePCDFileBinary(dir + "/carte_odom.pcd", *finale);
  std::cout << odo.n << " scans traites, " << odo.echecs << " non convergences. "
            << "Score moyen : " << (odo.nb_score ? odo.somme_score / odo.nb_score : 0.0)
            << ". Carte : " << finale->size() << " points" << std::endl;
  return 0;
}
