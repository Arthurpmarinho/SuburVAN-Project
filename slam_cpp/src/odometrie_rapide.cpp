//sauvegarde de keyframes
#include <filesystem>
#include <sstream>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rosbag2_cpp/converter_options.hpp"
#include "rosbag2_cpp/readers/sequential_reader.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"

#include <Eigen/Dense>
#include <small_gicp/registration/registration_helper.hpp>

using Pts = std::vector<Eigen::Vector4d>;
struct Pt { float x, y, z; uint64_t t; };

static const uint64_t PERIODE = 100000000ULL;   // 100 ms
static const uint64_t MARGE = 20000000ULL;      // 20 ms
static const size_t TAILLE_LOCALE = 10;
static const double PORTEE_MAX = 60.0;          // m

static int64_t cle(double x, double y, double z, double leaf)
{
  const int64_t ix = (int64_t)std::floor(x / leaf);
  const int64_t iy = (int64_t)std::floor(y / leaf);
  const int64_t iz = (int64_t)std::floor(z / leaf);
  return (ix * 73856093LL) ^ (iy * 19349663LL) ^ (iz * 83492791LL);
}

static Pts voxel(const Pts & in, double leaf)
{
  std::unordered_set<int64_t> vus;
  vus.reserve(in.size());
  Pts out;
  out.reserve(in.size() / 2);
  for (const auto & p : in) {
    if (vus.insert(cle(p.x(), p.y(), p.z(), leaf)).second) out.push_back(p);
  }
  return out;
}
 //code ajoute
    void sauver_pcd_xyz(const std::string & chemin, const Pts & points)
{
  std::ofstream f(chemin);

  if (!f.is_open()) {
    std::cerr << "Impossible de creer : " << chemin << std::endl;
    return;
  }

  f << "# .PCD v0.7\n";
  f << "VERSION 0.7\n";
  f << "FIELDS x y z\n";
  f << "SIZE 4 4 4\n";
  f << "TYPE F F F\n";
  f << "COUNT 1 1 1\n";
  f << "WIDTH " << points.size() << "\n";
  f << "HEIGHT 1\n";
  f << "VIEWPOINT 0 0 0 1 0 0 0\n";
  f << "POINTS " << points.size() << "\n";
  f << "DATA ascii\n";

  for (const auto & p : points) {
    f << p.x() << " " << p.y() << " " << p.z() << "\n";
  }

  f.close();
  std::cout << "PCD sauvegarde : " << chemin
            << " (" << points.size() << " points)" << std::endl;
}
    //fin
static void ecrire_pcd(const std::string & nom, const std::vector<float> & xyz)
{
  const size_t n = xyz.size() / 3;
  std::ofstream f(nom, std::ios::binary);
  f << "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\n"
    << "SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH " << n << "\nHEIGHT 1\n"
    << "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << n << "\nDATA binary\n";
  f.write(reinterpret_cast<const char *>(xyz.data()), xyz.size() * sizeof(float));
}

struct CarteGlobale {
  std::unordered_map<int64_t, Eigen::Vector3f> v;
  static constexpr double LEAF = 0.3;

  void ajouter(const Pts & pts)
  {
    for (const auto & p : pts) {
      v.emplace(cle(p.x(), p.y(), p.z(), LEAF),
                Eigen::Vector3f((float)p.x(), (float)p.y(), (float)p.z()));
    }
  }

  void ecrire(const std::string & nom, double leaf_sortie) const
  {
    std::unordered_set<int64_t> vus;
    std::vector<float> xyz;
    for (const auto & kv : v) {
      const auto & p = kv.second;
      if (vus.insert(cle(p.x(), p.y(), p.z(), leaf_sortie)).second) {
        xyz.push_back(p.x()); xyz.push_back(p.y()); xyz.push_back(p.z());
      }
    }
    ecrire_pcd(nom, xyz);
    std::cout << "  [sauvegarde] " << nom << " : " << xyz.size() / 3 << " points" << std::endl;
  }
};

struct Odo {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
  std::deque<Pts> local;
  CarteGlobale carte;
  std::ofstream traj;
  std::ofstream diagnostic;
  std::string dir;
  small_gicp::RegistrationSetting reglage;
  int n = 0, echecs = 0, segment = 0;
  uint64_t t0 = 0, tprec = 0;
  double ms_total = 0;
  int fenetres_rejetees = 0;
  size_t points_rejetes_min = SIZE_MAX;
  size_t points_rejetes_max = 0;

  std::ofstream fichier_keyframes;

  int id_keyframe = 0;
  bool premiere_keyframe = true;

  Eigen::Isometry3d pose_derniere_keyframe =
      Eigen::Isometry3d::Identity();

  uint64_t temps_derniere_keyframe = 0;

  static constexpr double DISTANCE_KEYFRAME = 1.0;
  static constexpr double ANGLE_KEYFRAME = 0.174533; // 10 degrés
  static constexpr double TEMPS_KEYFRAME = 1.0;      // seconde

  void sauver()
  {
    traj.flush();
    diagnostic.flush();
    carte.ecrire(dir + "/carte_seg" + std::to_string(segment) + ".pcd", 0.5);
  }

  void traiter(const std::vector<Pt> & v)
  {
  if (v.size() < 20000) {
    fenetres_rejetees++;

    points_rejetes_min = std::min(points_rejetes_min, v.size());
    points_rejetes_max = std::max(points_rejetes_max, v.size());

    return;
   }  
    const auto debut = std::chrono::steady_clock::now();

    uint64_t tmin = ~0ULL;
    Pts brut;
   
    brut.reserve(v.size());
    for (const auto & p : v) {
      tmin = std::min(tmin, p.t);
      brut.emplace_back(p.x, p.y, p.z, 1.0);
    }
    Pts src = voxel(brut, 0.25);
        // Diagnostic de l'alignement pour ce scan
    bool has_alignment = false;
    bool converged = false;
    bool accepted = false;

    double erreur_gicp = std::numeric_limits<double>::quiet_NaN();
    double translation_step = std::numeric_limits<double>::quiet_NaN();
    double rotation_step = std::numeric_limits<double>::quiet_NaN();

    size_t iterations_gicp = 0;
    size_t inliers_gicp = 0;

    /*if (tprec != 0 && tmin > tprec && (tmin - tprec) * 1e-9 > 1.0) {
      const double trou = (tmin - tprec) * 1e-9;
      sauver();
      carte.v.clear();
      pose = Eigen::Isometry3d::Identity();
      local.clear();
      ++segment;
      std::cout << "TROU de " << trou << " s : nouveau segment " << segment
                << " (repart de zero, sans extrapolation)" << std::endl;
    }*/
    if (tprec != 0 && tmin > tprec && (tmin - tprec) * 1e-9 > 1.0) {
    const double trou = (tmin - tprec) * 1e-9;

    std::cout << "ATTENTION : intervalle de "
              << trou << " s entre deux fenêtres traitees."
              << " Conservation de la pose et de la carte."
              << std::endl;
}
    tprec = tmin;
    ///
    double prediction_translation = 0.0;
    double correction_translation = 0.0;
    double correction_rotation = 0.0;
    ///
    if (!local.empty()) {
      has_alignment = true;

      Pts cible;
      for (const auto & c : local) {
        cible.insert(cible.end(), c.begin(), c.end());
      }

      const Eigen::Isometry3d init = pose * delta;
      const auto r = small_gicp::align(cible, src, init, reglage);
      //
     
    Eigen::Isometry3d prediction = pose.inverse() * init;
    Eigen::Isometry3d correction = init.inverse() * r.T_target_source;

    prediction_translation = prediction.translation().norm();
    correction_translation = correction.translation().norm();
    correction_rotation = Eigen::AngleAxisd(correction.rotation()).angle();

      //Affichage temporaire
      if (n == 684) {
    std::cout << "\n--- SCAN 684 ---\n";
    std::cout << "Translation init :\n"
              << init.translation().transpose() << "\n";

    std::cout << "Translation GICP :\n"
              << r.T_target_source.translation().transpose() << "\n";

    Eigen::Isometry3d correction = init.inverse() * r.T_target_source;

    std::cout << "Correction translation : "
              << correction.translation().norm() << " m\n";

    std::cout << "Correction rotation : "
              << Eigen::AngleAxisd(correction.rotation()).angle()
              << " rad\n";
}
   //affichage temporaire
      if (n >= 682 && n <= 686) {
        std::cerr << "DEBUG : n = " << n
            << ", points source = " << src.size()
            << ", points cible = " << cible.size()
            << std::endl;
}

          // Sauvegarde des nuages pour le diagnostic du scan 684
      if (n == 684) {

        Pts source_init;
        Pts source_aligne;

        source_init.reserve(src.size());
        source_aligne.reserve(src.size());

        for (const auto & p : src) {
          source_init.emplace_back(init.matrix() * p);
          source_aligne.emplace_back(r.T_target_source.matrix() * p);
        }

        sauver_pcd_xyz(dir + "/scan_684_cible.pcd", cible);
        sauver_pcd_xyz(dir + "/scan_684_source_brute.pcd", src);
        sauver_pcd_xyz(dir + "/scan_684_source_init.pcd", source_init);
        sauver_pcd_xyz(dir + "/scan_684_source_aligne.pcd", source_aligne);
      }

      Eigen::Isometry3d nouv = init;
      converged = r.converged;

      erreur_gicp = r.error;
      iterations_gicp = r.iterations;
      inliers_gicp = r.num_inliers;

      bool ok = r.converged;

      if (ok) {
        const Eigen::Isometry3d d = pose.inverse() * r.T_target_source;

        translation_step = d.translation().norm();
        rotation_step = Eigen::AngleAxisd(d.rotation()).angle();

        if (translation_step > 4.0 || rotation_step > 0.2) {
          ok = false;
        } else {
          nouv = r.T_target_source;
        }
      }

      accepted = ok;

      if (!ok) {
        ++echecs;
      }

      delta = pose.inverse() * nouv;
      pose = nouv;
    }

    
    Pts mondial;
    mondial.reserve(src.size());
    const Eigen::Matrix4d M = pose.matrix();
    for (const auto & p : src) mondial.emplace_back(M * p);
    local.push_back(mondial);
    if (local.size() > TAILLE_LOCALE) local.pop_front();
    carte.ajouter(mondial);

    const double t = (tmin - t0) * 1e-9;
    traj << segment << "," << std::fixed << std::setprecision(3) << t << ","
         << pose.translation().x() << "," << pose.translation().y() << ","
         << pose.translation().z() << "\n";
    diagnostic
      << segment << ","
      << n << ","
      << std::fixed << std::setprecision(6) << t << ","
      << has_alignment << ","
      << converged << ","
      << accepted << ","
      << erreur_gicp << ","
      << iterations_gicp << ","
      << inliers_gicp << ","

      << translation_step << ","
      << rotation_step << ","
      << prediction_translation << ","
      << correction_translation << ","
      << correction_rotation << ","
      << pose.translation().x() << ","
      << pose.translation().y() << ","
      << pose.translation().z() << "\n";

    ms_total += std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - debut).count();
    if (n % 50 == 0) {
      std::cout << "scan " << n << " seg=" << segment << " t=" << t << " s  pos=("
                << pose.translation().x() << ", " << pose.translation().y() << ", "
                << pose.translation().z() << ")  " << ms_total / (n + 1)
                << " ms/scan  echecs=" << echecs << std::endl;
    }
    if (n % 300 == 299) sauver();
    ++n;
  }
};

int main(int argc, char ** argv)
{
  if (argc < 4) {
    std::cout << "Usage: odometrie_rapide <dossier_sortie> <nb_scans_max (0=tous)> <bag1> [bag2 ...]\n";
    return 1;
  }
  const std::string dir = argv[1];
  const int n_max = std::stoi(argv[2]);

  Odo odo;
  odo.dir = dir;
  odo.reglage.type = small_gicp::RegistrationSetting::GICP;
  odo.reglage.downsampling_resolution = 0.5;
  odo.reglage.max_correspondence_distance = 1.5;
  odo.reglage.num_threads = std::max(1u, std::thread::hardware_concurrency());
  odo.traj.open(dir + "/trajectoire_complete.csv");
  odo.traj << "segment,t_s,x,y,z\n";

  odo.diagnostic.open(dir + "/diagnostic_gicp.csv");
  odo.diagnostic
    << "segment,scan,t_s,has_alignment,converged,accepted,"
    << "error,iterations,inliers,translation_step,rotation_step,"
    << "prediction_translation,correction_translation,correction_rotation,"
    << "x,y,z\n";

  if (!odo.traj.is_open() || !odo.diagnostic.is_open()) {
    std::cerr << "Erreur : impossible d'ouvrir les fichiers de sortie dans "
              << dir << std::endl;
    return 1;
  }

  rclcpp::Serialization<livox_ros_driver2::msg::CustomMsg> ser;
  std::map<int64_t, std::vector<Pt>> fenetres;
  uint64_t t_vu = 0;
  int64_t derniere = -1;
  auto actif = [&]() { return n_max <= 0 || odo.n < n_max; };

  for (int b = 3; b < argc && actif(); ++b) {
    std::cout << "Bag : " << argv[b] << std::endl;
    rosbag2_storage::StorageOptions so;
    so.uri = argv[b];
    so.storage_id = "sqlite3";
    rosbag2_cpp::ConverterOptions co;
    co.input_serialization_format = "cdr";
    co.output_serialization_format = "cdr";
    rosbag2_cpp::readers::SequentialReader reader;
    reader.open(so, co);
    uint64_t premier_timebase_bag = 0;
    uint64_t dernier_timebase_bag = 0;
    bool premier_message_bag = true;
    uint64_t nb_lidar_bag = 0;

    while (reader.has_next() && actif()) {
      auto m = reader.read_next();
      if (m->topic_name != "/livox/lidar") continue;
      livox_ros_driver2::msg::CustomMsg msg;
      rclcpp::SerializedMessage sm(*m->serialized_data);
      ser.deserialize_message(&sm, &msg);
      if (premier_message_bag)
       {
        premier_timebase_bag = msg.timebase;
        premier_message_bag = false;
       }

    dernier_timebase_bag = msg.timebase;
    ++nb_lidar_bag;

      if (odo.t0 == 0) odo.t0 = msg.timebase;
      t_vu = std::max(t_vu, msg.timebase);

      for (const auto & p : msg.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const double r2 = (double)p.x * p.x + (double)p.y * p.y + (double)p.z * p.z;
        if (r2 < 0.25 || r2 > PORTEE_MAX * PORTEE_MAX) continue;
        const uint64_t t = msg.timebase + p.offset_time;
        if (t < odo.t0) continue;
        const int64_t k = (int64_t)((t - odo.t0) / PERIODE);
        if (k <= derniere) continue;   // point en retard : fenetre deja traitee
        fenetres[k].push_back({p.x, p.y, p.z, t});
      }

      while (!fenetres.empty() && actif()) {
        auto it = fenetres.begin();
        if (t_vu < odo.t0 + (uint64_t)(it->first + 1) * PERIODE + MARGE) break;
        derniere = it->first;
        odo.traiter(it->second);
        fenetres.erase(it);
      }
    
    }
    if (nb_lidar_bag > 0) {
    std::cout << "BILAN HORODATAGES : " << argv[b] << std::endl;
    std::cout << "  Messages LiDAR : " << nb_lidar_bag << std::endl;
    std::cout << "  Premier timebase : " << premier_timebase_bag << std::endl;
    std::cout << "  Dernier timebase : " << dernier_timebase_bag << std::endl;
    std::cout << "  Duree interne : "
              << (dernier_timebase_bag - premier_timebase_bag) * 1e-9
              << " s" << std::endl;
    std::cout << "  Debut relatif : "
              << (premier_timebase_bag - odo.t0) * 1e-9
              << " s" << std::endl;
}
  }
  while (!fenetres.empty() && actif()) {
    auto it = fenetres.begin();
    derniere = it->first;
    odo.traiter(it->second);
    fenetres.erase(it);
  }

  odo.sauver();
  odo.carte.ecrire(dir + "/carte_complete.pcd", 0.5);
  std::cout << odo.n << " scans traites, " << odo.echecs << " non convergences, "
            << odo.segment + 1 << " segment(s), "
            << (odo.n ? odo.ms_total / odo.n : 0.0) << " ms/scan en moyenne" << std::endl;
  std::cout << "Fenêtres rejetées : "
          << odo.fenetres_rejetees << std::endl;

  if (odo.fenetres_rejetees > 0) {
      std::cout << "Points par fenêtre rejetée : min = "
                << odo.points_rejetes_min
                << ", max = " << odo.points_rejetes_max
                << std::endl;
  }
  return 0;
}
