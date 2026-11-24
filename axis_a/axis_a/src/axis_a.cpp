#include <deque>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <scan_msgs/msg/scan.hpp>

using livox_ros_driver2::msg::CustomMsg;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using scan_msgs::msg::Scan;

struct Pt { float x, y, z, t; };   // t = secondes depuis le debut du scan

class AxisA : public rclcpp::Node {
public:
  AxisA() : Node("axis_a") {
    window_ns_ = static_cast<int64_t>(declare_parameter<int>("window_ms", 100))
                 * 1000000LL;
    imu_off_ns_ = declare_parameter<int64_t>("imu_offset_ns", 0);
    auto R = declare_parameter<std::vector<double>>(
        "extrinsic_R", std::vector<double>{1.0,0.0,0.0, 0.0,1.0,0.0, 0.0,0.0,1.0});
    auto T = declare_parameter<std::vector<double>>(
        "extrinsic_t", std::vector<double>{0.0,0.0,0.0});
    for (int i = 0; i < 9; ++i) R_[i] = R.at(i);
    for (int i = 0; i < 3; ++i) t_[i] = T.at(i);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(2000)).best_effort();
    lidar_sub_ = create_subscription<CustomMsg>(
        "/livox/lidar", qos,
        [this](CustomMsg::ConstSharedPtr m) { on_lidar(*m); });
    imu_sub_ = create_subscription<Imu>(




          "/livox/imu", qos,
          [this](Imu::ConstSharedPtr m) { on_imu(*m); });
      scan_pub_ = create_publisher<Scan>("/axis_a/scan", 10);
      cloud_pub_ = create_publisher<PointCloud2>("/axis_a/cloud", 10);
  }

private:
  int64_t imu_ns(const Imu &i) const {
    return static_cast<int64_t>(i.header.stamp.sec) * 1000000000LL
           + i.header.stamp.nanosec + imu_off_ns_;
  }

  // Tampon IMU : on garde les 2 dernieres secondes
  void on_imu(const Imu &m) {
    imu_buf_.push_back(m);
    const int64_t newest = imu_ns(m);
    while (!imu_buf_.empty() && newest - imu_ns(imu_buf_.front()) > 2000000000LL)
      imu_buf_.pop_front();
  }

  // A1 (datation) + A2 (repere vehicule) + A3 (decoupe 100 ms)
  void on_lidar(const CustomMsg &m) {
    const int64_t base = static_cast<int64_t>(m.timebase);

      if (!diag_done_ && !imu_buf_.empty()) {   // diagnostic des horloges
        RCLCPP_INFO(get_logger(),
            "diag horloges : lidar - imu = %.3f s (si grand -> regler imu_offset_ns)",
            (base - imu_ns(imu_buf_.back())) * 1e-9);
        RCLCPP_INFO(get_logger(), "lidar_id=%d point_num=%u",
                    m.lidar_id, m.point_num);
        diag_done_ = true;
      }

      if (!pts_.empty() && base - last_base_ > 50000000LL) {   // trou > 50 ms
        RCLCPP_WARN(get_logger(), "trou de %.1f ms : scan en cours abandonne",
                    (base - last_base_) * 1e-6);
        pts_.clear();
      }
      if (pts_.empty()) t_start_ = base;
      last_base_ = base;

      for (const auto &p : m.points) {
        const double x = R_[0]*p.x + R_[1]*p.y + R_[2]*p.z + t_[0];
        const double y = R_[3]*p.x + R_[4]*p.y + R_[5]*p.z + t_[1];
        const double z = R_[6]*p.x + R_[7]*p.y + R_[8]*p.z + t_[2];
        const int64_t t = base + static_cast<int64_t>(p.offset_time);
        pts_.push_back({static_cast<float>(x), static_cast<float>(y),
                        static_cast<float>(z),
                        static_cast<float>((t - t_start_) * 1e-9)});
      }

      const int64_t tmax = base +
          (m.points.empty() ? 0 : static_cast<int64_t>(m.points.back().offset_time));
      if (tmax - t_start_ >= window_ns_) publish_scan(tmax);
  }

  // A4 : attacher l’IMU de la fenetre, publier le Scan
  void publish_scan(int64_t t_end) {
    Scan s;
    for (const auto &i : imu_buf_) {
      const int64_t t = imu_ns(i);
      if (t >= t_start_ && t < t_end) s.imu_samples.push_back(i);
    }

      PointCloud2 c;
      c.header.stamp = rclcpp::Time(t_start_);
      c.header.frame_id = "vehicle";
      sensor_msgs::PointCloud2Modifier mod(c);
      mod.setPointCloud2Fields(4,
          "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32,
          "z", 1, PointField::FLOAT32, "t", 1, PointField::FLOAT32);
      mod.resize(pts_.size());
      sensor_msgs::PointCloud2Iterator<float> ix(c, "x"), iy(c, "y"),
                                               iz(c, "z"), it(c, "t");
      for (const auto &p : pts_) {
        *ix = p.x; *iy = p.y; *iz = p.z; *it = p.t;
        ++ix; ++iy; ++iz; ++it;
      }

      s.header = c.header;
      s.cloud = c;
      scan_pub_->publish(s);
      cloud_pub_->publish(c);

      if (++n_scan_ % 10 == 0)
        RCLCPP_INFO(get_logger(), "scan %zu : %zu pts, %zu imu, %.1f ms",
                    n_scan_, pts_.size(), s.imu_samples.size(),
                    (t_end - t_start_) * 1e-6);
      pts_.clear();
  }

  int64_t window_ns_{100000000LL}, imu_off_ns_{0};
  int64_t t_start_{0}, last_base_{0};




     double R_[9], t_[3];
     bool diag_done_{false};
     size_t n_scan_{0};
     std::vector<Pt> pts_;
     std::deque<Imu> imu_buf_;
     rclcpp::Subscription<CustomMsg>::SharedPtr lidar_sub_;
     rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
     rclcpp::Publisher<Scan>::SharedPtr scan_pub_;
     rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AxisA>());
  rclcpp::shutdown();
  return 0;
}
