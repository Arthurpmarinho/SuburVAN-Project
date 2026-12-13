#include <cstdint>
#include <deque>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

using livox_ros_driver2::msg::CustomMsg;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

struct Pt { float x, y, z, t; };  // t = secondes depuis le debut du scan

class AxisA : public rclcpp::Node {
public:
  AxisA() : Node("axis_a") {
    window_ns_ = static_cast<int64_t>(declare_parameter<int>("window_ms", 100)) * 1000000LL;
    gap_ns_    = static_cast<int64_t>(declare_parameter<int>("max_gap_ms", 50)) * 1000000LL;
    imu_off_ns_ = declare_parameter<int64_t>("imu_offset_ns", 0);
    frame_id_  = declare_parameter<std::string>("frame_id", "vehicle");
    auto R = declare_parameter<std::vector<double>>(
        "extrinsic_R", std::vector<double>{1.0,0.0,0.0, 0.0,1.0,0.0, 0.0,0.0,1.0});
    auto T = declare_parameter<std::vector<double>>(
        "extrinsic_t", std::vector<double>{0.0,0.0,0.0});
    for (int i = 0; i < 9; ++i) R_[i] = R.at(i);
    for (int i = 0; i < 3; ++i) t_[i] = T.at(i);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(2000)).best_effort();
    lidar_sub_ = create_subscription<CustomMsg>(
        "/livox/lidar", qos, [this](CustomMsg::ConstSharedPtr m) { on_lidar(*m); });
    imu_sub_ = create_subscription<Imu>(
        "/livox/imu", qos, [this](Imu::ConstSharedPtr m) { on_imu(*m); });
    cloud_pub_ = create_publisher<PointCloud2>("/axis_a/cloud", 10);
    imu_pub_   = create_publisher<Imu>("/axis_a/imu", 1000);
    RCLCPP_INFO(get_logger(), "axis_a demarre : fenetre %ld ms, imu_offset %ld ns",
                static_cast<long>(window_ns_ / 1000000LL), static_cast<long>(imu_off_ns_));
  }

private:
  // IMU : horloge corrigee, republiee, et tampon de 2 s pour le diagnostic
  void on_imu(const Imu &m) {
    const int64_t t = static_cast<int64_t>(m.header.stamp.sec) * 1000000000LL
                      + m.header.stamp.nanosec + imu_off_ns_;
    Imu out = m;
    out.header.stamp.sec = static_cast<int32_t>(t / 1000000000LL);
    out.header.stamp.nanosec = static_cast<uint32_t>(t % 1000000000LL);
    imu_pub_->publish(out);
    imu_buf_.push_back(t);
    while (!imu_buf_.empty() && t - imu_buf_.front() > 2000000000LL) imu_buf_.pop_front();
  }

  // A1 datation par point, A2 repere vehicule, A3 decoupe a 100 ms
  void on_lidar(const CustomMsg &m) {
    const int64_t base = static_cast<int64_t>(m.timebase);

    if (!first_logged_) {
      RCLCPP_INFO(get_logger(), "1er message lidar : lidar_id=%d point_num=%u timebase=%ld",
                  m.lidar_id, m.point_num, static_cast<long>(base));
      first_logged_ = true;
    }
    if (!diag_done_ && !imu_buf_.empty()) {
      RCLCPP_INFO(get_logger(),
          "diag horloges : lidar - imu = %.3f s (si grand : regler imu_offset_ns)",
          (base - imu_buf_.back()) * 1e-9);
      diag_done_ = true;
    }

    if (!pts_.empty() && base - last_base_ > gap_ns_) {
      ++n_gap_;
      RCLCPP_WARN(get_logger(), "trou de %.1f ms : scan en cours abandonne (total %zu)",
                  (base - last_base_) * 1e-6, n_gap_);
      pts_.clear();
    }
    if (pts_.empty()) t_start_ = base;
    last_base_ = base;

    for (const auto &p : m.points) {
      const double x = R_[0]*p.x + R_[1]*p.y + R_[2]*p.z + t_[0];
      const double y = R_[3]*p.x + R_[4]*p.y + R_[5]*p.z + t_[1];
      const double z = R_[6]*p.x + R_[7]*p.y + R_[8]*p.z + t_[2];
      const int64_t t = base + static_cast<int64_t>(p.offset_time);
      pts_.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z),
                      static_cast<float>((t - t_start_) * 1e-9)});
    }

    const int64_t tmax = base +
        (m.points.empty() ? 0 : static_cast<int64_t>(m.points.back().offset_time));
    if (tmax - t_start_ >= window_ns_) publish_scan(tmax);
  }

  // A4 : publier le Format 1 (PointCloud2 x y z t)
  void publish_scan(int64_t t_end) {
    size_t n_imu = 0;
    for (const auto t : imu_buf_) if (t >= t_start_ && t < t_end) ++n_imu;

    PointCloud2 c;
    c.header.stamp = rclcpp::Time(t_start_);
    c.header.frame_id = frame_id_;
    sensor_msgs::PointCloud2Modifier mod(c);
    mod.setPointCloud2Fields(4,
        "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32,
        "z", 1, PointField::FLOAT32, "t", 1, PointField::FLOAT32);
    mod.resize(pts_.size());
    sensor_msgs::PointCloud2Iterator<float> ix(c, "x"), iy(c, "y"), iz(c, "z"), it(c, "t");
    for (const auto &p : pts_) {
      *ix = p.x; *iy = p.y; *iz = p.z; *it = p.t;
      ++ix; ++iy; ++iz; ++it;
    }
    cloud_pub_->publish(c);

    if (++n_scan_ % 10 == 0)
      RCLCPP_INFO(get_logger(), "scan %zu : %zu pts, %zu imu dans la fenetre, %.1f ms, trous=%zu",
                  n_scan_, pts_.size(), n_imu, (t_end - t_start_) * 1e-6, n_gap_);
    pts_.clear();
  }

  int64_t window_ns_{100000000LL}, gap_ns_{50000000LL}, imu_off_ns_{0};
  int64_t t_start_{0}, last_base_{0};
  double R_[9], t_[3];
  std::string frame_id_;
  bool first_logged_{false}, diag_done_{false};
  size_t n_scan_{0}, n_gap_{0};
  std::vector<Pt> pts_;
  std::deque<int64_t> imu_buf_;
  rclcpp::Subscription<CustomMsg>::SharedPtr lidar_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<Imu>::SharedPtr imu_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AxisA>());
  rclcpp::shutdown();
  return 0;
}
