#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "livox_ros_driver/msg/custom_msg.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "m3dgr_livox_preprocess/livox_filter.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace m3dgr_livox_preprocess {

/// Lifecycle ROS 2 node that decodes, range-filters, and timestamps Livox CustomMsg scans.
class LivoxPreprocessNode : public rclcpp_lifecycle::LifecycleNode {
 public:
  explicit LivoxPreprocessNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~LivoxPreprocessNode() override;

  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;

 private:
  template <typename MsgT>
  void handle_scan(const typename MsgT::ConstSharedPtr& msg);

  void write_stats_json();

  FilterParams filter_params_{};
  std::string input_topic_;
  std::string input_msg_type_;
  std::string output_points_topic_;
  std::string output_custom_topic_;
  std::string output_frame_id_;
  std::string qos_reliability_;
  std::string stats_json_path_;
  bool publish_pointcloud2_{true};
  bool publish_custom_msg_{true};

  bool active_{false};
  bool stats_written_{false};

  std::vector<RawPoint> raw_buf_;
  std::vector<FilteredPoint> filtered_buf_;
  std::vector<std::uint8_t> pc2_bytes_;

  std::vector<double> latencies_us_;
  std::size_t scans_processed_{0};
  std::size_t total_input_points_{0};
  std::size_t total_output_points_{0};
  std::size_t total_dropped_zero_{0};
  std::size_t total_dropped_range_{0};
  std::size_t total_dropped_nonfinite_{0};

  std::chrono::steady_clock::time_point activate_wall_{};
  double activate_cpu_user_s_{0.0};
  double activate_cpu_sys_s_{0.0};

  rclcpp::Subscription<livox_ros_driver::msg::CustomMsg>::SharedPtr sub_v1_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_v2_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pc2_;
  rclcpp_lifecycle::LifecyclePublisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr pub_custom_;
};

}  // namespace m3dgr_livox_preprocess
