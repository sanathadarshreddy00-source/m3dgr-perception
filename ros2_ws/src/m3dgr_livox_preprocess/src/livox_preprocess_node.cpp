#include "m3dgr_livox_preprocess/livox_preprocess_node.hpp"

#include <sys/resource.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace m3dgr_livox_preprocess {
namespace {

std::pair<double, double> read_process_cpu_times_s() {
  struct rusage ru {};
  if (getrusage(RUSAGE_SELF, &ru) != 0) {
    return {0.0, 0.0};
  }
  const double user_s =
      static_cast<double>(ru.ru_utime.tv_sec) + static_cast<double>(ru.ru_utime.tv_usec) * 1e-6;
  const double sys_s =
      static_cast<double>(ru.ru_stime.tv_sec) + static_cast<double>(ru.ru_stime.tv_usec) * 1e-6;
  return {user_s, sys_s};
}

std::size_t read_peak_rss_kb() {
  std::ifstream status_file("/proc/self/status");
  std::string line;
  while (std::getline(status_file, line)) {
    if (line.rfind("VmHWM:", 0) == 0) {
      std::istringstream iss(line.substr(6));
      std::size_t kb = 0;
      iss >> kb;
      return kb;
    }
  }
  return 0;
}

std::vector<sensor_msgs::msg::PointField> make_pointcloud2_fields() {
  const std::pair<const char*, std::uint32_t> defs[5] = {
      {"x", 0U}, {"y", 4U}, {"z", 8U}, {"intensity", 12U}, {"time", 16U},
  };
  std::vector<sensor_msgs::msg::PointField> fields;
  fields.reserve(5);
  for (const auto& def : defs) {
    sensor_msgs::msg::PointField f;
    f.name = def.first;
    f.offset = def.second;
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1U;
    fields.push_back(f);
  }
  return fields;
}

}  // namespace

LivoxPreprocessNode::LivoxPreprocessNode(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("m3dgr_livox_preprocess", options) {
  declare_parameter<std::string>("input_topic", "/livox/mid360/lidar");
  declare_parameter<std::string>("input_msg_type", "v2");
  declare_parameter<std::string>("output_points_topic", "/livox/mid360/points_filtered");
  declare_parameter<std::string>("output_custom_topic", "/livox/mid360/lidar_filtered");
  declare_parameter<std::string>("output_frame_id", "mid360_lidar");
  declare_parameter<double>("min_range_m", 1.0);
  declare_parameter<double>("max_range_m", 100.0);
  declare_parameter<double>("voxel_size_m", 0.0);
  declare_parameter<std::string>("qos_reliability", "reliable");
  declare_parameter<bool>("publish_pointcloud2", true);
  declare_parameter<bool>("publish_custom_msg", true);
  declare_parameter<std::string>("stats_json_path", "");
}

LivoxPreprocessNode::~LivoxPreprocessNode() {
  if (!stats_written_ && !stats_json_path_.empty() && scans_processed_ > 0U) {
    write_stats_json();
  }
}

LivoxPreprocessNode::CallbackReturn LivoxPreprocessNode::on_configure(
    const rclcpp_lifecycle::State& /*state*/) {
  input_topic_ = get_parameter("input_topic").as_string();
  input_msg_type_ = get_parameter("input_msg_type").as_string();
  output_points_topic_ = get_parameter("output_points_topic").as_string();
  output_custom_topic_ = get_parameter("output_custom_topic").as_string();
  output_frame_id_ = get_parameter("output_frame_id").as_string();
  filter_params_.min_range_m = static_cast<float>(get_parameter("min_range_m").as_double());
  filter_params_.max_range_m = static_cast<float>(get_parameter("max_range_m").as_double());
  filter_params_.voxel_size_m = static_cast<float>(get_parameter("voxel_size_m").as_double());
  qos_reliability_ = get_parameter("qos_reliability").as_string();
  publish_pointcloud2_ = get_parameter("publish_pointcloud2").as_bool();
  publish_custom_msg_ = get_parameter("publish_custom_msg").as_bool();
  stats_json_path_ = get_parameter("stats_json_path").as_string();

  if (input_msg_type_ != "v1" && input_msg_type_ != "v2") {
    RCLCPP_ERROR(get_logger(), "Invalid input_msg_type '%s' (expected 'v1' or 'v2')",
                 input_msg_type_.c_str());
    return CallbackReturn::FAILURE;
  }
  if (filter_params_.min_range_m < 0.0F ||
      filter_params_.max_range_m <= filter_params_.min_range_m) {
    RCLCPP_ERROR(get_logger(), "Invalid range thresholds: min=%.3f max=%.3f",
                 filter_params_.min_range_m, filter_params_.max_range_m);
    return CallbackReturn::FAILURE;
  }
  if (qos_reliability_ != "reliable" && qos_reliability_ != "best_effort") {
    RCLCPP_ERROR(get_logger(), "Invalid qos_reliability '%s' (expected 'reliable'/'best_effort')",
                 qos_reliability_.c_str());
    return CallbackReturn::FAILURE;
  }

  rclcpp::QoS qos(rclcpp::KeepLast(50));
  if (qos_reliability_ == "best_effort") {
    qos.best_effort();
  } else {
    qos.reliable();
  }

  if (publish_pointcloud2_) {
    pub_pc2_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_points_topic_, qos);
  }
  if (publish_custom_msg_) {
    pub_custom_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(output_custom_topic_, qos);
  }

  if (input_msg_type_ == "v1") {
    sub_v1_ = create_subscription<livox_ros_driver::msg::CustomMsg>(
        input_topic_, qos, [this](const livox_ros_driver::msg::CustomMsg::ConstSharedPtr& msg) {
          handle_scan<livox_ros_driver::msg::CustomMsg>(msg);
        });
  } else {
    sub_v2_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        input_topic_, qos, [this](const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr& msg) {
          handle_scan<livox_ros_driver2::msg::CustomMsg>(msg);
        });
  }

  RCLCPP_INFO(get_logger(),
              "Configured LivoxPreprocessNode: %s (%s) -> range [%.2f, %.2f] m, voxel=%.2f m",
              input_topic_.c_str(), input_msg_type_.c_str(), filter_params_.min_range_m,
              filter_params_.max_range_m, filter_params_.voxel_size_m);
  return CallbackReturn::SUCCESS;
}

LivoxPreprocessNode::CallbackReturn LivoxPreprocessNode::on_activate(
    const rclcpp_lifecycle::State& /*state*/) {
  if (pub_pc2_) {
    pub_pc2_->on_activate();
  }
  if (pub_custom_) {
    pub_custom_->on_activate();
  }
  scans_processed_ = 0U;
  total_input_points_ = 0U;
  total_output_points_ = 0U;
  total_dropped_zero_ = 0U;
  total_dropped_range_ = 0U;
  total_dropped_nonfinite_ = 0U;
  latencies_us_.clear();
  stats_written_ = false;
  activate_wall_ = std::chrono::steady_clock::now();
  std::tie(activate_cpu_user_s_, activate_cpu_sys_s_) = read_process_cpu_times_s();
  active_ = true;
  RCLCPP_INFO(get_logger(), "Activated LivoxPreprocessNode");
  return CallbackReturn::SUCCESS;
}

LivoxPreprocessNode::CallbackReturn LivoxPreprocessNode::on_deactivate(
    const rclcpp_lifecycle::State& /*state*/) {
  active_ = false;
  if (pub_pc2_) {
    pub_pc2_->on_deactivate();
  }
  if (pub_custom_) {
    pub_custom_->on_deactivate();
  }
  write_stats_json();
  RCLCPP_INFO(get_logger(), "Deactivated after %zu scans", scans_processed_);
  return CallbackReturn::SUCCESS;
}

LivoxPreprocessNode::CallbackReturn LivoxPreprocessNode::on_cleanup(
    const rclcpp_lifecycle::State& /*state*/) {
  active_ = false;
  sub_v1_.reset();
  sub_v2_.reset();
  pub_pc2_.reset();
  pub_custom_.reset();
  return CallbackReturn::SUCCESS;
}

LivoxPreprocessNode::CallbackReturn LivoxPreprocessNode::on_shutdown(
    const rclcpp_lifecycle::State& /*state*/) {
  active_ = false;
  if (!stats_written_ && scans_processed_ > 0U) {
    write_stats_json();
  }
  sub_v1_.reset();
  sub_v2_.reset();
  pub_pc2_.reset();
  pub_custom_.reset();
  return CallbackReturn::SUCCESS;
}

template <typename MsgT>
void LivoxPreprocessNode::handle_scan(const typename MsgT::ConstSharedPtr& msg) {
  if (!active_) {
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();

  const std::size_t n_pts = msg->points.size();
  raw_buf_.resize(n_pts);
  for (std::size_t i = 0U; i < n_pts; ++i) {
    const auto& src = msg->points[i];
    raw_buf_[i] = RawPoint{
        src.offset_time, src.x, src.y, src.z, src.reflectivity, src.tag, src.line,
    };
  }

  const FilterStats scan_stats =
      filter_points(raw_buf_.data(), raw_buf_.size(), filter_params_, filtered_buf_);

  if (publish_pointcloud2_ && pub_pc2_ && pub_pc2_->is_activated()) {
    static const auto kFields = make_pointcloud2_fields();
    pack_pointcloud2_bytes(filtered_buf_, pc2_bytes_);
    auto pc2 = std::make_unique<sensor_msgs::msg::PointCloud2>();
    pc2->header.stamp = msg->header.stamp;
    pc2->header.frame_id = output_frame_id_;
    pc2->height = 1U;
    pc2->width = static_cast<std::uint32_t>(filtered_buf_.size());
    pc2->fields = kFields;
    pc2->is_bigendian = false;
    pc2->point_step = static_cast<std::uint32_t>(kPointCloud2PointStep);
    pc2->row_step = pc2->width * pc2->point_step;
    pc2->data = std::move(pc2_bytes_);
    pc2->is_dense = true;
    pub_pc2_->publish(std::move(pc2));
    // Reclaim buffer capacity cleanly for next scan after move if needed.
    pc2_bytes_.clear();
  }

  if (publish_custom_msg_ && pub_custom_ && pub_custom_->is_activated()) {
    auto custom = std::make_unique<livox_ros_driver2::msg::CustomMsg>();
    custom->header.stamp = msg->header.stamp;
    custom->header.frame_id = output_frame_id_;
    custom->timebase = msg->timebase;
    custom->lidar_id = msg->lidar_id;
    custom->rsvd = msg->rsvd;
    custom->point_num = static_cast<std::uint32_t>(filtered_buf_.size());
    custom->points.resize(filtered_buf_.size());
    for (std::size_t i = 0U; i < filtered_buf_.size(); ++i) {
      const auto& fp = filtered_buf_[i];
      auto& dst = custom->points[i];
      dst.offset_time = fp.offset_time_ns;
      dst.x = fp.x;
      dst.y = fp.y;
      dst.z = fp.z;
      dst.reflectivity = fp.reflectivity;
      dst.tag = fp.tag;
      dst.line = fp.line;
    }
    pub_custom_->publish(std::move(custom));
  }

  const auto t1 = std::chrono::steady_clock::now();
  const double dt_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
  latencies_us_.push_back(dt_us);
  ++scans_processed_;
  total_input_points_ += scan_stats.n_input;
  total_output_points_ += scan_stats.n_output;
  total_dropped_zero_ += scan_stats.n_dropped_zero;
  total_dropped_range_ += scan_stats.n_dropped_range;
  total_dropped_nonfinite_ += scan_stats.n_dropped_nonfinite;
}

void LivoxPreprocessNode::write_stats_json() {
  stats_written_ = true;
  if (stats_json_path_.empty()) {
    return;
  }

  const auto now_wall = std::chrono::steady_clock::now();
  const double wall_s = std::chrono::duration<double>(now_wall - activate_wall_).count();
  const auto [cpu_u1, cpu_s1] = read_process_cpu_times_s();
  const double cpu_user_s = cpu_u1 - activate_cpu_user_s_;
  const double cpu_sys_s = cpu_s1 - activate_cpu_sys_s_;
  const std::size_t peak_rss_kb = read_peak_rss_kb();
  const LatencySummary lat = summarize_latencies(latencies_us_);

  const std::filesystem::path out_path(stats_json_path_);
  if (out_path.has_parent_path()) {
    std::error_code ec;
    std::filesystem::create_directories(out_path.parent_path(), ec);
  }

  std::ofstream ofs(out_path);
  if (!ofs.is_open()) {
    RCLCPP_WARN(get_logger(), "Failed to open stats_json_path: %s", stats_json_path_.c_str());
    return;
  }

  ofs << std::fixed << std::setprecision(3) << "{\n"
      << "  \"implementation\": \"cpp\",\n"
      << "  \"input_topic\": \"" << input_topic_ << "\",\n"
      << "  \"input_msg_type\": \"" << input_msg_type_ << "\",\n"
      << "  \"scans_processed\": " << scans_processed_ << ",\n"
      << "  \"total_input_points\": " << total_input_points_ << ",\n"
      << "  \"total_output_points\": " << total_output_points_ << ",\n"
      << "  \"total_dropped_zero\": " << total_dropped_zero_ << ",\n"
      << "  \"total_dropped_range\": " << total_dropped_range_ << ",\n"
      << "  \"total_dropped_nonfinite\": " << total_dropped_nonfinite_ << ",\n"
      << "  \"wall_s\": " << wall_s << ",\n"
      << "  \"cpu_user_s\": " << cpu_user_s << ",\n"
      << "  \"cpu_sys_s\": " << cpu_sys_s << ",\n"
      << "  \"peak_rss_kb\": " << peak_rss_kb << ",\n"
      << "  \"latency_us\": {\n"
      << "    \"count\": " << lat.count << ",\n"
      << "    \"min_us\": " << lat.min_us << ",\n"
      << "    \"mean_us\": " << lat.mean_us << ",\n"
      << "    \"median_us\": " << lat.median_us << ",\n"
      << "    \"p95_us\": " << lat.p95_us << ",\n"
      << "    \"p99_us\": " << lat.p99_us << ",\n"
      << "    \"max_us\": " << lat.max_us << "\n"
      << "  }\n"
      << "}\n";
}

}  // namespace m3dgr_livox_preprocess

RCLCPP_COMPONENTS_REGISTER_NODE(m3dgr_livox_preprocess::LivoxPreprocessNode)
