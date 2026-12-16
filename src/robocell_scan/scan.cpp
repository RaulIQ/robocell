#include <chrono>
#include <cmath>
#include <deque>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace
{
using Scan = sensor_msgs::msg::LaserScan;
using Clock = std::chrono::steady_clock;

bool valid(const Scan & scan)
{
  return !scan.header.frame_id.empty() &&
    (scan.header.stamp.sec > 0 ||
    (scan.header.stamp.sec == 0 && scan.header.stamp.nanosec > 0)) &&
    !scan.ranges.empty() &&
    (scan.intensities.empty() || scan.intensities.size() == scan.ranges.size()) &&
    std::isfinite(scan.angle_min) && std::isfinite(scan.angle_max) &&
    std::isfinite(scan.angle_increment) && scan.angle_increment != 0 &&
    std::isfinite(scan.range_min) && std::isfinite(scan.range_max) &&
    scan.range_min > 0 && scan.range_max > scan.range_min &&
    scan.time_increment == 0 &&
    std::isfinite(scan.scan_time) && scan.scan_time >= 0;
}

}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("slam_scan");
  const auto input = node->declare_parameter<std::string>("input", "/scan/depth");
  const auto output = node->declare_parameter<std::string>("output", "/scan/slam");
  const auto fixed = node->declare_parameter<std::string>("fixed_frame", "odom");
  const auto capacity = node->declare_parameter<int>("capacity", 32);
  const auto timeout = node->declare_parameter<double>("transform_timeout", 1.5);
  const auto topics = node->get_node_topics_interface();
  if (topics->resolve_topic_name(input) == topics->resolve_topic_name(output) ||
    fixed.empty() || capacity < 1 || !std::isfinite(timeout) || timeout <= 0)
  {
    throw std::invalid_argument("SLAM scan requires distinct topics and positive limits");
  }
  tf2_ros::Buffer buffer(node->get_clock());
  tf2_ros::TransformListener listener(buffer, node, false);
  const auto topic = node->create_publisher<Scan>(output, 10);
  std::deque<std::pair<Scan::ConstSharedPtr, Clock::time_point>> pending;
  const auto source = node->create_subscription<Scan>(
    input, rclcpp::SensorDataQoS(), [&](Scan::ConstSharedPtr scan) {
      if (!valid(*scan)) {
        RCLCPP_WARN(node->get_logger(), "SLAM scan rejected invalid scan metadata");
        return;
      }
      if (pending.size() >= static_cast<std::size_t>(capacity)) {
        pending.pop_front();
        RCLCPP_WARN(node->get_logger(), "SLAM scan queue dropped its oldest depth frame");
      }
      pending.emplace_back(std::move(scan), Clock::now());
    });
  const auto timer = node->create_wall_timer(std::chrono::milliseconds(10), [&]() {
      while (!pending.empty()) {
        const auto & [scan, received] = pending.front();
        if (Clock::now() - received >= std::chrono::duration<double>(timeout)) {
          pending.pop_front();
          RCLCPP_WARN(node->get_logger(), "SLAM scan expired while waiting for odometry TF");
          continue;
        }
        try {
          buffer.lookupTransform(fixed, scan->header.frame_id, rclcpp::Time(scan->header.stamp));
          topic->publish(*scan);
        } catch (const tf2::TransformException &) {
          break;
        }
        pending.pop_front();
      }
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
