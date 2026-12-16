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
  std::deque<std::pair<Scan::ConstSharedPtr, rclcpp::Time>> pending;
  rclcpp::Time published(0, 0, RCL_ROS_TIME);
  auto previous = node->now();
  const auto clock = [&]() {
      const auto now = node->now();
      if (now < previous) {
        pending.clear();
        published = rclcpp::Time(0, 0, RCL_ROS_TIME);
      }
      previous = now;
      return now;
    };
  const auto source = node->create_subscription<Scan>(
    input, rclcpp::SensorDataQoS(), [&](Scan::ConstSharedPtr scan) {
      if (!valid(*scan)) {
        RCLCPP_WARN(node->get_logger(), "SLAM scan rejected invalid scan metadata");
        return;
      }
      const auto received = clock();
      if (rclcpp::Time(scan->header.stamp) <= published) {
        return;
      }
      if (pending.size() >= static_cast<std::size_t>(capacity)) {
        pending.pop_front();
        RCLCPP_WARN(node->get_logger(), "SLAM scan queue dropped its oldest depth frame");
      }
      pending.emplace_back(std::move(scan), received);
    });
  const auto timer = node->create_wall_timer(std::chrono::milliseconds(10), [&]() {
        const auto now = clock();
        auto frame = pending.begin();
        while (frame != pending.end()) {
          const auto & [scan, received] = *frame;
          const rclcpp::Time stamp(scan->header.stamp);
          if ((now - received).seconds() >= timeout) {
            frame = pending.erase(frame);
            RCLCPP_WARN(node->get_logger(), "SLAM scan expired while waiting for odometry TF");
          } else if (stamp <= published) {
            frame = pending.erase(frame);
          } else if (buffer.canTransform(fixed, scan->header.frame_id, stamp)) {
            topic->publish(*scan);
            published = stamp;
            frame = pending.erase(frame);
          } else {
            ++frame;
          }
        }
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
