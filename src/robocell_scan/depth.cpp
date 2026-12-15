#include <stdexcept>
#include <string>
#include <utility>

#include <depthimage_to_laserscan/DepthImageToLaserScan.hpp>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace robocell_scan
{
using Image = sensor_msgs::msg::Image;
using Calibration = sensor_msgs::msg::CameraInfo;
using Scan = sensor_msgs::msg::LaserScan;
using Pair = message_filters::sync_policies::ExactTime<Image, Calibration>;

/** Match read-only frames to their depth calibration by acquisition time. */
class Frames final
{
public:
  explicit Frames(rclcpp::Node & node)
  : sync(Pair(5)),
    images_(node.create_subscription<Image>(
        "depth", rclcpp::SensorDataQoS(),
        [this](Image::ConstSharedPtr image) {sync.add<0>(image);})),
    calibration_(node.create_subscription<Calibration>(
        "depth_camera_info", rclcpp::QoS(10),
        [this](Calibration::ConstSharedPtr info) {sync.add<1>(info);})) {}

  message_filters::Synchronizer<Pair> sync;

private:
  const rclcpp::Subscription<Image>::SharedPtr images_;
  const rclcpp::Subscription<Calibration>::SharedPtr calibration_;
};

/** Project the original depth band into the navigation scan without owning the pixels. */
class Depth final
{
public:
  explicit Depth(const rclcpp::NodeOptions & options)
  : node_("depth_scan", options),
    projection_(
      node_.declare_parameter("scan_time", 0.034),
      node_.declare_parameter("range_min", 0.45),
      node_.declare_parameter("range_max", 4.25),
      node_.declare_parameter("scan_height", 33),
      node_.declare_parameter<std::string>("output_frame", "camera_depth_frame")),
    scans_(node_.create_publisher<Scan>("scan", 10)),
    frames_(node_)
  {
    frames_.sync.registerCallback(&Depth::project, this);
  }

  auto get_node_base_interface()
  {
    return node_.get_node_base_interface();
  }

private:
  void project(const Image::ConstSharedPtr & image, const Calibration::ConstSharedPtr & info)
  {
    Scan::UniquePtr scan;
    try {
      scan = projection_.convert_msg(image, info);
    } catch (const std::runtime_error & error) {
      RCLCPP_WARN(
        node_.get_logger(), "Skipping depth scan at %d.%09u because %s",
        image->header.stamp.sec, image->header.stamp.nanosec, error.what());
      return;
    }
    scans_->publish(std::move(scan));
  }

  rclcpp::Node node_;
  depthimage_to_laserscan::DepthImageToLaserScan projection_;
  const rclcpp::Publisher<Scan>::SharedPtr scans_;
  Frames frames_;
};
}

RCLCPP_COMPONENTS_REGISTER_NODE(robocell_scan::Depth)
