#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/time_reference.hpp>

namespace robocell_camera
{
using Image = sensor_msgs::msg::Image;
using Calibration = sensor_msgs::msg::CameraInfo;
using Reference = sensor_msgs::msg::TimeReference;

/** Capture the original DDS time and report it after the local image publication. */
struct Timed final
{
  const rclcpp::Publisher<Image>::SharedPtr output;
  const rclcpp::Publisher<Reference>::SharedPtr clocks;

  void operator()(Image::UniquePtr image, const rclcpp::MessageInfo & info) const
  {
    Reference reference;
    reference.header = image->header;
    reference.time_ref = rclcpp::Time(info.get_rmw_message_info().source_timestamp);
    output->publish(std::move(image));
    clocks->publish(reference);
  }
};

template<typename Message>
auto channel(rclcpp::Node & node, const std::string & path, const rclcpp::QoS & qos)
{
  return node.create_subscription<Message>(
    "/sim" + path, qos,
    [output = node.create_publisher<Message>(path, qos)](typename Message::UniquePtr message) {
      output->publish(std::move(message));
    });
}

auto profiled(rclcpp::Node & node, const std::string & path, const rclcpp::QoS & qos)
{
  return node.create_subscription<Image>(
    "/sim" + path, qos,
    Timed{node.create_publisher<Image>(path, qos),
      node.create_publisher<Reference>("/profile/source", 10)});
}

/** Keep an image stream and its calibration on the same camera namespace. */
class Stream final
{
public:
  Stream(
    rclcpp::Node & node, const std::string & path, const rclcpp::QoS & qos, bool profile)
  : image_(profile ? profiled(node, path + "/image_raw", qos) :
      channel<Image>(node, path + "/image_raw", qos)),
    calibration_(channel<Calibration>(node, path + "/camera_info", rclcpp::QoS(10))) {}

private:
  const rclcpp::Subscription<Image>::SharedPtr image_;
  const rclcpp::Subscription<Calibration>::SharedPtr calibration_;
};

/** Shares raw camera frames inside the RGB-D component container. */
class Relay final
{
public:
  explicit Relay(const rclcpp::NodeOptions & options)
  : node_("camera_relay", options),
    rgb_(node_, "/camera", rclcpp::SensorDataQoS(), node_.declare_parameter("profile", false)),
    depth_(node_, "/camera/depth", rclcpp::QoS(5), false) {}

  auto get_node_base_interface()
  {
    return node_.get_node_base_interface();
  }

private:
  rclcpp::Node node_;
  Stream rgb_;
  Stream depth_;
};
}

RCLCPP_COMPONENTS_REGISTER_NODE(robocell_camera::Relay)
