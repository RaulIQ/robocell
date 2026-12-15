#include <optional>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/time_reference.hpp>

namespace robocell_follow
{
using Image = sensor_msgs::msg::Image;
using Calibration = sensor_msgs::msg::CameraInfo;
using Reference = sensor_msgs::msg::TimeReference;

/** One DDS subscription forwards a camera stream to local consumers. */
template<typename Message>
class Channel final
{
public:
  Channel(
    rclcpp::Node & node, const std::string & path, const rclcpp::QoS & qos, bool profile)
  : clocks_(profile ?
      std::make_optional(node.create_publisher<Reference>("/profile/source", 10)) :
      std::nullopt),
    output_(node.create_publisher<Message>(path, qos)),
    input_(node.create_subscription<Message>(
        "/sim" + path, qos,
        [this](typename Message::UniquePtr image, const rclcpp::MessageInfo & info) {
          if (clocks_) {
            Reference clock;
            clock.header = image->header;
            clock.time_ref = rclcpp::Time(info.get_rmw_message_info().source_timestamp);
            clocks_.value()->publish(clock);
          }
          output_->publish(std::move(image));
        })) {}

private:
  const std::optional<rclcpp::Publisher<Reference>::SharedPtr> clocks_;
  const typename rclcpp::Publisher<Message>::SharedPtr output_;
  const typename rclcpp::Subscription<Message>::SharedPtr input_;
};

/** Keep an image stream and its calibration on the same camera namespace. */
class Stream final
{
public:
  Stream(
    rclcpp::Node & node, const std::string & path, const rclcpp::QoS & qos, bool profile)
  : image_(node, path + "/image_raw", qos, profile),
    calibration_(node, path + "/camera_info", rclcpp::QoS(10), false) {}

private:
  Channel<Image> image_;
  Channel<Calibration> calibration_;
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

RCLCPP_COMPONENTS_REGISTER_NODE(robocell_follow::Relay)
