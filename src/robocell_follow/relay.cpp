#include <chrono>
#include <cstdlib>
#include <optional>
#include <string>
#include <utility>
#include <variant>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/time_reference.hpp>

#include "ring.hpp"

namespace robocell_follow
{
using Image = sensor_msgs::msg::Image;
using Calibration = sensor_msgs::msg::CameraInfo;
using Reference = sensor_msgs::msg::TimeReference;

std::string directory()
{
  const auto path = std::getenv("ROBOCELL_CAMERA_MEMORY");
  return path ? path : "";
}

/** Forward one simulator stream from DDS or a local camera ring. */
template<typename Message>
class Channel final
{
  using Input = std::variant<typename rclcpp::Subscription<Message>::SharedPtr, Ring<Message>>;

public:
  Channel(
    rclcpp::Node & node, const std::string & path, const rclcpp::QoS & qos,
    const std::string & file, size_t capacity, bool profile)
  : clocks_(profile ?
      std::make_optional(node.create_publisher<Reference>("/profile/source", 10)) :
      std::nullopt),
    output_(node.create_publisher<Message>(path, qos)),
    input_(receive(node, path, qos, file, capacity)) {}

  void drain()
  {
    std::get<Ring<Message>>(input_).drain(
      [this](typename Message::UniquePtr image, uint64_t clock) {
        send(std::move(image), clock);
      });
  }

private:
  Input receive(
    rclcpp::Node & node, const std::string & path, const rclcpp::QoS & qos,
    const std::string & file, size_t capacity)
  {
    if (!file.empty()) {
      return Input(std::in_place_type<Ring<Message>>, file, capacity);
    }
    return node.create_subscription<Message>(
      "/sim" + path, qos,
      [this](typename Message::UniquePtr image, const rclcpp::MessageInfo & info) {
        send(std::move(image), info.get_rmw_message_info().source_timestamp);
      });
  }

  void send(typename Message::UniquePtr image, int64_t time) const
  {
    if (clocks_) {
      Reference clock;
      clock.header = image->header;
      clock.time_ref = rclcpp::Time(time);
      clocks_.value()->publish(clock);
    }
    output_->publish(std::move(image));
  }

  const std::optional<rclcpp::Publisher<Reference>::SharedPtr> clocks_;
  const typename rclcpp::Publisher<Message>::SharedPtr output_;
  Input input_;
};

/** Keep an image stream and its calibration on the same camera namespace. */
class Stream final
{
public:
  Stream(
    rclcpp::Node & node, const std::string & path, const rclcpp::QoS & qos,
    const std::string & file, size_t capacity, bool profile)
  : image_(node, path + "/image_raw", qos, file, capacity, profile),
    calibration_(node, path + "/camera_info", rclcpp::QoS(10),
      file.empty() ? "" : file + "_info", 0, false) {}

  void drain()
  {
    image_.drain();
    calibration_.drain();
  }

private:
  Channel<Image> image_;
  Channel<Calibration> calibration_;
};

/** Shares raw camera frames inside the RGB-D component container. */
class Relay final
{
public:
  explicit Relay(const rclcpp::NodeOptions & options)
  : Relay(options, directory()) {}

  auto get_node_base_interface()
  {
    return node_.get_node_base_interface();
  }

private:
  Relay(const rclcpp::NodeOptions & options, const std::string & memory)
  : node_("camera_relay", options),
    rgb_(node_, "/camera", rclcpp::SensorDataQoS(), memory.empty() ? "" : memory + "/rgb",
      1920 * 1080 * 3, node_.declare_parameter("profile", false)),
    depth_(node_, "/camera/depth", rclcpp::QoS(5), memory.empty() ? "" : memory + "/depth",
      1280 * 720 * 2, false),
    timer_(!memory.empty() ?
      std::make_optional(node_.create_wall_timer(std::chrono::milliseconds(1), [this]() {
          rgb_.drain();
          depth_.drain();
        })) : std::nullopt) {}

  rclcpp::Node node_;
  Stream rgb_;
  Stream depth_;
  const std::optional<rclcpp::TimerBase::SharedPtr> timer_;
};
}

RCLCPP_COMPONENTS_REGISTER_NODE(robocell_follow::Relay)
