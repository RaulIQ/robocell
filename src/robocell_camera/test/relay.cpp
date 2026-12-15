#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/time_reference.hpp>

namespace
{
using namespace std::chrono_literals;
using Image = sensor_msgs::msg::Image;
using Reference = sensor_msgs::msg::TimeReference;
using Factory = rclcpp_components::NodeFactory;

/** Publication times observed on the DDS side of the camera relay. */
struct Times final
{
  int64_t image = 0;
  int64_t diagnostic = 0;
  int64_t source = 0;
  size_t publishers = 0;
};

Times forward(bool profile)
{
  auto context = std::make_shared<rclcpp::Context>();
  const char * arguments[] = {"test_relay", "--ros-args", "--log-level", "fatal"};
  context->init(4, arguments);
  rclcpp::NodeOptions options;
  options.context(context).arguments({
    "--ros-args", "-r", "/sim/camera/image_raw:=/test_relay/input",
    "-r", "/camera/image_raw:=/test_relay/output", "-r", "/profile/source:=/test_relay/source"});
  class_loader::ClassLoader library(RELAY_LIBRARY);
  auto factory = library.createInstance<Factory>(library.getAvailableClasses<Factory>().at(0));
  auto observer = std::make_shared<rclcpp::Node>("test_relay", options);
  options.use_intra_process_comms(true).append_parameter_override("profile", profile);
  auto relay = factory->create_node_instance(options);
  Times times;
  auto input = observer->create_publisher<Image>("/test_relay/input", rclcpp::SensorDataQoS());
  auto output = observer->create_subscription<Image>(
    "/test_relay/output", rclcpp::SensorDataQoS(),
    [&](Image::ConstSharedPtr image, const rclcpp::MessageInfo & info) {
      if (image->header.stamp.nanosec == 173 && image->data == std::vector<uint8_t>{7, 9, 3}) {
        times.image = info.get_rmw_message_info().source_timestamp;
      }
    });
  auto clocks = observer->create_subscription<Reference>(
    "/test_relay/source", 10,
    [&](Reference::ConstSharedPtr reference, const rclcpp::MessageInfo & info) {
      if (reference->header.stamp.nanosec == 173 && reference->header.frame_id == "optical") {
        times.diagnostic = info.get_rmw_message_info().source_timestamp;
        times.source = rclcpp::Time(reference->time_ref).nanoseconds();
      }
    });
  rclcpp::ExecutorOptions settings;
  settings.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(settings);
  executor.add_node(relay.get_node_base_interface());
  executor.add_node(observer);
  const auto deadline = std::chrono::steady_clock::now() + 4s;
  while (std::chrono::steady_clock::now() < deadline &&
    (!input->get_subscription_count() || !output->get_publisher_count() ||
    (profile && !clocks->get_publisher_count())))
  {
    executor.spin_once(10ms);
  }
  Image image;
  image.header.stamp.nanosec = 173;
  image.header.frame_id = "optical";
  image.encoding = "rgb8";
  image.width = image.height = 1;
  image.step = 3;
  image.data = {7, 9, 3};
  input->publish(image);
  while (std::chrono::steady_clock::now() < deadline &&
    (!times.image || (profile && !times.diagnostic)))
  {
    executor.spin_once(10ms);
  }
  times.publishers = clocks->get_publisher_count();
  return times;
}

TEST(Relay, ForwardsTheFrameBeforePublishingItsOriginalClock)
{
  const auto times = forward(true);
  EXPECT_TRUE(times.source > 0 && times.source < times.image && times.image < times.diagnostic)
    << "the relay lost the original clock or delayed RGB delivery behind diagnostics";
}

TEST(Relay, ForwardsPixelsWithoutADiagnosticPublisherWhenProfilingIsOff)
{
  const auto times = forward(false);
  EXPECT_TRUE(times.image > 0 && times.publishers == 0)
    << "the relay dropped the frame or exposed diagnostics while profiling was disabled";
}
}
