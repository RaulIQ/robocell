#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace
{
using Image = sensor_msgs::msg::Image;
using Calibration = sensor_msgs::msg::CameraInfo;
using Scan = sensor_msgs::msg::LaserScan;
using Factory = rclcpp_components::NodeFactory;

TEST(Depth, ProjectsTheNextFrameAfterAnUnsupportedEncoding)
{
  auto context = std::make_shared<rclcpp::Context>();
  const char * arguments[] = {"test_depth", "--ros-args", "--log-level", "fatal"};
  context->init(4, arguments);
  rclcpp::NodeOptions options;
  options.context(context).use_intra_process_comms(true);
  options.arguments({"--ros-args", "-r", "__ns:=/test_depth"});
  class_loader::ClassLoader library(DEPTH_LIBRARY);
  auto factory = library.createInstance<Factory>(library.getAvailableClasses<Factory>().at(0));
  auto depth = factory->create_node_instance(options);
  auto camera = std::make_shared<rclcpp::Node>("camera", options);
  const auto images = camera->create_publisher<Image>("depth", rclcpp::SensorDataQoS());
  const auto calibration = camera->create_publisher<Calibration>("depth_camera_info", 10);
  std::vector<uint32_t> stamps;
  const auto scans = camera->create_subscription<Scan>(
    "scan", 10, [&](Scan::ConstSharedPtr scan) {stamps.push_back(scan->header.stamp.nanosec);});
  rclcpp::ExecutorOptions settings;
  settings.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(settings);
  executor.add_node(depth.get_node_base_interface());
  executor.add_node(camera);
  Calibration info;
  info.header.frame_id = "depth_optical";
  info.width = 64;
  info.height = 48;
  info.distortion_model = "plumb_bob";
  info.k = {56, 0, 32, 0, 56, 24, 0, 0, 1};
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  info.p = {56, 0, 32, 0, 0, 56, 24, 0, 0, 0, 1, 0};
  const auto send = [&](uint32_t stamp, const std::string & encoding) {
      info.header.stamp.nanosec = stamp;
      Image image;
      image.header = info.header;
      image.width = info.width;
      image.height = info.height;
      image.encoding = encoding;
      image.step = 2 * image.width;
      image.data.assign(image.step * image.height, 5);
      calibration->publish(info);
      images->publish(image);
      executor.spin_all(std::chrono::seconds(1));
    };
  send(317, "mono16");
  send(593, "16UC1");
  EXPECT_EQ(stamps, std::vector<uint32_t>{593})
    << "the component published the invalid frame or lost the following scan";
}
}
