#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <gtest/gtest.h>
#include <opencv2/aruco.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>

namespace
{
using namespace std::chrono_literals;
using Factory = rclcpp_components::NodeFactory;
using Image = sensor_msgs::msg::Image;
using Calibration = sensor_msgs::msg::CameraInfo;
using Clock = rosgraph_msgs::msg::Clock;
using Pose = geometry_msgs::msg::PoseStamped;
using Status = std_msgs::msg::String;

std::vector<std::string> observe(int64_t age)
{
  auto context = std::make_shared<rclcpp::Context>();
  const char * arguments[] = {"test_aruco", "--ros-args", "--log-level", "fatal"};
  context->init(4, arguments);
  rclcpp::NodeOptions options;
  options.context(context).use_intra_process_comms(true).use_clock_thread(false);
  auto node = std::make_shared<rclcpp::Node>("test_aruco", options);
  options.append_parameter_override("use_sim_time", true).append_parameter_override("profile", true);
  class_loader::ClassLoader library(ARUCO_LIBRARY);
  auto factory = library.createInstance<Factory>(library.getAvailableClasses<Factory>().at(0));
  auto camera = factory->create_node_instance(options);
  auto time = node->create_publisher<Clock>("/clock", rclcpp::ClockQoS());
  auto rgb = node->create_publisher<Image>("/camera/image_raw", rclcpp::SensorDataQoS());
  auto depth = node->create_publisher<Image>(
    "/camera/depth_registered/image_raw", rclcpp::SensorDataQoS());
  auto info = node->create_publisher<Calibration>("/camera/camera_info", rclcpp::SensorDataQoS());
  std::vector<std::string> events;
  auto status = node->create_subscription<Status>(
    "/target/status", 1, [&](Status::ConstSharedPtr message) {
      if (message->data != "waiting") {
        events.push_back(message->data);
      }
    });
  auto poses = node->create_subscription<Pose>(
    "/profile/camera", 10, [&](Pose::ConstSharedPtr pose) {
      events.push_back(std::to_string(rclcpp::Time(pose->header.stamp).nanoseconds()));
    });
  rclcpp::ExecutorOptions settings;
  settings.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(settings);
  executor.add_node(camera.get_node_base_interface());
  executor.add_node(node);
  Clock clock;
  clock.clock = rclcpp::Time(12370000000);
  time->publish(clock);
  executor.spin_all(200ms);
  Calibration calibration;
  calibration.header.frame_id = "optical";
  calibration.header.stamp = rclcpp::Time(12370000000 - age);
  calibration.k = {180, 0, 80, 0, 175, 60, 0, 0, 1};
  cv::Mat image(120, 160, CV_8U, cv::Scalar(255));
  cv::aruco::drawMarker(
    cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), 0, 65,
    image(cv::Rect(45, 25, 65, 65)));
  cv::cvtColor(image, image, cv::COLOR_GRAY2RGB);
  const cv::Mat ranges(image.size(), CV_16U, cv::Scalar(1347));
  for (int attempt = 0; attempt < 2; ++attempt) {
    rgb->publish(*cv_bridge::CvImage(calibration.header, "rgb8", image).toImageMsg());
    depth->publish(*cv_bridge::CvImage(calibration.header, "16UC1", ranges).toImageMsg());
    info->publish(calibration);
    executor.spin_all(200ms);
  }
  return events;
}

TEST(Aruco, RejectsFramesBeyondTheAllowedClockSkew)
{
  EXPECT_EQ(observe(-10001000), std::vector<std::string>{"stale"})
    << "the camera did not report excessive clock skew";
}

TEST(Aruco, DetectsFramesTenMillisecondsAheadOfTheClock)
{
  EXPECT_EQ(observe(-10000000), std::vector<std::string>(2, "12380000000"))
    << "the camera did not accept the allowed clock skew";
}

TEST(Aruco, DetectsFramesAtTheCurrentTime)
{
  EXPECT_EQ(observe(0), std::vector<std::string>(2, "12370000000"))
    << "the camera did not accept current frames";
}

TEST(Aruco, DetectsFramesAtHalfASecond)
{
  EXPECT_EQ(observe(500000000), std::vector<std::string>(2, "11870000000"))
    << "the camera did not preserve frames at the deadline while paused";
}

TEST(Aruco, RejectsFramesAfterHalfASecond)
{
  EXPECT_EQ(observe(500001000), std::vector<std::string>{"stale"})
    << "the camera did not report expired frames";
}
}
