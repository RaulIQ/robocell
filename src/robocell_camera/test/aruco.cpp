#include <chrono>
#include <cstdint>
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
#include <sensor_msgs/msg/time_reference.hpp>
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
using Reference = sensor_msgs::msg::TimeReference;

/** Status transitions, camera poses and individual detection results. */
struct Trace final
{
  std::vector<std::string> events;
  std::vector<Reference> detections;
  size_t publishers;
};

Trace observe(int64_t age, bool marker = true, uint16_t range = 1347, bool profile = true)
{
  auto context = std::make_shared<rclcpp::Context>();
  const char * arguments[] = {"test_aruco", "--ros-args", "--log-level", "fatal"};
  context->init(4, arguments);
  rclcpp::NodeOptions options;
  options.context(context).use_intra_process_comms(true).use_clock_thread(false);
  auto node = std::make_shared<rclcpp::Node>("test_aruco", options);
  options.append_parameter_override("use_sim_time", true);
  if (profile) {
    options.append_parameter_override("profile", true);
  }
  class_loader::ClassLoader library(ARUCO_LIBRARY);
  auto factory = library.createInstance<Factory>(library.getAvailableClasses<Factory>().at(0));
  auto camera = factory->create_node_instance(options);
  auto time = node->create_publisher<Clock>("/clock", rclcpp::ClockQoS());
  auto rgb = node->create_publisher<Image>("/camera/image_raw", rclcpp::SensorDataQoS());
  auto depth = node->create_publisher<Image>(
    "/camera/depth_registered/image_raw", rclcpp::SensorDataQoS());
  auto info = node->create_publisher<Calibration>("/camera/camera_info", rclcpp::SensorDataQoS());
  Trace trace;
  auto status = node->create_subscription<Status>(
    "/target/status", 1, [&](Status::ConstSharedPtr message) {
      if (message->data != "waiting") {
        trace.events.push_back(message->data);
      }
    });
  auto poses = node->create_subscription<Pose>(
    "/profile/camera", 10, [&](Pose::ConstSharedPtr pose) {
      trace.events.push_back(std::to_string(rclcpp::Time(pose->header.stamp).nanoseconds()));
    });
  auto detections = node->create_subscription<Reference>(
    "/profile/detection", 10, [&](Reference::ConstSharedPtr result) {
      trace.detections.push_back(*result);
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
  calibration.header.stamp = rclcpp::Time(12373000000 - age);
  calibration.k = {180, 0, 80, 0, 175, 60, 0, 0, 1};
  cv::Mat image(120, 160, CV_8U, cv::Scalar(255));
  if (marker) {
    cv::aruco::drawMarker(
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), 0, 65,
      image(cv::Rect(45, 25, 65, 65)));
  }
  cv::cvtColor(image, image, cv::COLOR_GRAY2RGB);
  const cv::Mat ranges(image.size(), CV_16U, cv::Scalar(range));
  auto capture = calibration.header;
  capture.frame_id = "rgb";
  capture.stamp = rclcpp::Time(12370000000 - age);
  const auto pixels = cv_bridge::CvImage(capture, "rgb8", image).toImageMsg();
  for (int frame = 0; frame < 2; ++frame) {
    rgb->publish(*pixels);
    depth->publish(*cv_bridge::CvImage(calibration.header, "16UC1", ranges).toImageMsg());
    info->publish(calibration);
    executor.spin_all(200ms);
  }
  rgb->publish(*pixels);
  executor.spin_all(200ms);
  trace.publishers = detections->get_publisher_count();
  return trace;
}

TEST(Aruco, RejectsFramesBeyondTheAllowedClockSkew)
{
  EXPECT_EQ(observe(-10001000).events, std::vector<std::string>{"stale"})
    << "the camera did not report excessive clock skew";
}

TEST(Aruco, DetectsFramesTenMillisecondsAheadOfTheClock)
{
  EXPECT_EQ(observe(-10000000).events, std::vector<std::string>(2, "12380000000"))
    << "the camera did not accept the allowed clock skew";
}

TEST(Aruco, DetectsFramesAtTheCurrentTime)
{
  EXPECT_EQ(observe(0).events, std::vector<std::string>(2, "12370000000"))
    << "the camera did not accept current frames";
}

TEST(Aruco, DetectsFramesAtHalfASecond)
{
  EXPECT_EQ(observe(500000000).events, std::vector<std::string>(2, "11870000000"))
    << "the camera did not preserve frames at the deadline while paused";
}

TEST(Aruco, RejectsFramesAfterHalfASecond)
{
  EXPECT_EQ(observe(500001000).events, std::vector<std::string>{"stale"})
    << "the camera did not report expired frames";
}

std::vector<Reference> results(int64_t stamp, const std::string & source)
{
  Reference message;
  message.header.frame_id = "rgb";
  message.header.stamp = rclcpp::Time(stamp);
  message.time_ref = rclcpp::Time(12370000000);
  message.source = source;
  return {message, message};
}

TEST(Aruco, StampsEachDetectionBeforeWaitingForTransforms)
{
  EXPECT_EQ(observe(34000000).detections, results(12336000000, "detected"))
    << "the camera did not preserve RGB capture and detection times";
}

TEST(Aruco, ReportsConsecutiveBlankFramesEvenWithoutAStatusChange)
{
  EXPECT_EQ(observe(23000000, false).detections, results(12347000000, "lost"))
    << "the camera did not report both missed detections";
}

TEST(Aruco, ReportsEachExpiredFrame)
{
  EXPECT_EQ(observe(600000000).detections, results(11770000000, "stale"))
    << "the camera did not stamp each stale frame";
}

TEST(Aruco, ReportsEachMarkerWithoutDepth)
{
  EXPECT_EQ(observe(19000000, true, 0).detections, results(12351000000, "invalid_depth"))
    << "the camera did not report each rejected depth sample";
}

TEST(Aruco, OmitsDetectionPublisherByDefault)
{
  const auto trace = observe(9000000, false, 1347, false);
  EXPECT_TRUE(trace.events == std::vector<std::string>{"lost"} && trace.publishers == 0)
    << "the camera lost a status transition or exposed detection diagnostics by default";
}
}
