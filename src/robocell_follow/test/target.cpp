#include <chrono>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <nav2_mppi_controller/critic_function.hpp>
#include <pluginlib/class_loader.hpp>

namespace
{
using namespace std::chrono_literals;
using Pose = geometry_msgs::msg::PoseStamped;
using Critic = mppi::critics::CriticFunction;

Pose capture(int64_t age, const std::string & frame = "odom", double x = 1.34, double y = -0.87)
{
  Pose target;
  target.header.stamp = rclcpp::Time(12370000000 - age);
  target.header.frame_id = frame;
  target.pose.position.x = x;
  target.pose.position.y = y;
  return target;
}

float score(const std::vector<Pose> & targets)
{
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true).use_clock_thread(false);
  options.arguments({
    "--ros-args", "-r", "/target/pose:=/test_target/pose", "-r", "/clock:=/test_target/clock"});
  options.append_parameter_override("use_sim_time", true);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_target", options);
  rclcpp::NodeOptions settings;
  settings.append_parameter_override("plugins", std::vector<std::string>{});
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>(settings);
  map->configure();
  pluginlib::ClassLoader<Critic> library("nav2_mppi_controller", "mppi::critics::CriticFunction");
  auto critic = library.createSharedInstance("mppi::critics::TargetCritic");
  mppi::ParametersHandler parameters(node);
  critic->on_configure(node, "FollowPath", "FollowPath.TargetCritic", map, &parameters);
  if (rcl_set_ros_time_override(node->get_clock()->get_clock_handle(), 12370000000) != RCL_RET_OK) {
    throw std::runtime_error("Could not set the simulated critic clock");
  }
  auto camera = rclcpp::create_publisher<Pose>(node, "/target/pose", rclcpp::QoS(1));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  mppi::models::State state;
  state.reset(1, 1);
  state.pose.header.frame_id = "odom";
  mppi::models::Trajectories trajectories;
  trajectories.reset(1, 1);
  xt::xtensor<float, 1> costs = {7.25f};
  float interval = 0.05f;
  mppi::CriticData data{state, trajectories, {}, geometry_msgs::msg::Pose{}, costs, interval};
  for (const auto & target : targets) {
    camera->publish(target);
    executor.spin_all(100ms);
  }
  critic->score(data);
  const float first = costs(0);
  costs(0) = 7.25f;
  critic->score(data);
  map->cleanup();
  if (costs(0) != first) {
    throw std::runtime_error("The critic did not preserve the score while paused");
  }
  return first;
}

TEST(TargetCritic, ScoresATargetTenMillisecondsAheadOfTheClock)
{
  EXPECT_GT(score({capture(-10000000)}), 7.25f)
    << "the critic did not score a capture at the allowed clock skew";
}

TEST(TargetCritic, IgnoresATargetBeyondTheAllowedClockSkew)
{
  EXPECT_EQ(score({capture(0), capture(-10001000)}), 7.25f)
    << "the critic did not ignore a capture too far ahead of the clock";
}

TEST(TargetCritic, ScoresATargetAtTheCurrentTime)
{
  EXPECT_GT(score({capture(0)}), 7.25f)
    << "the critic did not score a current capture";
}

TEST(TargetCritic, ScoresATargetAtHalfASecond)
{
  EXPECT_GT(score({capture(500000000)}), 7.25f)
    << "the critic did not score a capture at the deadline";
}

TEST(TargetCritic, IgnoresATargetAfterHalfASecond)
{
  EXPECT_EQ(score({capture(0), capture(500001000)}), 7.25f)
    << "the critic did not ignore an expired capture";
}

TEST(TargetCritic, LeavesCostsAloneWithoutATarget)
{
  EXPECT_EQ(score({}), 7.25f)
    << "the critic did not preserve costs before the first capture";
}

TEST(TargetCritic, IgnoresATargetInAnotherFrame)
{
  EXPECT_EQ(score({capture(0), capture(0, "map")}), 7.25f)
    << "the critic did not ignore a target outside the trajectory frame";
}

TEST(TargetCritic, IgnoresInfiniteX)
{
  const auto invalid = capture(0, "odom", -std::numeric_limits<double>::infinity());
  EXPECT_EQ(score({capture(0), invalid}), 7.25f)
    << "the critic did not ignore an infinite x coordinate";
}

TEST(TargetCritic, IgnoresUndefinedY)
{
  const auto invalid = capture(0, "odom", 1.34, std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(score({capture(0), invalid}), 7.25f)
    << "the critic did not ignore an undefined y coordinate";
}
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  const char * arguments[] = {"test_target", "--ros-args", "--log-level", "fatal"};
  rclcpp::init(4, arguments);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
