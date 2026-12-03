#include <cmath>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"

namespace robocell_follow
{

/** Check whether the controller already reached the current path endpoint. */
class AtFollowPose final : public BT::ConditionNode
{
public:
  AtFollowPose(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config),
    transforms_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer")),
    base_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")
      ->get_parameter("robot_base_frame").as_string()) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<double>("distance"), BT::InputPort<double>("angle")};
  }

  BT::NodeStatus tick() override
  {
    const auto path = getInput<nav_msgs::msg::Path>("path");
    geometry_msgs::msg::PoseStamped robot;
    if (!path || path->poses.empty() ||
      !nav2_util::getCurrentPose(robot, *transforms_, path->header.frame_id, base_))
    {
      return BT::NodeStatus::FAILURE;
    }
    const auto & target = path->poses.back().pose;
    const auto & pose = robot.pose;
    const double distance = std::hypot(target.position.x - pose.position.x,
      target.position.y - pose.position.y);
    const double angle = tf2::getYaw(target.orientation) - tf2::getYaw(pose.orientation);
    if (distance <= getInput<double>("distance").value() &&
      std::abs(std::atan2(std::sin(angle), std::cos(angle))) <= getInput<double>("angle").value())
    {
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::FAILURE;
  }

private:
  const std::shared_ptr<tf2_ros::Buffer> transforms_;
  const std::string base_;
};

}

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<robocell_follow::AtFollowPose>("AtFollowPose");
}
