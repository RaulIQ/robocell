#include <chrono>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <message_filters/sync_policies/approximate_epsilon_time.hpp>
#include <message_filters/synchronizer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/time_reference.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "detection.hpp"
#include "sighting.hpp"

namespace robocell_camera
{
using namespace std::chrono_literals;
using Image = sensor_msgs::msg::Image;
using Calibration = sensor_msgs::msg::CameraInfo;
using Reference = sensor_msgs::msg::TimeReference;
using Pose = geometry_msgs::msg::PoseStamped;
using Marker = visualization_msgs::msg::Marker;
using Status = std_msgs::msg::String;
using Policy = message_filters::sync_policies::ApproximateEpsilonTime<Image, Image, Calibration>;

bool watched(const rclcpp::PublisherBase & topic)
{
  return topic.get_subscription_count() || topic.get_intra_process_subscription_count();
}

/** Publishes target poses and retains the last acquisition through brief gaps. */
class Target final
{
public:
  Target(rclcpp::Node & node, int identifier)
  : node_(node), identifier_(identifier), state_{"waiting", 0},
    topics_{
      node.create_publisher<Pose>("/target/pose", 1),
      node.create_publisher<Marker>("/target/marker", 1),
      node.create_publisher<Status>("/target/status", rclcpp::QoS(1).transient_local())}
  {
    announce();
  }

  void report(const std::string & status)
  {
    if (!state_.accepts(status, node_.now().nanoseconds())) {
      return;
    }
    state_.status = status;
    announce();
    RCLCPP_INFO(node_.get_logger(), "Target %d %s", identifier_, status.c_str());
    if (status != "detected" && watched(*topics_.marker)) {
      Marker marker;
      marker.ns = "camera_target";
      marker.action = Marker::DELETE;
      topics_.marker->publish(marker);
    }
  }

  void expire()
  {
    if (state_.stale(node_.now().nanoseconds())) {
      report("stale");
    }
  }

  void unavailable(const tf2::TransformException & error)
  {
    if (state_.status != "tf_unavailable") {
      RCLCPP_WARN(node_.get_logger(), "Target %d TF unavailable: %s", identifier_, error.what());
    }
    report("tf_unavailable");
  }

  void publish(const Pose & pose)
  {
    topics_.pose->publish(pose);
    state_.stamp = rclcpp::Time(pose.header.stamp).nanoseconds();
    if (watched(*topics_.marker)) {
      Marker marker;
      marker.header = pose.header;
      marker.ns = "camera_target";
      marker.type = Marker::SPHERE;
      marker.pose = pose.pose;
      marker.scale.x = marker.scale.y = marker.scale.z = 0.12;
      marker.color.g = marker.color.b = marker.color.a = 1.0;
      topics_.marker->publish(marker);
    }
    report("detected");
  }

private:
  void announce() const
  {
    Status message;
    message.data = state_.status;
    topics_.status->publish(message);
  }

  /** Navigation and diagnostic outputs for the same sighting. */
  struct Topics final
  {
    rclcpp::Publisher<Pose>::SharedPtr pose;
    rclcpp::Publisher<Marker>::SharedPtr marker;
    rclcpp::Publisher<Status>::SharedPtr status;
  };

  rclcpp::Node & node_;
  const int identifier_;
  Sighting state_;
  const Topics topics_;
};

/** Holds fresh camera observations until TF reaches their acquisition time. */
class Location final
{
public:
  explicit Location(rclcpp::Node & node)
  : frame_(node.declare_parameter("target_frame", "odom")),
    buffer_(node.get_clock()), listener_(buffer_, &node, false) {}

  void queue(const Pose & pose)
  {
    if (pending_.size() == 16) {
      pending_.pop_front();
    }
    pending_.push_back(pose);
  }

  void flush(Target & target, const rclcpp::Time & now)
  {
    while (!pending_.empty()) {
      const auto & pose = pending_.front();
      const rclcpp::Time stamp(pose.header.stamp);
      if (Acquisition{stamp.nanoseconds()}.recent(now.nanoseconds())) {
        try {
          target.publish(buffer_.transform(pose, frame_));
        } catch (const tf2::ExtrapolationException & error) {
          if (awaiting(pose.header.frame_id, stamp)) {
            return;
          }
          target.unavailable(error);
        } catch (const tf2::TransformException & error) {
          target.unavailable(error);
        }
      }
      pending_.pop_front();
    }
  }

private:
  bool awaiting(const std::string & source, const rclcpp::Time & stamp) const
  {
    try {
      return rclcpp::Time(buffer_.lookupTransform(frame_, source, tf2::TimePointZero).header.stamp)
             < stamp;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  const std::string frame_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  std::deque<Pose> pending_;
};

/** Relays RGB timing, detection results and camera poses only during profiling. */
struct Profile final
{
  const rclcpp::Publisher<Reference>::SharedPtr frames;
  const rclcpp::Publisher<Reference>::SharedPtr detections;
  const rclcpp::Publisher<Pose>::SharedPtr observations;

  void receive(const Image & image, const rclcpp::MessageInfo & info) const
  {
    Reference reference;
    reference.header = image.header;
    if (!info.get_rmw_message_info().from_intra_process) {
      reference.time_ref = rclcpp::Time(info.get_rmw_message_info().source_timestamp);
    }
    frames->publish(reference);
  }
};

/** Synchronizes the three sensor streams and preserves their acquisition metadata. */
class Frames final
{
public:
  Frames(rclcpp::Node & node, const std::optional<Profile> & profile)
  : sync(Policy(5, rclcpp::Duration(20ms - 1ns))),
    rgb_(node.create_subscription<Image>(
        "/camera/image_raw", rclcpp::SensorDataQoS(),
        [this, &profile](Image::ConstSharedPtr image, const rclcpp::MessageInfo & info) {
          if (profile && watched(*profile->frames)) {
            profile->receive(*image, info);
          }
          sync.add<0>(image);
        })),
    depth_(node.create_subscription<Image>(
        "/camera/depth_registered/image_raw", rclcpp::SensorDataQoS(),
        [this](Image::ConstSharedPtr image) {sync.add<1>(image);})),
    calibration_(node.create_subscription<Calibration>(
        "/camera/camera_info", rclcpp::SensorDataQoS(),
        [this](Calibration::ConstSharedPtr info) {sync.add<2>(info);})) {}

  message_filters::Synchronizer<Policy> sync;

private:
  const rclcpp::Subscription<Image>::SharedPtr rgb_;
  const rclcpp::Subscription<Image>::SharedPtr depth_;
  const rclcpp::Subscription<Calibration>::SharedPtr calibration_;
};

/** Camera configuration and diagnostic image output. */
struct Camera final
{
  rclcpp::Node node;
  const Detection detection;
  const rclcpp::Publisher<Image>::SharedPtr preview;
  const std::optional<Profile> profile;

  explicit Camera(const rclcpp::NodeOptions & options)
  : node("aruco", options), detection{identifier()},
    preview(node.create_publisher<Image>("/camera/aruco/image_raw", rclcpp::SensorDataQoS())),
    profile(diagnostics()) {}

private:
  int identifier()
  {
    const auto value = node.declare_parameter<int>("marker_id", 0);
    if (value < 0 || value >= 50) {
      throw std::invalid_argument("ArUco marker ID must be between 0 and 49");
    }
    return value;
  }

  std::optional<Profile> diagnostics()
  {
    if (!node.declare_parameter("profile", false)) {
      return std::nullopt;
    }
    return Profile{
      node.create_publisher<Reference>("/profile/rgb", 10),
      node.create_publisher<Reference>("/profile/detection", 10),
      node.create_publisher<Pose>("/profile/camera", 10)};
  }
};

/** Composable camera target observations for the navigation frame. */
class Aruco final
{
public:
  explicit Aruco(const rclcpp::NodeOptions & options)
  : camera_(options), target_(camera_.node, camera_.detection.identifier),
    location_(camera_.node),
    events_{
      {camera_.node, camera_.profile},
      camera_.node.create_timer(20ms, [this]() {location_.flush(target_, camera_.node.now());}),
      camera_.node.create_timer(100ms, [this]() {target_.expire();})}
  {
    events_.frames.sync.registerCallback(&Aruco::observe, this);
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface()
  {
    return camera_.node.get_node_base_interface();
  }

private:
  void record(const Image & image, const std::string & outcome)
  {
    if (camera_.profile) {
      Reference result;
      result.time_ref = camera_.node.now();
      result.header = image.header;
      result.source = outcome;
      camera_.profile->detections->publish(result);
    }
  }

  void reject(const Image & image, const std::string & reason)
  {
    record(image, reason);
    target_.report(reason);
    if (watched(*camera_.preview)) {
      camera_.preview->publish(image);
    }
  }

  void observe(
    const Image::ConstSharedPtr & image, const Image::ConstSharedPtr & depth,
    const Calibration::ConstSharedPtr & calibration)
  {
    const Acquisition capture{rclcpp::Time(image->header.stamp).nanoseconds()};
    if (!capture.recent(camera_.node.now().nanoseconds())) {
      reject(*image, "stale");
      return;
    }
    const auto rgb = cv_bridge::toCvShare(image, "rgb8");
    const auto result = camera_.detection(
      rgb->image, cv_bridge::toCvShare(depth, "16UC1")->image, calibration->k);
    if (const auto reason = std::get_if<std::string>(&result)) {
      reject(*image, *reason);
      return;
    }
    record(*image, "detected");
    const auto & observation = std::get<Observation>(result);
    Pose pose;
    pose.header.stamp = image->header.stamp;
    pose.header.frame_id = calibration->header.frame_id;
    pose.pose.position.x = observation.position.x;
    pose.pose.position.y = observation.position.y;
    pose.pose.position.z = observation.position.z;
    pose.pose.orientation.w = 1.0;
    location_.queue(pose);
    if (camera_.profile && watched(*camera_.profile->observations)) {
      camera_.profile->observations->publish(pose);
    }
    if (watched(*camera_.preview)) {
      auto preview = std::make_unique<Image>();
      rgb->toImageMsg(*preview);
      cv::Mat pixels(rgb->image.size(), rgb->image.type(), preview->data.data(), preview->step);
      observation.draw(pixels);
      camera_.preview->publish(std::move(preview));
    }
  }

  /** Subscriptions and timers that run in the same mutually exclusive callback group. */
  struct Events final
  {
    Frames frames;
    rclcpp::TimerBase::SharedPtr flush;
    rclcpp::TimerBase::SharedPtr expiry;
  };

  Camera camera_;
  Target target_;
  Location location_;
  Events events_;
};

}

RCLCPP_COMPONENTS_REGISTER_NODE(robocell_camera::Aruco)
