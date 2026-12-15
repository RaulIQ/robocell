#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace trial
{
using Image = sensor_msgs::msg::Image;

long now()
{
  using namespace std::chrono;
  return duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
}

/** A read lease on the latest complete frame of one camera stream. */
class Slot final
{
public:
  Slot(const std::string & name, size_t capacity)
  : size_(capacity + sizeof(long)),
    descriptor_(open((std::string(std::getenv("TRANSFER_MEMORY")) + "/" + name).c_str(), O_RDONLY)),
    memory_(mmap(nullptr, size_, PROT_READ, MAP_SHARED, descriptor_, 0))
  {
    if (memory_ == MAP_FAILED) {
      throw std::runtime_error("Cannot map camera stream " + name);
    }
  }

  Slot(const Slot &) = delete;
  Slot & operator=(const Slot &) = delete;

  ~Slot()
  {
    munmap(memory_, size_);
    close(descriptor_);
  }

  bool copy(Image & image, long stamp) const
  {
    const auto length = size_t(image.step) * image.height;
    if (!length || length > size_ - sizeof(long)) {
      throw std::runtime_error("Camera payload does not fit the slot");
    }
    const auto bytes = static_cast<const unsigned char *>(memory_);
    if (flock(descriptor_, LOCK_SH) != 0) {
      throw std::runtime_error("Cannot lock camera slot");
    }
    long current;
    std::memcpy(&current, bytes, sizeof(current));
    if (current == stamp) {
      image.data.assign(bytes + sizeof(current), bytes + sizeof(current) + length);
    }
    if (flock(descriptor_, LOCK_UN) != 0) {
      throw std::runtime_error("Cannot release camera slot");
    }
    return current == stamp;
  }

private:
  const size_t size_;
  const int descriptor_;
  void * const memory_;
};

/** Reconstruct a normal owned ROS image before handing it to any subscriber. */
class Stream final
{
public:
  Stream(rclcpp::Node & node, std::string name, std::string topic, size_t capacity, rclcpp::QoS qos)
  : name_(name), slot_(name, capacity), output_(node.create_publisher<Image>(topic, qos)),
    input_(node.create_subscription<Image>(
        "/transfer" + topic, qos, [this](Image::UniquePtr image) {send(std::move(image));})) {}

private:
  void send(Image::UniquePtr image) const
  {
    const auto start = now();
    const auto stamp = rclcpp::Time(image->header.stamp).nanoseconds();
    if (!slot_.copy(*image, stamp)) {
      RCLCPP_WARN(rclcpp::get_logger("transfer"), "Skipped overwritten %s frame %ld", name_.c_str(), stamp);
      return;
    }
    const auto copied = now();
    output_->publish(std::move(image));
    const auto end = now();
    static auto file = std::fopen(
      (std::string(std::getenv("TRANSFER_OUTPUT")) + "/bridge.log").c_str(), "w");
    std::fprintf(file, "%s %ld %ld %ld %ld\n", name_.c_str(), stamp, start, copied, end);
    std::fflush(file);
  }

  const std::string name_;
  const Slot slot_;
  const rclcpp::Publisher<Image>::SharedPtr output_;
  const rclcpp::Subscription<Image>::SharedPtr input_;
};

/** A camera publisher for the standalone and composed benchmark variants. */
class Camera final
{
public:
  explicit Camera(const rclcpp::NodeOptions & options)
  : node_("transfer", options),
    rgb_(node_, "rgb", "/camera/image_raw", 1920 * 1080 * 3, rclcpp::SensorDataQoS()),
    depth_(node_, "depth", "/camera/depth/image_raw", 1280 * 720 * 2, rclcpp::QoS(5)) {}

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

RCLCPP_COMPONENTS_REGISTER_NODE(trial::Camera)
