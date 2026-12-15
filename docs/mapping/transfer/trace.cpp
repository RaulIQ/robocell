#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <unordered_map>

namespace
{
using namespace std::chrono;
using Index = std::unordered_map<const void *, std::string>;

std::mutex guard;
Index topics;
std::unordered_map<const void *, const void *> subscriptions;
thread_local long acquisition;
thread_local long source;
thread_local long taken;

long now()
{
  return duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
}

long stamp(const void * message)
{
  int parts[2];
  std::memcpy(parts, message, sizeof(parts));
  return parts[0] * 1000000000L + parts[1];
}

std::string channel(const char * name)
{
  if (!std::strcmp(name, "/camera/image_raw")) {return "rgb";}
  if (!std::strcmp(name, "/camera/depth/image_raw")) {return "depth";}
  if (!std::strcmp(name, "/sim/camera/image_raw")) {return "rgb";}
  if (!std::strcmp(name, "/sim/camera/depth/image_raw")) {return "depth";}
  if (!std::strcmp(name, "/visual/odometry")) {return "odom";}
  if (!std::strcmp(name, "/target/pose")) {return "pose";}
  if (!std::strcmp(name, "/scan/depth")) {return "scan";}
  return {};
}

void record(const std::string & topic, long id, long time, long published, long received)
{
  static auto file = std::fopen(std::getenv("TRANSFER_TRACE"), "w");
  std::fprintf(file, "%s %ld %ld %ld %ld\n", topic.c_str(), id, time, published, received);
  std::fflush(file);
}

void associate(const void * key, const void * parent)
{
  std::lock_guard lock(guard);
  topics[key] = topics[parent];
}

void publish(const void * handle, const void * message, const char * mode)
{
  const auto time = now();
  std::lock_guard lock(guard);
  const auto found = topics.find(handle);
  if (found != topics.end() && !found->second.empty()) {
    record(found->second + mode, stamp(message), time, 0, 0);
  }
}
}

extern "C"
{
void ros_trace_rcl_publisher_init(
  const void * handle, const void *, const void *, const char * name, size_t)
{
  std::lock_guard lock(guard);
  topics[handle] = channel(name);
}

void ros_trace_rcl_subscription_init(
  const void * handle, const void *, const void * rmw, const char * name, size_t)
{
  std::lock_guard lock(guard);
  topics[handle] = topics[rmw] = channel(name);
}

void ros_trace_rclcpp_subscription_init(const void * handle, const void * object)
{
  associate(object, handle);
}

void ros_trace_rclcpp_subscription_callback_added(const void * object, const void * callback)
{
  std::lock_guard lock(guard);
  subscriptions[callback] = object;
}

void ros_trace_rcl_publish(const void * handle, const void * message)
{
  publish(handle, message, "_rcl");
}

void ros_trace_rclcpp_intra_publish(const void * handle, const void * message)
{
  publish(handle, message, "_intra");
}

void ros_trace_rmw_take(const void * handle, const void * message, long timestamp, bool success)
{
  if (!success) {return;}
  taken = now();
  std::lock_guard lock(guard);
  const auto found = topics.find(handle);
  if (found != topics.end() && !found->second.empty()) {
    acquisition = stamp(message);
    source = timestamp;
  }
}

void ros_trace_callback_start(const void * callback, bool intra)
{
  const auto time = now();
  std::lock_guard lock(guard);
  const auto entry = subscriptions.find(callback);
  if (entry == subscriptions.end()) {return;}
  const auto found = topics.find(entry->second);
  if (found != topics.end() && !found->second.empty()) {
    record(found->second + (intra ? "_local" : "_callback"), intra ? 0 : acquisition,
      time, intra ? 0 : source, intra ? 0 : taken);
  }
}
}
