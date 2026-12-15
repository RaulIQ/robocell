#pragma once

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace robocell_follow
{
/** A read-only mapping of one camera ring in a private tmpfs directory. */
class Mapping final
{
public:
  Mapping(int descriptor, size_t size)
  : descriptor_(descriptor), size_(size),
    memory_(mmap(nullptr, size, PROT_READ, MAP_SHARED, descriptor, 0))
  {
    if (memory_ == MAP_FAILED) {
      const auto error = errno;
      close(descriptor_);
      throw std::system_error(error, std::generic_category(), "Cannot map the camera ring");
    }
  }

  Mapping(const Mapping &) = delete;
  Mapping & operator=(const Mapping &) = delete;

  ~Mapping()
  {
    munmap(memory_, size_);
    close(descriptor_);
  }

  template<typename Read>
  void read(Read consume) const
  {
    if (flock(descriptor_, LOCK_SH | LOCK_NB) != 0) {
      if (errno == EWOULDBLOCK) {return;}
      throw std::system_error(errno, std::generic_category(), "Cannot lock the camera ring");
    }
    try {
      consume(static_cast<const uint8_t *>(memory_));
    } catch (...) {
      flock(descriptor_, LOCK_UN);
      throw;
    }
    if (flock(descriptor_, LOCK_UN) != 0) {
      throw std::system_error(errno, std::generic_category(), "Cannot release the camera ring");
    }
  }

private:
  const int descriptor_;
  const size_t size_;
  void * const memory_;
};

/** Layout of the timing and size fields preceding a serialized ROS envelope. */
struct Record final
{
  uint64_t clock;
  uint32_t envelope;
  uint32_t pixels;
};

static_assert(sizeof(Record) == 16);

inline void attach(sensor_msgs::msg::Image & image, const uint8_t * data, size_t length)
{
  if (!length || size_t(image.step) * image.height != length || !image.data.empty()) {
    throw std::runtime_error("Invalid shared camera image layout");
  }
  image.data.assign(data, data + length);
}

inline void attach(sensor_msgs::msg::CameraInfo &, const uint8_t *, size_t length)
{
  if (length) {throw std::runtime_error("Camera calibration contained unexpected pixels");}
}

/** Read committed generations in order and release the lock before local publication. */
template<typename Message>
class Ring final
{
  static constexpr size_t slots = 3;
  static constexpr size_t metadata = 4096;

public:
  Ring(std::string path, size_t capacity)
  : path_(std::move(path)), capacity_(capacity), generation_(0) {}

  template<typename Send>
  void drain(Send send)
  {
    if (!mapping_) {open();}
    if (!mapping_) {return;}
    for (size_t count = 0; count < slots; ++count) {
      typename Message::UniquePtr message;
      Record record{};
      mapping_->read([&](const uint8_t * memory) {
          uint64_t latest;
          std::memcpy(&latest, memory, sizeof(latest));
          if (generation_ == latest) {return;}
          if (latest > generation_ + slots) {
            RCLCPP_WARN(
              rclcpp::get_logger("camera_relay"), "Skipped %zu overwritten frames in %s",
              size_t(latest - generation_ - slots), path_.c_str());
            generation_ = latest - slots;
          }
          const auto slot = memory + sizeof(latest) + generation_ % slots * stride();
          std::memcpy(&record, slot, sizeof(record));
          if (!record.envelope || record.envelope > metadata || record.pixels > capacity_) {
            throw std::runtime_error("Invalid shared camera record in " + path_);
          }
          rclcpp::SerializedMessage envelope(record.envelope);
          auto & raw = envelope.get_rcl_serialized_message();
          std::memcpy(raw.buffer, slot + sizeof(record), record.envelope);
          raw.buffer_length = record.envelope;
          message = std::make_unique<Message>();
          rclcpp::Serialization<Message>().deserialize_message(&envelope, message.get());
          attach(*message, slot + sizeof(record) + record.envelope, record.pixels);
          ++generation_;
        });
      if (!message) {return;}
      send(std::move(message), record.clock);
    }
  }

private:
  size_t stride() const
  {
    return sizeof(Record) + metadata + capacity_;
  }

  void open()
  {
    const auto fd = ::open(path_.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) {
      if (errno == ENOENT) {return;}
      throw std::system_error(errno, std::generic_category(), "Cannot open " + path_);
    }
    struct stat status{};
    if (fstat(fd, &status) != 0 || !S_ISREG(status.st_mode) || status.st_uid != geteuid()) {
      close(fd);
      throw std::runtime_error("Invalid camera ring file " + path_);
    }
    if (!status.st_size) {
      close(fd);
      return;
    }
    const size_t size = sizeof(uint64_t) + slots * stride();
    if (size_t(status.st_size) != size) {
      close(fd);
      throw std::runtime_error("Unexpected camera ring size in " + path_);
    }
    mapping_.emplace(fd, size);
  }

  const std::string path_;
  const size_t capacity_;
  uint64_t generation_;
  std::optional<Mapping> mapping_;
};
}
