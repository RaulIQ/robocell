#include <cstdint>
#include <cstdlib>
#include <vector>

#include <gtest/gtest.h>

#include "ring.hpp"

namespace robocell_follow
{
using Picture = sensor_msgs::msg::Image;

/** A camera file with one pixel per frame and the production envelope layout. */
class Frames final
{
public:
  Frames()
  : descriptor_(mkstemp(path_))
  {
    if (descriptor_ < 0 || ftruncate(descriptor_, 8 + 3 * (16 + 4096 + 1))) {
      throw std::runtime_error("Cannot allocate the camera fixture");
    }
  }

  ~Frames()
  {
    close(descriptor_);
    unlink(path_);
  }

  Ring<Picture> ring() const
  {
    return Ring<Picture>(path_, 1);
  }

  void commit(uint64_t generation, uint8_t pixel, uint32_t step) const
  {
    Picture image;
    image.height = 1;
    image.step = step;
    rclcpp::SerializedMessage envelope;
    rclcpp::Serialization<Picture>().serialize_message(&image, &envelope);
    const auto & raw = envelope.get_rcl_serialized_message();
    const Record record{generation * 17, uint32_t(raw.buffer_length), 1};
    const auto offset = 8 + (generation - 1) % 3 * (16 + 4096 + 1);
    write(&record, 16, offset);
    write(raw.buffer, raw.buffer_length, offset + 16);
    write(&pixel, 1, offset + 16 + raw.buffer_length);
    write(&generation, 8, 0);
  }

private:
  void write(const void * data, size_t length, off_t offset) const
  {
    if (pwrite(descriptor_, data, length, offset) != ssize_t(length)) {
      throw std::runtime_error("Cannot commit the camera fixture");
    }
  }

  char path_[32] = "/tmp/camera.XXXXXX";
  const int descriptor_;
};

TEST(Ring, DeliversSurvivingFramesOnceInCaptureOrder)
{
  Frames frames;
  auto ring = frames.ring();
  frames.commit(1, 73, 1);
  frames.commit(2, 59, 1);
  frames.commit(3, 83, 1);
  frames.commit(4, 41, 1);
  std::vector<uint64_t> received;
  const auto collect = [&](Picture::UniquePtr image, uint64_t clock) {
      received.insert(received.end(), {clock, image->data.at(0)});
    };
  ring.drain(collect);
  ring.drain(collect);
  EXPECT_EQ(received, (std::vector<uint64_t>{34, 59, 51, 83, 68, 41}))
    << "the reader repeated, missed or reordered a surviving frame";
}

TEST(Ring, RejectsPixelsThatDontMatchTheStride)
{
  Frames frames;
  frames.commit(1, 157, 2);
  EXPECT_THROW(frames.ring().drain([](Picture::UniquePtr, uint64_t) {}), std::runtime_error)
    << "the reader published a truncated image";
}
}
