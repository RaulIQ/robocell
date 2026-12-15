#ifndef ROBOCELL_CAMERA_SIGHTING_HPP_
#define ROBOCELL_CAMERA_SIGHTING_HPP_

#include <cstdint>
#include <string>

namespace robocell_camera
{

/** Capture time relative to the simulated clock. */
struct Acquisition final
{
  const int64_t stamp;

  bool expired(int64_t now) const
  {
    return now - stamp > 500000000;
  }

  bool recent(int64_t now) const
  {
    return now - stamp >= -10000000 && !expired(now);
  }
};

/** Target availability follows acquisition time through brief detection gaps. */
struct Sighting final
{
  std::string status;
  int64_t stamp;

  bool stale(int64_t now) const
  {
    return (status == "detected" || status == "tf_unavailable") && Acquisition{stamp}.expired(now);
  }

  bool accepts(const std::string & next, int64_t now) const
  {
    return status != next && (status != "detected" || stale(now));
  }
};

}

#endif
