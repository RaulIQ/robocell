#include <gtest/gtest.h>

#include "sighting.hpp"

namespace robocell_camera
{

TEST(Sighting, KeepsTheLastDetectionForHalfASecond)
{
  const Sighting target{"detected", 4020000000};
  EXPECT_FALSE(target.accepts("invalid_depth", 4520000000))
    << "the camera discarded a fresh detection at the deadline";
}

TEST(Sighting, ExpiresFromCaptureTimeAfterTheDeadline)
{
  const Sighting target{"detected", 4020000000};
  EXPECT_TRUE(target.accepts("stale", 4520000001))
    << "the camera did not expire an old pose";
}

TEST(Sighting, ReportsARepeatedLossOnlyOnce)
{
  const Sighting target{"lost", 1973000000};
  EXPECT_FALSE(target.accepts("lost", 3000000000))
    << "the camera repeated a loss without a transition";
}

TEST(Sighting, AcceptsANewObservationAfterLoss)
{
  const Sighting target{"lost", 1973000000};
  EXPECT_TRUE(target.accepts("detected", 3000000000))
    << "the camera did not reacquire the marker";
}

TEST(Sighting, AllowsOnlyTenMillisecondsOfFutureClockSkew)
{
  const Acquisition pending{4030000001};
  EXPECT_FALSE(pending.recent(4020000000))
    << "the camera accepted a frame too far ahead of its clock";
}

}
