#include <gtest/gtest.h>
#include <opencv2/aruco.hpp>

#include "detection.hpp"

namespace robocell_camera
{

cv::Mat scene()
{
  cv::Mat image(240, 280, CV_8U, cv::Scalar(255));
  const auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  cv::aruco::drawMarker(dictionary, 3, 65, image(cv::Rect(20, 30, 65, 65)));
  cv::aruco::drawMarker(dictionary, 7, 65, image(cv::Rect(160, 80, 65, 65)));
  cv::cvtColor(image, image, cv::COLOR_GRAY2RGB);
  return image;
}

TEST(Detection, ProjectsOnlyTheConfiguredMarkerLikeThePythonCamera)
{
  cv::Mat depth(240, 280, CV_16U, cv::Scalar(1200));
  depth(cv::Rect(160, 80, 65, 65)).setTo(2300);
  const auto result = Detection{7}(scene(), depth, {180, 0, 140, 0, 175, 120, 0, 0, 1});
  EXPECT_EQ(std::get<Observation>(result).position, cv::Point3d(52 * 2.3 / 180, -8 * 2.3 / 175, 2.3))
    << "the camera did not reproduce the Python marker position";
}

TEST(Detection, ReadsTheDistantMarkerInsideTheCubeOutline)
{
  cv::Mat image(150, 190, CV_8UC3, cv::Scalar(172, 172, 165));
  image(cv::Rect(46, 36, 40, 40)).setTo(cv::Scalar(173, 60, 8));
  cv::Mat marker;
  cv::aruco::drawMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), 0, 32, marker);
  cv::cvtColor(marker, image(cv::Rect(50, 40, 32, 32)), cv::COLOR_GRAY2RGB);
  const auto result = Detection{0}(
    image, cv::Mat(image.size(), CV_16U, cv::Scalar(3474)), {1390, 0, 95, 0, 1390, 75, 0, 0, 1});
  EXPECT_TRUE(std::holds_alternative<Observation>(result))
    << "the camera did not distinguish the distant marker from the cube outline";
}

TEST(Detection, IgnoresBorderPixelsAndHolesWhenAveragingTheMiddleSamples)
{
  cv::Mat depth = cv::Mat::zeros(240, 280, CV_16U);
  depth.row(80).setTo(934);
  depth.at<uint16_t>(112, 192) = 1789;
  depth.at<uint16_t>(112, 193) = 1878;
  const auto result = Detection{7}(scene(), depth, {180, 0, 140, 0, 175, 120, 0, 0, 1});
  EXPECT_DOUBLE_EQ(std::get<Observation>(result).position.z, 1.8335)
    << "the camera did not use the median of the valid interior";
}

TEST(Detection, RejectsAnOccludedMarkerEvenWhenAnotherIsVisible)
{
  auto image = scene();
  image(cv::Rect(200, 80, 25, 65)).setTo(cv::Scalar::all(255));
  const auto result = Detection{7}(image, cv::Mat(240, 280, CV_16U, cv::Scalar(1234)), {});
  EXPECT_EQ(std::get<std::string>(result), "lost")
    << "the camera did not report the occluded marker as lost";
}

TEST(Detection, DistinguishesMissingDepthFromMarkerLoss)
{
  const auto result = Detection{7}(scene(), cv::Mat::zeros(240, 280, CV_16U), {});
  EXPECT_EQ(std::get<std::string>(result), "invalid_depth")
    << "the camera did not distinguish an empty depth image from a missing marker";
}

TEST(Detection, AnnotatesTheSelectedMarkerWithoutChangingTheSource)
{
  const auto image = scene();
  const auto result = Detection{7}(
    image, cv::Mat(240, 280, CV_16U, cv::Scalar(1743)), {180, 0, 140, 0, 175, 120, 0, 0, 1});
  auto preview = image.clone();
  std::get<Observation>(result).draw(preview);
  EXPECT_TRUE(cv::norm(image, preview) > 0 && cv::norm(image.colRange(0, 130), preview.colRange(0, 130)) == 0)
    << "the preview did not outline only the selected marker";
}

}
