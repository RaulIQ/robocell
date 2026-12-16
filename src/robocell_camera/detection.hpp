#ifndef ROBOCELL_CAMERA_DETECTION_HPP_
#define ROBOCELL_CAMERA_DETECTION_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>

namespace robocell_camera
{

/** A metric point and the selected outline for an optional preview. */
struct Observation final
{
  const cv::Point3d position;
  const std::vector<cv::Point2f> outline;
  const int identifier;

  void draw(cv::Mat & preview) const
  {
    cv::aruco::drawDetectedMarkers(
      preview, std::vector<std::vector<cv::Point2f>>{outline}, std::vector<int>{identifier});
  }
};

/** Locates one configured marker using registered millimetre depth. */
struct Detection final
{
  const int identifier;
  const cv::Ptr<cv::aruco::Dictionary> dictionary =
    cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  const cv::Ptr<cv::aruco::DetectorParameters> parameters = [] {
      auto settings = cv::aruco::DetectorParameters::create();
      settings->minMarkerDistanceRate = 0.015;
      return settings;
    }();

  std::variant<Observation, std::string> operator()(
    const cv::Mat & image, const cv::Mat & depth, const std::array<double, 9> & matrix) const
  {
    std::vector<std::vector<cv::Point2f>> outlines;
    std::vector<int> identifiers;
    cv::aruco::detectMarkers(image, dictionary, outlines, identifiers, parameters);
    const auto match = std::find(identifiers.begin(), identifiers.end(), identifier);
    if (match == identifiers.end()) {
      return "lost";
    }
    const auto & outline = outlines[match - identifiers.begin()];
    const double distance = median(outline, depth);
    if (distance == 0) {
      return "invalid_depth";
    }
    const auto center = cv::mean(outline);
    return Observation{
      {(center[0] - matrix[2]) * distance / matrix[0],
        (center[1] - matrix[5]) * distance / matrix[4], distance},
      outline, identifier};
  }

private:
  double median(const std::vector<cv::Point2f> & outline, const cv::Mat & depth) const
  {
    std::vector<cv::Point> polygon(outline.begin(), outline.end());
    const auto bounds = cv::boundingRect(polygon) & cv::Rect({}, depth.size());
    if (bounds.empty()) {
      return 0;
    }
    cv::Mat mask = cv::Mat::zeros(bounds.size(), CV_8U);
    cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{polygon}, 1, cv::LINE_8, 0, -bounds.tl());
    cv::erode(mask, mask, cv::Mat(), {-1, -1}, 1, cv::BORDER_CONSTANT, 0);
    const auto region = depth(bounds);
    std::vector<uint16_t> samples;
    samples.reserve(bounds.area());
    for (int row = 0; row < region.rows; ++row) {
      const auto pixels = region.ptr<uint16_t>(row);
      const auto interior = mask.ptr<uint8_t>(row);
      for (int column = 0; column < region.cols; ++column) {
        if (interior[column] && pixels[column]) {
          samples.push_back(pixels[column]);
        }
      }
    }
    if (samples.empty()) {
      return 0;
    }
    const auto middle = samples.begin() + samples.size() / 2;
    std::nth_element(samples.begin(), middle, samples.end());
    if (samples.size() % 2) {
      return *middle / 1000.0;
    }
    return (*middle + *std::max_element(samples.begin(), middle)) / 2000.0;
  }
};

}

#endif
