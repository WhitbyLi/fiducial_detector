#pragma once

#include "fiducial_detector/detector.hpp"

namespace fiducial_detector {

class ChessboardDetector : public Detector {
public:
  ChessboardDetector()
      : Detector(DetectorType::CHESSBOARD), is_init_(false), is_debug_(false) {}

  bool init(const std::map<std::string, std::any> &config_params) override;

  DetectorInfo detect(const cv::Mat &image) override;

private:
  bool is_init_;
  int width_;
  int height_;
  float square_size_;
  std::vector<cv::Point3f> world_corners_3d_;
  bool is_debug_;
};

} // namespace fiducial_detector