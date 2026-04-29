#include <iostream>

#include <ethzasl_apriltag2/TagDetector.h>

#include "fiducial_detector/detector.hpp"

namespace fiducial_detector {

class EthzApriltag2Detector : public Detector {
public:
  EthzApriltag2Detector()
      : Detector(DetectorType::ETHZASL_APRILTAG2), is_init_(false),
        is_debug_(false) {}

  ~EthzApriltag2Detector();

  bool init(const std::map<std::string, std::any> &config_params) override;

  DetectorInfo detect(const cv::Mat &image) override;

private:
  bool is_init_;
  int width_;
  int height_;
  float tag_size_;
  float spacing_;
  std::vector<cv::Point3f> world_corners_3d_;
  bool is_debug_;

  // 检测器
  std::unique_ptr<AprilTags::TagDetector> tag_detector_;
};

} // namespace fiducial_detector