#include <iostream>

#include <apriltag3/apriltag.h>

#include "ethzasl_apriltag2/TagDetector.h"
#include "fiducial_detector/detector.hpp"

namespace fiducial_detector {

class Apriltag3Detector : public Detector {
public:
  Apriltag3Detector()
      : Detector(DetectorType::APRILTAG3), is_init_(false), is_debug_(false) {}

  ~Apriltag3Detector();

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
  apriltag_family_t *tag_family_;
  apriltag_detector_t *tag_detector_;
};

} // namespace fiducial_detector