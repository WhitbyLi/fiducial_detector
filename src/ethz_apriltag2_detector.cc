#include "fiducial_detector/ethz_apriltag2_detector.h"
#include "ethzasl_apriltag2/TagFamily.h"

#include <ethzasl_apriltag2/Tag36h11.h>
#include <opencv2/core/core.hpp>

namespace fiducial_detector {

bool EthzApriltag2Detector::init(
    const std::map<std::string, std::any> &config_params) {
  is_init_ = false;
  try {
    get_param(config_params, "width", width_);
    get_param(config_params, "height", height_);
    get_param(config_params, "tag_size", tag_size_);
    get_param(config_params, "spacing", spacing_);
    get_param(config_params, "debug_mode", is_debug_);
  } catch (const std::runtime_error &e) {
    std::cerr << "Error initializing EthzApriltag2Detector: " << e.what()
              << std::endl;
    return false;
  }

  std::cout << "EthzApriltag2Detector initialized with width: " << width_
            << ", height: " << height_ << ", tag_size: " << tag_size_
            << ", spacing: " << spacing_ << std::endl;
  std::cout << "Debug mode: " << is_debug_ << std::endl;

  tag_detector_ =
      std::make_unique<AprilTags::TagDetector>(AprilTags::tagCodes36h11);
  if (!tag_detector_) {
    std::cerr << "Error: failed to create tag detector" << std::endl;
    return false;
  }

  for (int row = 0; row < height_; ++row) {
    for (int col = 0; col < width_; ++col) {
      float left_bottom_x = col * (spacing_ + tag_size_) + spacing_;
      float left_bottom_y = row * (spacing_ + tag_size_) + spacing_;

      world_corners_3d_.push_back(
          cv::Point3f(left_bottom_x, left_bottom_y + tag_size_, 0.0f));
      world_corners_3d_.push_back(cv::Point3f(left_bottom_x + tag_size_,
                                              left_bottom_y + tag_size_, 0.0f));
      world_corners_3d_.push_back(
          cv::Point3f(left_bottom_x + tag_size_, left_bottom_y, 0.0f));
      world_corners_3d_.push_back(
          cv::Point3f(left_bottom_x, left_bottom_y, 0.0f));
    }
  }

  is_init_ = true;
  return true;
}

DetectorInfo EthzApriltag2Detector::detect(const cv::Mat &image) {
  DetectorInfo detector_info;
  detector_info.type = DetectorType::ETHZASL_APRILTAG2;
  detector_info.tag_id = -1;

  if (!is_init_ || image.empty()) {
    std::cout << "Error: EthzApriltag2Detector not initialized or image empty"
              << std::endl;
    return detector_info;
  }

  std::vector<AprilTags::TagDetection> detections =
      tag_detector_->extractTags(image);

  if (detections.empty()) {
    return detector_info;
  }
  int first_det_id = detections[0].id;
  int num_tags = width_ * height_;
  detector_info.tag_id = first_det_id / num_tags;

  for (const auto &detection : detections) {
    if (detection.id / num_tags == detector_info.tag_id) {
      uint16_t corner_id = (detection.id % num_tags) * 4;
      detector_info.corners.emplace_back(
          corner_id, cv::Point2f(detection.p[0].first, detection.p[0].second),
          world_corners_3d_[corner_id]);
      detector_info.corners.emplace_back(
          corner_id + 1,
          cv::Point2f(detection.p[1].first, detection.p[1].second),
          world_corners_3d_[corner_id + 1]);
      detector_info.corners.emplace_back(
          corner_id + 2,
          cv::Point2f(detection.p[2].first, detection.p[2].second),
          world_corners_3d_[corner_id + 2]);
      detector_info.corners.emplace_back(
          corner_id + 3,
          cv::Point2f(detection.p[3].first, detection.p[3].second),
          world_corners_3d_[corner_id + 3]);
    }
  }

  if (is_debug_) {
    if (image.channels() == 3) {
      detector_info.debug_image = image.clone();
    } else {
      cv::cvtColor(image, detector_info.debug_image, cv::COLOR_GRAY2BGR);
    }
    for (const auto &detection : detections) {
      if (detection.id / num_tags == detector_info.tag_id) {
        detection.draw(detector_info.debug_image);
      }
    }
  }

  return detector_info;
}

} // namespace fiducial_detector