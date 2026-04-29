#include "fiducial_detector/apriltag3_detector.h"
#include "opencv2/imgproc.hpp"

#include <apriltag3/tag36h11.h>

namespace fiducial_detector {

bool Apriltag3Detector::init(
    const std::map<std::string, std::any> &config_params) {
  is_init_ = false;
  try {
    get_param(config_params, "width", width_);
    get_param(config_params, "height", height_);
    get_param(config_params, "tag_size", tag_size_);
    get_param(config_params, "spacing", spacing_);
    is_debug_ = get_param(config_params, "debug_mode", false);
  } catch (const std::runtime_error &e) {
    std::cerr << "Error initializing Apriltag3Detector: " << e.what()
              << std::endl;
    return false;
  }

  std::cout << "Apriltag3Detector initialized with width: " << width_
            << ", height: " << height_ << ", tag_size: " << tag_size_
            << ", spacing: " << spacing_ << std::endl;
  std::cout << "Debug mode: " << is_debug_ << std::endl;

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

  tag_family_ = tag36h11_create();
  tag_detector_ = apriltag_detector_create();
  apriltag_detector_add_family(tag_detector_, tag_family_);
  tag_detector_->quad_decimate = 1.0;
  tag_detector_->quad_sigma = 0.0;
  tag_detector_->nthreads = 1;
  tag_detector_->refine_edges = 1;

  is_init_ = true;
  return true;
}

Apriltag3Detector::~Apriltag3Detector() {
  if (tag_detector_) {
    apriltag_detector_destroy(tag_detector_);
    tag_detector_ = nullptr;
  }
  if (tag_family_) {
    tag36h11_destroy(tag_family_);
    tag_family_ = nullptr;
  }
}

DetectorInfo Apriltag3Detector::detect(const cv::Mat &image) {
  DetectorInfo detector_info;
  detector_info.type = DetectorType::APRILTAG3;
  detector_info.tag_id = -1;

  if (!is_init_ || image.empty()) {
    std::cout << "Error: Apriltag3Detector not initialized or image empty"
              << std::endl;
    return detector_info;
  }

  cv::Mat gray;
  if (image.channels() == 1) {
    gray = image;
  } else if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else {
    std::cout << "Error: Unsupported image channels: " << image.channels()
              << std::endl;
    return detector_info;
  }

  image_u8_t im = {
      .width = gray.cols,
      .height = gray.rows,
      .stride = gray.cols,
      .buf = gray.data,
  };

  zarray_t *detections = apriltag_detector_detect(tag_detector_, &im);
  int num_tags = width_ * height_;
  for (int i = 0; i < zarray_size(detections); i++) {
    apriltag_detection_t *det;
    zarray_get(detections, i, &det);
    if (detector_info.tag_id == -1) {
      detector_info.tag_id = det->id / num_tags;
    } else if (detector_info.tag_id != det->id / num_tags) {
      continue;
    }

    uint16_t corner_id = (det->id % num_tags) * 4;
    detector_info.corners.emplace_back(corner_id,
                                       cv::Point2f(det->p[0][0], det->p[0][1]),
                                       world_corners_3d_[corner_id]);
    detector_info.corners.emplace_back(corner_id + 1,
                                       cv::Point2f(det->p[1][0], det->p[1][1]),
                                       world_corners_3d_[corner_id + 1]);
    detector_info.corners.emplace_back(corner_id + 2,
                                       cv::Point2f(det->p[2][0], det->p[2][1]),
                                       world_corners_3d_[corner_id + 2]);
    detector_info.corners.emplace_back(corner_id + 3,
                                       cv::Point2f(det->p[3][0], det->p[3][1]),
                                       world_corners_3d_[corner_id + 3]);
  }

  if (is_debug_) {
    if (image.channels() == 3) {
      detector_info.debug_image = image.clone();
    } else {
      cv::cvtColor(image, detector_info.debug_image, cv::COLOR_GRAY2BGR);
    }

    size_t num_corners = detector_info.corners.size();
    if (num_corners % 4 == 0) {
      for (size_t i = 0; i < num_corners; i += 4) {
        cv::line(detector_info.debug_image, detector_info.corners[i].corner_2d,
                 detector_info.corners[i + 1].corner_2d, cv::Scalar(0, 255, 0),
                 2);
        cv::line(
            detector_info.debug_image, detector_info.corners[i + 1].corner_2d,
            detector_info.corners[i + 2].corner_2d, cv::Scalar(0, 0, 255), 2);
        cv::line(
            detector_info.debug_image, detector_info.corners[i + 2].corner_2d,
            detector_info.corners[i + 3].corner_2d, cv::Scalar(255, 0, 0), 2);
        cv::line(
            detector_info.debug_image, detector_info.corners[i + 3].corner_2d,
            detector_info.corners[i].corner_2d, cv::Scalar(255, 255, 0), 2);

        std::string text = std::to_string(detector_info.corners[i].corner_id +
                                          detector_info.tag_id * num_tags);
        int fontface = cv::FONT_HERSHEY_SCRIPT_SIMPLEX;
        int baseline;
        cv::Size textSize = cv::getTextSize(text, fontface, 1, 2, &baseline);
        cv::Point2f center = (detector_info.corners[i].corner_2d +
                              detector_info.corners[i + 2].corner_2d) /
                             2;
        center.x -= float(textSize.width) / 2;
        center.y += float(textSize.height) / 2;
        cv::putText(detector_info.debug_image, text, center, fontface, 1,
                    cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
      }
    }
  }

  return detector_info;
}

} // namespace fiducial_detector