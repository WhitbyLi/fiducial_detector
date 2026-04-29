#include "fiducial_detector/chessboard_detector.h"

#include <iostream>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace fiducial_detector {

namespace {
bool find_board_corners(const cv::Mat &gray, const cv::Size &pattern_size,
                        std::vector<cv::Point2f> &corners) {
  corners.clear();
  if (gray.empty() || pattern_size.width < 2 || pattern_size.height < 2) {
    return false;
  }

  const int flags = cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_EXHAUSTIVE |
                    cv::CALIB_CB_ACCURACY;
  if (!cv::findChessboardCornersSB(gray, pattern_size, corners, flags)) {
    return false;
  }

  cv::cornerSubPix(
      gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
      cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30,
                       0.001));
  return true;
}

} // namespace

bool ChessboardDetector::init(
    const std::map<std::string, std::any> &config_params) {
  is_init_ = false;
  try {
    get_param(config_params, "width", width_);
    get_param(config_params, "height", height_);
    get_param(config_params, "square_size", square_size_);
    is_debug_ = get_param(config_params, "debug_mode", false);
  } catch (const std::runtime_error &e) {
    std::cerr << "Error initializing ChessboardDetector: " << e.what()
              << std::endl;
    return false;
  }

  std::cout << "ChessboardDetector initialized with width: " << width_
            << ", height: " << height_ << ", square_size: " << square_size_
            << std::endl;
  std::cout << "Debug mode: " << is_debug_ << std::endl;

  int num_corners = (width_ - 1) * (height_ - 1);
  if (num_corners < 4) {
    std::cout << "Error: num_corners < 4" << std::endl;
    return false;
  }
  world_corners_3d_.clear();
  world_corners_3d_.reserve(num_corners);
  for (int row = 1; row < height_; ++row) {
    for (int col = 1; col < width_; ++col) {
      world_corners_3d_.push_back(
          cv::Point3f(col * square_size_, row * square_size_, 0));
    }
  }
  is_init_ = true;
  return true;
}

DetectorInfo ChessboardDetector::detect(const cv::Mat &image) {
  DetectorInfo detector_info;
  detector_info.type = DetectorType::CHESSBOARD;
  detector_info.tag_id = -1;

  if (!is_init_ || image.empty() || width_ <= 3 || height_ <= 3) {
    std::cout << "Error: ChessboardDetector not initialized or image empty"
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

  const cv::Size pattern_size(width_ - 1, height_ - 1);
  std::vector<cv::Point2f> corners;
  const bool found = find_board_corners(gray, pattern_size, corners);

  if (found) {
    detector_info.tag_id = 0;
    detector_info.corners.clear();
    detector_info.corners.reserve(corners.size());
    for (size_t i = 0; i < corners.size(); ++i) {
      detector_info.corners.push_back(TagCorner{
          static_cast<uint16_t>(i), corners[i], world_corners_3d_[i]});
    }
  }

  if (is_debug_) {
    cv::Mat viz;
    if (image.channels() == 3) {
      viz = image.clone();
    } else {
      cv::cvtColor(gray, viz, cv::COLOR_GRAY2BGR);
    }
    cv::drawChessboardCorners(viz, pattern_size, corners, found);
    detector_info.debug_image = viz;
  }

  return detector_info;
}

} // namespace fiducial_detector
