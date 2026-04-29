#pragma once

#include <any>
#include <map>
#include <string>

#include <opencv2/core/core.hpp>

namespace fiducial_detector {

enum class DetectorType {
  CHESSBOARD = 0,
  ETHZASL_APRILTAG2 = 1,
  APRILTAG3 = 2
};

struct TagCorner {
  TagCorner(uint16_t corner_id, const cv::Point2f &corner_2d,
            const cv::Point3f &corner_3d)
      : corner_id(corner_id), corner_2d(corner_2d), corner_3d(corner_3d) {}

  uint16_t corner_id;
  cv::Point2f corner_2d;
  cv::Point3f corner_3d;
};

struct DetectorInfo {
  DetectorType type;
  int tag_id;
  std::vector<TagCorner> corners;
  cv::Mat debug_image;
};

class Detector {
public:
  Detector(DetectorType type) : type_(type) {}

  virtual ~Detector() = default;

  virtual bool init(const std::map<std::string, std::any> &config_params) = 0;

  virtual DetectorInfo detect(const cv::Mat &image) = 0;

protected:
  template <typename T>
  T get_param(const std::map<std::string, std::any> &config_params,
              const std::string &name, const T &default_value) const {
    auto it = config_params.find(name);
    if (it == config_params.end()) {
      return default_value;
    }
    try {
      return std::any_cast<T>(it->second);
    } catch (const std::bad_any_cast &) {
      return default_value;
    }
  }

  template <typename T>
  void get_param(const std::map<std::string, std::any> &config_params,
                 const std::string &name, T &value) const {
    auto it = config_params.find(name);
    if (it == config_params.end()) {
      throw std::runtime_error("Parameter " + name +
                               " not found in config params");
    }
    try {
      value = std::any_cast<T>(it->second);
    } catch (const std::bad_any_cast &) {
      throw std::runtime_error("Parameter " + name + " is not of type " +
                               typeid(T).name());
    }
  }

private:
  DetectorType type_;
};

} // namespace fiducial_detector