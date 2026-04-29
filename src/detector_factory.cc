#include "fiducial_detector/detector_factory.hpp"

#include <algorithm>
#include <cctype>
#include <string>

#include "fiducial_detector/apriltag3_detector.h"
#include "fiducial_detector/chessboard_detector.h"
#include "fiducial_detector/ethz_apriltag2_detector.h"

namespace fiducial_detector {

namespace {

std::string to_lower_ascii(std::string_view sv) {
  std::string out(sv);
  std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return out;
}

} // namespace

std::unique_ptr<Detector> make_detector(DetectorType type) {
  switch (type) {
  case DetectorType::CHESSBOARD:
    return std::make_unique<ChessboardDetector>();
  case DetectorType::ETHZASL_APRILTAG2:
    return std::make_unique<EthzApriltag2Detector>();
  case DetectorType::APRILTAG3:
    return std::make_unique<Apriltag3Detector>();
  }
  return nullptr;
}

std::optional<DetectorType> parse_detector_type(std::string_view name) {
  const std::string s = to_lower_ascii(name);
  if (s == "chessboard") {
    return DetectorType::CHESSBOARD;
  }
  if (s == "ethzasl_apriltag2" || s == "ethz_apriltag2" || s == "apriltag2") {
    return DetectorType::ETHZASL_APRILTAG2;
  }
  if (s == "apriltag3") {
    return DetectorType::APRILTAG3;
  }
  return std::nullopt;
}

} // namespace fiducial_detector
