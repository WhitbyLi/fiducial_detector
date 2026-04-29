#pragma once

#include <memory>
#include <optional>
#include <string_view>

#include "fiducial_detector/detector.hpp"

namespace fiducial_detector {

std::unique_ptr<Detector> make_detector(DetectorType type);

std::optional<DetectorType> parse_detector_type(std::string_view name);

} // namespace fiducial_detector
