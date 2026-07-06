#pragma once

#include <string>

namespace kalki {

enum class ControllerType {
  kUnknown,
  kMultiObjectiveController,
};

inline ControllerType ControllerTypeFromString(const std::string &s) {
  if (s == "MultiObjectiveController") {
    return ControllerType::kMultiObjectiveController;
  }
  return ControllerType::kUnknown;
}

inline std::string ControllerTypeToString(ControllerType type) {
  switch (type) {
  case ControllerType::kMultiObjectiveController: {
    return "MultiObjectiveController";
  }
  default: {
    return "Unknown";
  }
  }
}

} // namespace kalki