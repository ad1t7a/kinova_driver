#pragma once

#include "drake/common/drake_copyable.h"
#include "drake/common/eigen_types.h"
#include "drake/common/text_logging.h"
#include "drake/common/yaml/yaml_io.h"

#include <optional>
#include <string>

namespace kalki {

enum class ObjectiveType {
  kUnknown,
  kPosture,
  kPose,
  kCOM,
  kPoweredCaster,
  kAvoidance,
  kHybridMotionForce,
  kJointLimit,
  kCartesianFloat,
  kContact,
};

inline ObjectiveType ObjectiveTypeFromString(const std::string &s) {
  if (s == "POSTURE") {
    return ObjectiveType::kPosture;
  }
  if (s == "POSE") {
    return ObjectiveType::kPose;
  }
  if (s == "POWEREDCASTER") {
    return ObjectiveType::kPoweredCaster;
  }
  if (s == "COM") {
    return ObjectiveType::kCOM;
  }
  if (s == "AVOIDANCE") {
    return ObjectiveType::kAvoidance;
  }
  if (s == "HYBRIDMOTIONFORCE") {
    return ObjectiveType::kHybridMotionForce;
  }
  if (s == "JOINTLIMIT") {
    return ObjectiveType::kJointLimit;
  }
  if (s == "CARTESIANFLOAT") {
    return ObjectiveType::kCartesianFloat;
  }
  if (s == "CONTACT") {
    return ObjectiveType::kContact;
  }
  return ObjectiveType::kUnknown;
}

inline std::string ObjectiveTypeToString(ObjectiveType task_type) {
  switch (task_type) {
  case ObjectiveType::kPosture: {
    return "POSTURE";
  }
  case ObjectiveType::kPose: {
    return "POSE";
  }
  case ObjectiveType::kPoweredCaster: {
    return "POWEREDCASTER";
  }
  case ObjectiveType::kCOM: {
    return "COM";
  }
  case ObjectiveType::kAvoidance: {
    return "AVOIDANCE";
  }
  case ObjectiveType::kHybridMotionForce: {
    return "HYBRIDMOTIONFORCE";
  }
  case ObjectiveType::kJointLimit: {
    return "JOINTLIMIT";
  }
  case ObjectiveType::kCartesianFloat: {
    return "CARTESIANFLOAT";
  }
  case ObjectiveType::kContact: {
    return "CONTACT";
  }
  default: {
    return "UNKNOWN";
  }
  }
}

struct ObjectiveParameters {
  std::string task_name_{""};
  ObjectiveType task_type_{ObjectiveType::kUnknown};

  unsigned int task_priority_{0};

  Eigen::VectorXd kp_;
  Eigen::VectorXd ki_;
  Eigen::VectorXd kd_;
  std::optional<Eigen::VectorXd> margin_;

  template <typename Archive> void Serialize(Archive *a) {
    a->Visit(drake::MakeNameValue("Name", &task_name_));

    std::string s;
    a->Visit(drake::MakeNameValue("ObjectiveType", &s));
    task_type_ = ObjectiveTypeFromString(s);

    a->Visit(drake::MakeNameValue("Priority", &task_priority_));
    a->Visit(drake::MakeNameValue("Kp", &kp_));
    a->Visit(drake::MakeNameValue("Ki", &ki_));
    a->Visit(drake::MakeNameValue("Kd", &kd_));
    a->Visit(drake::MakeNameValue("Margin", &margin_));
  }
};
} // namespace kalki