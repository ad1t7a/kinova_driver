#pragma once

#include "control/context/estimator_context.h"
#include "control/context/io_context.h"
#include "control/controllers/objective_parameters.h"
#include "drake/geometry/scene_graph.h"
#include <drake/common/yaml/yaml_io.h>

namespace kalki {
constexpr double kPrimitiveTimestep = 0.001;

struct StateContext {
  const RobotSensorContext *sensors_{nullptr};
  const EstimatorContext *estimator_{nullptr};
  const UserInputContext *user_inputs_{nullptr};
  drake::geometry::SceneGraph<double> *scene_graph_{nullptr};
  // add map, vision data, maybe?
};

struct CommandContext {
  ActuatorContext *actuators_{nullptr};
};

enum class PrimitiveType {
  kUnknown,
  kHold,
  kHome,
  kMoveJoints,
  kMoveCartesian,
  kMoveCartesianOnline,
  kMoveCartesianWithLift,
  kMovePoweredCasterBase,
  kGrasp,
  kMoveCartesianMcapReplay,
  kDetectGraspPose,
  kCartesianFloat,
  kWholeBodyControl,
};

inline PrimitiveType PrimitiveTypeFromString(const std::string &s) {
  if (s == "kHold") {
    return PrimitiveType::kHold;
  }
  if (s == "kHome") {
    return PrimitiveType::kHome;
  }
  if (s == "kMoveJoints") {
    return PrimitiveType::kMoveJoints;
  }
  if (s == "kMoveCartesian") {
    return PrimitiveType::kMoveCartesian;
  }
  if (s == "kMoveCartesianOnline") {
    return PrimitiveType::kMoveCartesianOnline;
  }
  if (s == "kMoveCartesianWithLift") {
    return PrimitiveType::kMoveCartesianWithLift;
  }
  if (s == "kMovePoweredCasterBase") {
    return PrimitiveType::kMovePoweredCasterBase;
  }
  if (s == "kGrasp") {
    return PrimitiveType::kGrasp;
  }
  if (s == "kMoveCartesianMcapReplay") {
    return PrimitiveType::kMoveCartesianMcapReplay;
  }
  if (s == "kDetectGraspPose") {
    return PrimitiveType::kDetectGraspPose;
  }
  if (s == "kCartesianFloat") {
    return PrimitiveType::kCartesianFloat;
  }
  if(s ==  "kWholeBodyControl") {
    return PrimitiveType::kWholeBodyControl;
  }
  return PrimitiveType::kUnknown;
}

inline std::string PrimitiveTypeToString(const PrimitiveType &t) {
  switch (t) {
  case PrimitiveType::kHold:
    return "kHold";
  case PrimitiveType::kHome:
    return "kHome";
  case PrimitiveType::kMoveJoints:
    return "kMoveJoints";
  case PrimitiveType::kMoveCartesian:
    return "kMoveCartesian";
  case PrimitiveType::kMoveCartesianOnline:
    return "kMoveCartesianOnline";
  case PrimitiveType::kMoveCartesianWithLift:
    return "kMoveCartesianWithLift";
  case PrimitiveType::kMovePoweredCasterBase:
    return "kMovePoweredCasterBase";
  case PrimitiveType::kGrasp:
    return "kGrasp";
  case PrimitiveType::kMoveCartesianMcapReplay:
    return "kMoveCartesianMcapReplay";
  case PrimitiveType::kDetectGraspPose:
    return "kDetectGraspPose";
  case PrimitiveType::kCartesianFloat:
    return "kCartesianFloat";
  case PrimitiveType::kWholeBodyControl:
    return "kWholeBodyControl";
  default:
    return "kUnknown";
  }
}

struct ControllerAdapter {
  std::string name_;
  std::vector<ObjectiveParameters> task_params_;

  template <typename Archive> void Serialize(Archive *a) {
    a->Visit(drake::MakeNameValue("Name", &name_));
    a->Visit(drake::MakeNameValue("Tasks", &task_params_));
  }
};

struct TypedValue {
  std::string type;
  using Value =
      std::variant<Eigen::VectorXd, double, bool, std::string,
                   drake::math::RigidTransformd,
                   std::map<std::string, drake::math::RigidTransformd>,
                   std::vector<std::string>, std::monostate>;
  Value value{std::monostate{}};

  template <typename Archive> void Serialize(Archive *a) {
    a->Visit(drake::MakeNameValue("type", &type));
    std::string t = type;
    std::transform(t.begin(), t.end(), t.begin(), ::tolower);

    auto VectorToRigidTransform =
        [](const std::vector<double> &v) -> drake::math::RigidTransformd {
      if (v.size() != 7) {
        throw std::runtime_error(
            "RigidTransformd expects 7 values [x y z qw qx qy qz]");
      }
      const Eigen::Vector3d p(v[0], v[1], v[2]);
      Eigen::Quaterniond q(v[3], v[4], v[5], v[6]);
      if (q.norm() < 1e-12) {
        throw std::runtime_error("Invalid quaternion (near-zero norm)");
      }
      q.normalize();
      return drake::math::RigidTransformd(q, p);
    };

    if (t == "vectorxd") {
      std::optional<std::vector<double>> tmp;
      a->Visit(drake::MakeNameValue("value", &tmp));
      if (tmp) {
        Eigen::VectorXd v(tmp->size());
        for (int i = 0; i < static_cast<int>(tmp->size()); ++i) {
          v[i] = (*tmp)[i];
        }
        value = std::move(v);
      } else {
        value = std::monostate{};
      }
    } else if (type == "double") {
      std::optional<double> d;
      a->Visit(drake::MakeNameValue("value", &d));
      value = d ? Value(*d) : Value(std::monostate{});
    } else if (type == "bool") {
      std::optional<bool> b;
      a->Visit(drake::MakeNameValue("value", &b));
      value = b ? Value(*b) : Value(std::monostate{});
    } else if (type == "string") {
      std::optional<std::string> b;
      a->Visit(drake::MakeNameValue("value", &b));
      value = b ? Value(*b) : Value(std::monostate{});
    } else if (t == "rigidtransform") {
      std::optional<std::vector<double>> tmp;
      a->Visit(drake::MakeNameValue("value", &tmp));
      value =
          tmp ? Value(VectorToRigidTransform(*tmp)) : Value(std::monostate{});
    } else if (t == "map<string:rigidtransform>") {
      std::optional<std::map<std::string, std::vector<double>>> tmp;
      a->Visit(drake::MakeNameValue("value", &tmp));
      if (tmp) {
        std::map<std::string, drake::math::RigidTransformd> out;
        for (const auto &[key, vec] : *tmp) {
          out.emplace(key, VectorToRigidTransform(vec));
        }
        value = std::move(out);
      } else {
        value = std::monostate{};
      }
    } else if (t == "vector<string>") {
      std::optional<std::vector<std::string>> tmp;
      a->Visit(drake::MakeNameValue("value", &tmp));
      value = tmp ? Value(*tmp) : Value(std::monostate{});
    } else if (t == "ref") {
      std::optional<std::string> ref_path;
      a->Visit(drake::MakeNameValue("value", &ref_path));
      value = ref_path ? Value(*ref_path) : Value(std::monostate{});
    } else {
      value = std::monostate{};
    }
  }
};

using ParameterItem = std::map<std::string, TypedValue>;
struct IOParameters {
  std::vector<ParameterItem> input_parameters_;
  std::vector<ParameterItem> output_parameters_;
  std::vector<ParameterItem> transition_parameters_;

  template <typename Archive> void Serialize(Archive *a) {
    a->Visit(drake::MakeNameValue("InputParameters", &input_parameters_));
    a->Visit(drake::MakeNameValue("OutputParameters", &output_parameters_));
    a->Visit(
        drake::MakeNameValue("TransitionParameters", &transition_parameters_));
  }
};

struct PrimitiveConfigurationParameters {
  std::string name_;
  PrimitiveType type_;

  std::string controller_name_;
  std::vector<ObjectiveParameters> objective_parameters_;

  std::vector<ParameterItem> input_parameters_;
  std::vector<ParameterItem> output_parameters_;
  std::vector<ParameterItem> transition_parameters_;

  template <typename Archive> void Serialize(Archive *a) {
    a->Visit(drake::MakeNameValue("Name", &name_));

    std::string s;
    a->Visit(drake::MakeNameValue("Type", &s));
    type_ = PrimitiveTypeFromString(s);

    ControllerAdapter controller;
    a->Visit(drake::MakeNameValue("Controller", &controller));
    controller_name_ = std::move(controller.name_);
    objective_parameters_ = std::move(controller.task_params_);

    IOParameters io_parameters_;
    a->Visit(drake::MakeNameValue("Parameters", &io_parameters_));
    input_parameters_ = io_parameters_.input_parameters_;
    output_parameters_ = io_parameters_.output_parameters_;
    transition_parameters_ = io_parameters_.transition_parameters_;
  }
};

} // namespace kalki