#pragma once

#include "control/controllers/controller.h"
#include "control/controllers/controller_types.h"
#include "control/controllers/multiobjective_controller.h"
#include "control/controllers/objective.h"
#include <map>

namespace kalki {

class Control {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(Control);

  Control();

  virtual ~Control() = default;

  const std::map<std::string, drake::math::RigidTransformd> &
  get_desired_poses() const {
    static const std::map<std::string, drake::math::RigidTransformd> kEmpty;
    return controller_ ? controller_->get_desired_poses() : kEmpty;
  }

  void reset_control();

  drake::math::RigidTransformd GetCurrentPose(const std::string &frame_name) {
    if (controller_) {
      return controller_->GetCurrentPose(frame_name);
    }
    throw std::runtime_error("Controller not initialized");
  }

  drake::Vector6d GetCurrentTwist(const std::string &frame_name) {
    if (controller_) {
      return controller_->GetCurrentTwist(frame_name);
    }
    throw std::runtime_error("Controller not initialized");
  }

protected:
  //! initialize control layer
  void initialize_control(
      const std::vector<ObjectiveParameters> &objective_parameters,
      const ControllerType &controller_type, Controller *controller);

  Objective *GetControlTask(std::string task_name);

  Controller *controller_{nullptr};
  ControllerType controller_type_{ControllerType::kUnknown};
  std::vector<std::unique_ptr<Objective>> active_objectives_;

  std::vector<ObjectiveParameters> objective_parameters_;
};

} // namespace kalki