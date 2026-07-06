#include "control/primitives/control.h"

namespace kalki {

Control::Control() { controller_ = nullptr; }

void Control::initialize_control(
    const std::vector<ObjectiveParameters> &objective_parameters,
    const ControllerType &controller_type, Controller *controller) {
  controller_ = controller;
  controller_type_ = controller_type;
  objective_parameters_ = objective_parameters;
  switch (controller_type_) {
  case ControllerType::kMultiObjectiveController: {
    auto *multiobjective_controller =
        dynamic_cast<MultiObjectiveController *>(controller_);
    active_objectives_.clear();
    active_objectives_.reserve(objective_parameters_.size());
    for (const auto &param : objective_parameters_) {
      auto objective = multiobjective_controller->CreateObjective(param);
      if (!objective) {
        drake::log()->error("CreateObjective() returned null for task '{}'",
                            param.task_name_);
        continue;
      }
      active_objectives_.push_back(std::move(objective));
    }
    return;
  }

  default: {
    drake::log()->error("Unknown controller type: {}",
                        ControllerTypeToString(controller_type_));
  }
  }
}

Objective *Control::GetControlTask(std::string objective_name) {
  for (const auto &objective : active_objectives_) {
    if (objective && objective->get_task_name() == objective_name) {
      return objective.get();
    }
  }
  return nullptr;
}

void Control::reset_control() {
  switch (controller_type_) {
  case ControllerType::kMultiObjectiveController: {
    auto *multiobjective_controller =
        dynamic_cast<MultiObjectiveController *>(controller_);
    multiobjective_controller->ClearAllTasks();
    for (auto &objective : active_objectives_) {
      multiobjective_controller->AddActiveObjective(objective.get());
    }
    return;
  }

  default: {
    drake::log()->error("Unknown controller type: {}",
                        ControllerTypeToString(controller_type_));
  }
  }
}

} // namespace kalki