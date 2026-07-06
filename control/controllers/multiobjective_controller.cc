#include "control/controllers/multiobjective_controller.h"

#include "drake/common/text_logging.h"

#include <limits>

namespace kalki {

void MultiObjectiveController::initialize(
    drake::multibody::MultibodyPlant<double> *plant,
    drake::geometry::SceneGraph<double> *scene_graph) {
  Controller::initialize(plant, scene_graph);
}

std::unique_ptr<Objective> MultiObjectiveController::CreateObjective(
    const ObjectiveParameters &task_params) {
  std::unique_ptr<Objective> task;
  switch (task_params.task_type_) {
  case ObjectiveType::kPosture:
    task = std::make_unique<ObjectivePosture>();
    break;
  case ObjectiveType::kJointLimit:
    task = std::make_unique<ObjectiveJointLimit>();
    break;
  default:
    drake::log()->error("Unknown task type.");
    return nullptr;
  }
  task->initialize(task_params, plant_);
  return task;
}

Objective *MultiObjectiveController::GetActiveTask(std::string task_name) {
  for (const auto &task : active_objectives_) {
    if (task && task->get_task_name() == task_name) {
      return task;
    }
  }
  return nullptr;
}

void MultiObjectiveController::AddActiveObjective(Objective *task) {
  DRAKE_DEMAND(task != nullptr);

  auto it = std::find_if(active_objectives_.begin(), active_objectives_.end(),
                         [&](Objective *active_task) {
                           return active_task && active_task->get_task_name() ==
                                                     task->get_task_name();
                         });

  DRAKE_ASSERT(it == active_objectives_.end());

  bool inserted = false;
  for (size_t i = 0; i < active_objectives_.size(); ++i) {
    if (active_objectives_[i]->get_task_priority() >= task->get_task_priority()) {
      active_objectives_.insert(active_objectives_.begin() + i, std::move(task));
      inserted = true;
      break;
    }
  }
  if (!inserted)
    active_objectives_.push_back(std::move(task));
}

void MultiObjectiveController::run_controller(
    const RobotSensorContext &sensors,
    const EstimatorContext &estimator_context, ActuatorContext *actuators) {
  // Update context here
  ComputeDynamics(sensors, estimator_context);
  ComputeJointTorques(estimator_context, actuators);
  Controller::ComputeForwardDynamics(
      estimator_context, actuators->command_torques_,
      actuators->command_velocities_, actuators->command_positions_, actuators->commanded_positions_, actuators->commanded_velocities_);

  // Override gripper command positions with desired positions directly.
  // Forward dynamics doesn't propagate gripper positions well due to
  // mimic joint constraints. Grippers are position-controlled on hardware.
  for (auto* objective : active_objectives_) {
    auto* posture = dynamic_cast<ObjectivePosture*>(objective);
    if (posture) {
      for (drake::multibody::ModelInstanceIndex mi(0);
           mi < plant_->num_model_instances(); ++mi) {
        auto model_name = plant_->GetModelInstanceName(mi);
        if (model_name == "gripper" || model_name == "gripper_left" ||
            model_name == "gripper_right") {
          if (actuators->command_positions_.count(mi) > 0) {
            // Extract gripper's desired position from posture objective
            Eigen::VectorXd desired = posture->GetDesiredPositions();
            actuators->command_positions_[mi] =
                plant_->GetActuationFromArray(mi, desired);
          }
        }
      }
      break;  // Only need one posture objective
    }
  }

  update_state();
  for (auto &[name, modes] : actuators->command_control_modes_) {
    std::fill(modes.begin(), modes.end(), mode_);
  }
}

void MultiObjectiveController::ComputeDynamics(
    const RobotSensorContext &sensors,
    const EstimatorContext &estimator_context) {
  drake::systems::Context<double> &root = simulator_->get_mutable_context();
  drake::systems::Context<double> &plant_context =
      plant_->GetMyMutableContextFromRoot(&root);
  plant_->SetPositions(&plant_context, estimator_context.positions());
  plant_->SetVelocities(&plant_context, estimator_context.velocities());

  // compute task dynamics
  if (active_objectives_.size() < 1) {
    drake::log()->error("No active tasks found");
    return;
  }
  unsigned int currentPriority = active_objectives_[0]->get_task_priority();
  Eigen::MatrixXd nullspace_task = Eigen::MatrixXd::Identity(num_v_, num_v_);
  Eigen::MatrixXd nullspace_parent = Eigen::MatrixXd::Identity(num_v_, num_v_);
  for (unsigned int i = 0; i < active_objectives_.size(); i++) {
    auto *task = active_objectives_[i];

    // update parent null space and current task priority
    if (task->get_task_priority() > currentPriority) {
      nullspace_parent = nullspace_parent * nullspace_task;
      nullspace_task = Eigen::MatrixXd::Identity(num_v_, num_v_);
      currentPriority = task->get_task_priority();
    }

    task->nullspace_parent_ = nullspace_parent;
    task->ComputeTaskspaceDynamics(plant_context);
    nullspace_task = nullspace_task * task->nullspace_;
  }
}

void MultiObjectiveController::ComputeJointTorques(
    const EstimatorContext &estimator_context, ActuatorContext *actuators) {
  drake::systems::Context<double> &root = simulator_->get_mutable_context();
  drake::systems::Context<double> &plant_context =
      plant_->GetMyMutableContextFromRoot(&root);

  Eigen::VectorXd commanded_torques = Eigen::VectorXd::Zero(num_u_);
  for (unsigned int i = 0; i < active_objectives_.size(); i++) {
    // compute the joint torque
    active_objectives_[i]->ComputeJointTorques(estimator_context);
    commanded_torques += active_objectives_[i]->torques_;
  }

  // TODO(Aditya.Bhat) : Do safety checks here
  Eigen::MatrixXd B = plant_->MakeActuationMatrix();
  Eigen::VectorXd gravity_torque =
      B.transpose() * plant_->CalcGravityGeneralizedForces(plant_context);

  Eigen::VectorXd bias_torque(plant_->num_velocities());
  plant_->CalcBiasTerm(plant_context, &bias_torque);
  Eigen::VectorXd actuated_bias_torque = B.transpose() * bias_torque;
  // TODO (Aditya.Bhat) : Add this bias torque correctly.

  for (const auto &[mi, _] : actuators->command_torques_) {
    actuators->command_torques_[mi] =
        plant_->GetActuationFromArray(mi, commanded_torques);
    actuators->command_gravity_torques_[mi] = plant_->GetActuationFromArray(
        mi, gravity_torque + actuated_bias_torque);
  }
}

} // namespace kalki
