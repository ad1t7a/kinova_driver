#include "control/controllers/objective_posture.h"

namespace kalki {

// Constructor
ObjectivePosture::ObjectivePosture() { task_type_ = ObjectiveType::kPosture; }

void ObjectivePosture::initialize(
    const ObjectiveParameters &params,
    drake::multibody::MultibodyPlant<double> *plant) {
  Objective::initialize(params, plant);
  plant_ = plant;
  num_u_ = plant_->num_actuators();
  current_joint_positions_ = Eigen::VectorXd(num_u_);
  desired_joint_positions_ = Eigen::VectorXd(num_u_);

  current_joint_velocities_ = Eigen::VectorXd(num_u_);
  desired_joint_velocities_ = Eigen::VectorXd(num_u_);

  Eigen::MatrixXd selector = plant_->MakeActuationMatrix();
  stacked_jacobian_ = selector.transpose();

  DRAKE_ASSERT(params.kp_.size() == num_u_);
  DRAKE_ASSERT(params.kd_.size() == num_u_);
  DRAKE_ASSERT(params.ki_.size() == num_u_);
}

void ObjectivePosture::ComputeTaskspaceDynamics(
    drake::systems::Context<double> &plant_context) {
  updateTaskspaceDynamics(plant_context);
  // TODO(Aditya.Bhat) assert plant_context state is the same as the sensor
  // state.
}

void ObjectivePosture::ComputeJointTorques(const EstimatorContext &estimator) {
  // TODO(Aditya.Bhat): Update the current state with actual values
  current_joint_positions_ = estimator.actuated_positions();
  current_joint_velocities_ = estimator.actuated_velocities();
  const auto &position_error =
      desired_joint_positions_ - current_joint_positions_;

  const auto &velocity_error =
      desired_joint_velocities_ - current_joint_velocities_;
  Eigen::VectorXd computed_acceleration = Eigen::VectorXd::Zero(num_u_);
  if (clamp_max_vel_) {
    const auto &proportional_control =
        (task_params_.kp_.array() * position_error.array());
    for (unsigned int i = 0; i < num_u_; ++i) {
      if (fabs(task_params_.kd_[i]) > 1e-9 &&
          fabs(proportional_control[i]) > 1e-9) {
        double vel = proportional_control[i] / task_params_.kd_[i];
        double ratio = fmin(1.0, fabs(1.8 / vel));
        computed_acceleration[i] =
            -task_params_.kd_[i] * (current_joint_velocities_[i] - ratio * vel);
      }
    }

  } else {
    computed_acceleration =
        ((task_params_.kp_.array() * position_error.array()) +
         (task_params_.kd_.array() * velocity_error.array()))
            .matrix();
  }
  // Cache ẍ_des for the WBIC q̈_cmd assembly (posture is a configuration task,
  // so there is no J̇v bias term).
  task_acceleration_ = computed_acceleration;

  torques_ = plant_->MakeActuationMatrix().transpose() *
             projected_jacobian_.transpose() *
             (taskspace_inertia_ * computed_acceleration);
}

} // namespace kalki