#include "control/controllers/objective_joint_limit.h"

namespace kalki {

ObjectiveJointLimit::ObjectiveJointLimit() {
  task_type_ = ObjectiveType::kJointLimit;
}

void ObjectiveJointLimit::initialize(
    const ObjectiveParameters &params,
    drake::multibody::MultibodyPlant<double> *plant) {
  Objective::initialize(params, plant);
  num_u_ = plant_->num_actuators();

  q_lower_ = Eigen::VectorXd(num_u_);
  q_upper_ = Eigen::VectorXd(num_u_);
  DRAKE_ASSERT(params.kp_.size() == num_u_);
  DRAKE_ASSERT(params.kd_.size() == num_u_);
  DRAKE_ASSERT(params.margin_.has_value());
  DRAKE_ASSERT(params.margin_->size() == num_u_);
  margin_ = *params.margin_;

  for (drake::multibody::JointActuatorIndex i(0);
       i < static_cast<int>(num_u_); ++i) {
    const auto &actuator = plant_->get_joint_actuator(i);
    const auto &joint = actuator.joint();
    q_lower_[i] = joint.position_lower_limits()[0];
    q_upper_[i] = joint.position_upper_limits()[0];
  }

  stacked_jacobian_ = Eigen::MatrixXd::Zero(num_u_, plant_->num_velocities());
}

void ObjectiveJointLimit::ComputeTaskspaceDynamics(
    drake::systems::Context<double> &plant_context) {
  const Eigen::MatrixXd B = plant_->MakeActuationMatrix();
  const Eigen::VectorXd q = B.transpose() * plant_->GetPositions(plant_context);

  stacked_jacobian_ = Eigen::MatrixXd::Zero(num_u_, plant_->num_velocities());
  for (unsigned int i = 0; i < num_u_; ++i) {
    if (q[i] > q_upper_[i] - margin_[i] || q[i] < q_lower_[i] + margin_[i]) {
      stacked_jacobian_.row(i) = B.transpose().row(i);
    }
  }

  updateTaskspaceDynamics(plant_context);
}

void ObjectiveJointLimit::ComputeJointTorques(const EstimatorContext &estimator) {
  const Eigen::VectorXd &q = estimator.actuated_positions();
  const Eigen::VectorXd &v = estimator.actuated_velocities();

  Eigen::VectorXd computed_acceleration = Eigen::VectorXd::Zero(num_u_);
  for (unsigned int i = 0; i < num_u_; ++i) {
    const double upper_margin = q_upper_[i] - margin_[i];
    const double lower_margin = q_lower_[i] + margin_[i];

    if (q[i] > upper_margin) {
      // Penetrating upper limit: push back, damp outward velocity
      const double penetration = q[i] - upper_margin;
      const double outward_vel = std::max(0.0, v[i]);
      computed_acceleration[i] =
          -task_params_.kp_[i] * penetration - task_params_.kd_[i] * outward_vel;
    } else if (q[i] < lower_margin) {
      // Penetrating lower limit: push back, damp outward velocity
      const double penetration = lower_margin - q[i];
      const double outward_vel = std::min(0.0, v[i]);
      computed_acceleration[i] =
          task_params_.kp_[i] * penetration - task_params_.kd_[i] * outward_vel;
    }
  }

  torques_ = plant_->MakeActuationMatrix().transpose() *
             projected_jacobian_.transpose() *
             (taskspace_inertia_ * computed_acceleration);
}

} // namespace kalki
