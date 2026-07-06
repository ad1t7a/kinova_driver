#pragma once

#include "control/context/estimator_context.h"
#include "control/controllers/objective_parameters.h"
#include "drake/multibody/plant/multibody_plant.h"

namespace kalki {

class Objective {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(Objective);

  // Constructor
  Objective() {}

  virtual ~Objective() = default;

  virtual void initialize(const ObjectiveParameters &params,
                          drake::multibody::MultibodyPlant<double> *plant);

  virtual void
  ComputeTaskspaceDynamics(drake::systems::Context<double> &plant_context) = 0;

  virtual void ComputeJointTorques(const EstimatorContext &estimator) = 0;

  unsigned int get_task_priority() const { return task_params_.task_priority_; }

  const std::string get_task_name() const { return task_params_.task_name_; }

  const ObjectiveType get_task_type() const { return task_params_.task_type_; }

  const ObjectiveParameters *get_task_data() const { return &task_params_; }

  Eigen::VectorXd torques_;

  Eigen::MatrixXd nullspace_parent_;
  Eigen::MatrixXd nullspace_;

  Eigen::MatrixXd stacked_jacobian_;
  Eigen::MatrixXd projected_jacobian_;
  Eigen::MatrixXd projected_jacobian_inv_;

  Eigen::VectorXd jacobian_bias_; // stacked J̇ v over the task rows

  // Desired task-space acceleration ẍ_des (PD + feedforward), excluding the J̇v
  // bias. Populated by each objective; consumed by the WBIC q̈_cmd assembly.
  Eigen::VectorXd task_acceleration_;

protected:
  virtual void
  updateTaskspaceDynamics(drake::systems::Context<double> &plant_context);

  ObjectiveType task_type_;
  ObjectiveParameters task_params_;

  drake::multibody::MultibodyPlant<double> *plant_;

  Eigen::MatrixXd taskspace_inertia_inverse_;
  Eigen::MatrixXd taskspace_inertia_;
};
} // namespace kalki