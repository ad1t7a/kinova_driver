#pragma once

#include "control/controllers/objective.h"

namespace kalki {

// Applies repulsive torques to keep joints within their URDF position limits.
// Kp: repulsion stiffness per joint (scales with penetration depth)
// Kd: damping applied when velocity pushes further into the limit
// Margin: activation margin per joint (radians before the limit where force begins)
class ObjectiveJointLimit : public Objective {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(ObjectiveJointLimit);

  ObjectiveJointLimit();

  virtual ~ObjectiveJointLimit() = default;

  virtual void
  initialize(const ObjectiveParameters &params,
             drake::multibody::MultibodyPlant<double> *plant) override;

  virtual void ComputeTaskspaceDynamics(
      drake::systems::Context<double> &plant_context) override;

  virtual void ComputeJointTorques(const EstimatorContext &estimator) override;

protected:
  unsigned int num_u_;

  Eigen::VectorXd q_lower_;
  Eigen::VectorXd q_upper_;
  Eigen::VectorXd margin_;
};

} // namespace kalki
