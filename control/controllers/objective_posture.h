#pragma once

#include "control/controllers/objective.h"

namespace kalki {

class ObjectivePosture : public Objective {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(ObjectivePosture);

  // Constructor
  ObjectivePosture();

  virtual ~ObjectivePosture() = default;

  virtual void
  initialize(const ObjectiveParameters &params,
             drake::multibody::MultibodyPlant<double> *plant) override;

  virtual void ComputeTaskspaceDynamics(
      drake::systems::Context<double> &plant_context) override;

  virtual void ComputeJointTorques(const EstimatorContext &estimator) override;

  void SetDesiredPositions(Eigen::VectorXd desired_positions) {
    desired_joint_positions_ = desired_positions;
  }

  const Eigen::VectorXd& GetDesiredPositions() const {
    return desired_joint_positions_;
  }

  void ClampMaxVelocity(bool clamp) { clamp_max_vel_ = clamp; }

  void SetDesiredPositionsPerModelInstance(
      const std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
          &desired_positions_map) {
    desired_joint_positions_ =
        ModelInstanceDataToFlatVector(desired_positions_map);
  }

  void SetDesiredVelocities(Eigen::VectorXd desired_velocities) {
    desired_joint_velocities_ = desired_velocities;
  }

  void SetDesiredVelocitiesPerModelInstance(
      const std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
          &desired_velocities_map) {
    desired_joint_velocities_ =
        ModelInstanceDataToFlatVector(desired_velocities_map);
  }

  Eigen::VectorXd ModelInstanceDataToFlatVector(
      const std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
          &mi_data) {
    Eigen::VectorXd flat_vector(num_u_);
    flat_vector.setZero();
    for (const auto &pair : mi_data) {
      plant_->SetActuationInArray(pair.first, pair.second, &flat_vector);
    }
    return flat_vector;
  }

protected:
  Eigen::VectorXd current_joint_positions_;
  Eigen::VectorXd desired_joint_positions_;

  Eigen::VectorXd current_joint_velocities_;
  Eigen::VectorXd desired_joint_velocities_;

  bool clamp_max_vel_{false};

  unsigned int num_u_;
};
} // namespace kalki