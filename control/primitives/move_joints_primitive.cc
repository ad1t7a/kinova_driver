#include "control/primitives/move_joints_primitive.h"

namespace kalki {

void MoveJoints::setup(const StateContext &states, CommandContext *commands) {
  Primitive::setup(states, commands);
  auto *posture_objective =
      dynamic_cast<ObjectivePosture *>(GetControlTask("JointPosture"));
  if (posture_objective) {
    posture_objective->SetDesiredPositionsPerModelInstance(
        states.sensors_->positions_);
    start_position_ = posture_objective->ModelInstanceDataToFlatVector(
        states.sensors_->positions_);
  }
}

void MoveJoints::UpdateInputParameters() {
  goal_position_ =
      *GetParameterPointer<Eigen::VectorXd>(input_parameters_, "GoalPosition");
}

void MoveJoints::execute(const StateContext &states, CommandContext *commands) {
  auto *posture_objective =
      dynamic_cast<ObjectivePosture *>(GetControlTask("JointPosture"));
  if (posture_objective) {
    posture_objective->SetDesiredPositions(goal_position_);
  }
}

void MoveJoints::check_termination(const StateContext &states,
                                   CommandContext *commands) {
  Primitive::check_termination(states, commands);
  if ((goal_position_ - states.estimator_->actuated_positions())
          .cwiseAbs()
          .maxCoeff() < 1e-2) {
    terminate();
  }
}

} // namespace kalki