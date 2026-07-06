#include "control/primitives/home_primitive.h"

namespace kalki {
namespace {
bool IsClose(const Eigen::VectorXd &a, const Eigen::VectorXd &b, double tol) {
  if (a.size() != b.size()) {
    return false;
  }
  return (a - b).array().abs().maxCoeff() < tol;
}
} // namespace

void HomePrimitive::setup(const StateContext &states,
                          CommandContext *commands) {
  Primitive::setup(states, commands);
  auto *posture_objective =
      dynamic_cast<ObjectivePosture *>(GetControlTask("JointPosture"));
  if (posture_objective) {
    posture_objective->SetDesiredPositions(
        states.estimator_->actuated_positions());
    posture_objective->ClampMaxVelocity(true);
  }
}

void HomePrimitive::UpdateInputParameters() {
  default_positions_ = *GetParameterPointer<Eigen::VectorXd>(
      input_parameters_, "DefaultPositions");
}

void HomePrimitive::execute(const StateContext &states,
                            CommandContext *commands) {
                              
  auto *posture_objective =
      dynamic_cast<ObjectivePosture *>(GetControlTask("JointPosture"));
  if (posture_objective) {
    posture_objective->SetDesiredPositions(default_positions_);
  }
}

void HomePrimitive::check_termination(const StateContext &states,
                                      CommandContext *commands) {
  Primitive::check_termination(states, commands);
  auto *posture_objective =
      dynamic_cast<ObjectivePosture *>(GetControlTask("JointPosture"));
  if (posture_objective) {
    if (IsClose(states.estimator_->actuated_positions(), default_positions_,
                0.05)) {
      terminate();
    }
  }
}

} // namespace kalki