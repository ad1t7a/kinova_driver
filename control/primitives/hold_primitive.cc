#include "control/primitives/hold_primitive.h"

namespace kalki {

void HoldPrimitive::setup(const StateContext &states,
                          CommandContext *commands) {
  Primitive::setup(states, commands);
  auto *posture_objective =
      dynamic_cast<ObjectivePosture *>(GetControlTask("JointPosture"));
  if (posture_objective) {
    posture_objective->SetDesiredPositionsPerModelInstance(
        states.sensors_->positions_);
  }
  default_positions_ = states.sensors_->positions_;
}

void HoldPrimitive::execute(const StateContext &states,
                            CommandContext *commands) {
  auto *posture_objective =
      dynamic_cast<ObjectivePosture *>(GetControlTask("JointPosture"));
  if (posture_objective) {
    posture_objective->SetDesiredPositionsPerModelInstance(default_positions_);
  }
}

void HoldPrimitive::check_termination(const StateContext &states,
                                      CommandContext *commands) {
  Primitive::check_termination(states, commands);
  terminate_ = true;
}

} // namespace kalki