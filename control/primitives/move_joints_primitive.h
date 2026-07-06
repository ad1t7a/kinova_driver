#pragma once

#include "control/primitives/control.h"
#include "control/primitives/primitive.h"

namespace kalki {
class MoveJoints : public Primitive {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(MoveJoints);

  MoveJoints() { type_ = PrimitiveType::kMoveJoints; };

  virtual ~MoveJoints() = default;

  virtual void setup(const StateContext &states,
                     CommandContext *commands) override;
  virtual void execute(const StateContext &states,
                       CommandContext *commands) override;

  virtual void check_termination(const StateContext &states,
                                 CommandContext *commands) override;

protected:
  virtual void UpdateInputParameters() override;
  virtual void UpdateOutputParameters() override {}

  Eigen::VectorXd start_position_;
  Eigen::VectorXd goal_position_;
};
} // namespace kalki