#pragma once

#include "control/primitives/control.h"
#include "control/primitives/primitive.h"

namespace kalki {
class HoldPrimitive : public Primitive {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(HoldPrimitive);

  HoldPrimitive() { type_ = PrimitiveType::kHold; };

  virtual ~HoldPrimitive() = default;

  virtual void setup(const StateContext &states,
                     CommandContext *commands) override;
  virtual void execute(const StateContext &states,
                       CommandContext *commands) override;
  virtual void check_termination(const StateContext &states,
                                 CommandContext *commands) override;

protected:
  virtual void UpdateInputParameters() override {}
  virtual void UpdateOutputParameters() override {}

  std::map<drake::multibody::ModelInstanceIndex, Eigen::VectorXd>
      default_positions_;
};
} // namespace kalki