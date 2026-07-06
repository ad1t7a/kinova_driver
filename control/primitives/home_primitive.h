#pragma once

#include "control/primitives/control.h"
#include "control/primitives/primitive.h"

namespace kalki {
class HomePrimitive : public Primitive {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(HomePrimitive);

  HomePrimitive() { type_ = PrimitiveType::kHome; };

  virtual ~HomePrimitive() = default;

  virtual void setup(const StateContext &states,
                     CommandContext *commands) override;
  virtual void execute(const StateContext &states,
                       CommandContext *commands) override;

  virtual void check_termination(const StateContext &states,
                                 CommandContext *commands) override;

protected:
  virtual void UpdateInputParameters() override;
  virtual void UpdateOutputParameters() override {}

  Eigen::VectorXd default_positions_{0};
};
} // namespace kalki