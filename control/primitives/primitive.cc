#include "control/primitives/primitive.h"

namespace kalki {
void Primitive::initialize(const PrimitiveConfigurationParameters &params,
                           Controller *controller) {
  name_ = params.name_;
  type_ = params.type_;

  // initialize the node as well
  input_parameters_ = params.input_parameters_;
  output_parameters_ = params.output_parameters_;
  initialize_control(params.objective_parameters_,
                     ControllerTypeFromString(params.controller_name_),
                     controller);
  init_ = true;
}

void Primitive::setup(const StateContext &states, CommandContext *commands) {
  DRAKE_ASSERT(init_ == true);

  reset_time();
  reset_control();

  UpdateInputParameters();
  // ensure all input params are initialized before execute
  // setup triggered transition
  terminate_ = false;
}

void Primitive::check_termination(const StateContext &states,
                                  CommandContext *commands) {

  // update state parameters
  tick();
}

void Primitive::terminate() {
  UpdateOutputParameters();
  terminate_ = true;
}

} // namespace kalki