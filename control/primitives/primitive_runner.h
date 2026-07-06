#pragma once

#include "control/primitives/primitive.h"
#include "control/primitives/tape_model.h"
#include <map>

namespace kalki {
class PrimitiveRunner {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(PrimitiveRunner);

  PrimitiveRunner(std::unique_ptr<Controller> controller);
  virtual ~PrimitiveRunner() = default;

  void initialize(
      const std::map<std::string, PrimitiveConfigurationParameters> &params);
  void execute(const StateContext &states, CommandContext *commands);
  void AddToSequence(std::string primitive_name);
  void ClearPrimitives();

  PrimitiveType GetCurrentPrimitiveType() { return current_primitive_->type(); }
  Primitive *GetCurrentPrimitive() { return current_primitive_; }
  void TerminateCurrentPrimitive() {
    current_primitive_->terminate_primitive();
  }

  const std::vector<Primitive *> &GetPrimitiveSequence() {
    return primitive_sequence_;
  }
  const std::vector<std::unique_ptr<Primitive>> &GetPrimitiveList() const {
    return primitive_list_;
  }
  void ClearPrimitiveSequence();

  void PrintPrimitiveList();

  Controller *GetController() { return controller_.get(); }

  void LoadTapeDocuments(const std::vector<std::string> &yaml_paths);
  void EnqueueTapeByName(const std::string &tape_name);

protected:
  void initialize_primitives();

  std::unique_ptr<Primitive>
  CreatePrimitive(const PrimitiveConfigurationParameters &parameters);
  // TODO (Aditya.Bhat) Create plans

  void TransitToNextPrimitive(Primitive *next_primitive,
                              const StateContext &states);
  void ResolveOutputReferences(Primitive *primitive);

  Primitive *GetPrimitive(const std::string &primitive_name);

  Primitive *current_primitive_{nullptr};
  std::vector<Primitive *> primitive_sequence_;
  std::vector<std::unique_ptr<Primitive>> primitive_list_;

  std::map<std::string, PrimitiveConfigurationParameters>
      primitive_configuration_parameters_;
  std::unique_ptr<Controller> controller_;
  std::map<std::string, PrimitiveConfigurationParameters> library_by_name_;
  std::map<std::string, kalki::TapeSpecifications> tapes_;

  // Output chaining: keyed by both unique step name and logical tape item name.
  std::map<std::string, ParameterItem> completed_outputs_;
  // Maps unique instance name (e.g. "Press__tape_step2") -> logical name ("PressStep").
  std::map<std::string, std::string> step_logical_names_;
};
} // namespace kalki