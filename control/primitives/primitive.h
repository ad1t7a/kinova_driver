#pragma once

#include "control/primitives/control.h"
#include "control/primitives/primitive_data.h"
#include <string_view>

namespace kalki {
class Primitive : public Control {
public:
  DRAKE_DECLARE_COPY_AND_MOVE_AND_ASSIGN(Primitive);

  Primitive() = default;
  virtual ~Primitive() = default;

  virtual void initialize(const PrimitiveConfigurationParameters &params,
                          Controller *controller);
  virtual void setup(const StateContext &states, CommandContext *commands);
  virtual void execute(const StateContext &states,
                       CommandContext *commands) = 0;
  virtual void check_termination(const StateContext &states,
                                 CommandContext *commands);
  virtual void terminate();

  double get_primitive_time() { return primitive_time_; }
  void reset_time() { primitive_time_ = 0.0; }
  void tick() { primitive_time_ += kPrimitiveTimestep; }

  std::string name() { return name_; }
  PrimitiveType type() { return type_; }

  void terminate_primitive() { terminate(); }
  bool terminated() { return terminate_; }

  const std::vector<ParameterItem> &output_parameters() const {
    return output_parameters_;
  }
  std::vector<ParameterItem> &mutable_input_parameters() {
    return input_parameters_;
  }

protected:
  virtual void UpdateInputParameters() = 0;
  virtual void UpdateOutputParameters() = 0;

  template <typename T>
  const T *GetParameterPointer(const std::vector<ParameterItem> &inputs,
                               std::string_view key) {
    for (const auto &item : inputs) {
      if (auto it = item.find(std::string(key)); it != item.end()) {
        if (const auto *p = std::get_if<T>(&it->second.value))
          return p;
      }
    }
    return nullptr;
  }

  double primitive_time_{0.0};

  std::vector<ParameterItem> input_parameters_;
  std::vector<ParameterItem> output_parameters_;

  std::string name_{};
  PrimitiveType type_{PrimitiveType::kUnknown};
  bool init_{false};
  bool terminate_{false};
};
} // namespace kalki