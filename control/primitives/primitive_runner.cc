#include "control/primitives/primitive_runner.h"
#include "control/primitives/hold_primitive.h"
#include "control/primitives/home_primitive.h"
#include "control/primitives/move_joints_primitive.h"
#include "control/primitives/primitive.h"

namespace kalki {

PrimitiveRunner::PrimitiveRunner(std::unique_ptr<Controller> controller) {
  controller_ = std::move(controller);
}

void PrimitiveRunner::initialize(
    const std::map<std::string, PrimitiveConfigurationParameters> &params) {
  primitive_configuration_parameters_ = params;
  for (const auto &[primitive_name, parameters] :
       primitive_configuration_parameters_) {
    if (auto p = CreatePrimitive(parameters)) {
      primitive_list_.push_back(std::move(p));
    } else {
      drake::log()->error("CreatePrimitive() returned null for '{}'",
                          parameters.name_);
    }
  }
  library_by_name_ = params;
}

std::unique_ptr<Primitive> PrimitiveRunner::CreatePrimitive(
    const PrimitiveConfigurationParameters &parameters) {
  // Set up controller, set up primitive params, initialize.
  std::unique_ptr<Primitive> primitive;
  switch (parameters.type_) {
  case PrimitiveType::kHold: {
    primitive = std::make_unique<HoldPrimitive>();
    break;
  }
  case PrimitiveType::kHome: {
    primitive = std::make_unique<HomePrimitive>();
    break;
  }
  case PrimitiveType::kMoveJoints: {
    primitive = std::make_unique<MoveJoints>();
    break;
  }
  default: {
    drake::log()->error("Undefined primitive type: {}",
                        PrimitiveTypeToString(parameters.type_));
    return nullptr;
  }
  }
  primitive->initialize(parameters, controller_.get());
  return primitive;
}

void PrimitiveRunner::execute(const StateContext &states,
                              CommandContext *commands) {
  // Bootstrap to Hold on first tick.
  if (!current_primitive_) {
    Primitive *hold = GetPrimitive(std::string("Hold"));
    if (!hold) {
      // fallback: pick first available primitive
      if (!primitive_list_.empty())
        hold = primitive_list_.front().get();
    }
    if (hold) {
      hold->setup(states, commands);
      current_primitive_ = hold;
    } else {
      drake::log()->error("PrimitiveRunner has no primitives to run.");
      return;
    }
  }
  const bool is_hold =
      (current_primitive_->name() == std::string("Hold"));

  // Execute current primitive.
  current_primitive_->execute(states, commands);
  if(is_hold) {
    if (!primitive_sequence_.empty()) {
      Primitive *next = primitive_sequence_.front();
      primitive_sequence_.erase(primitive_sequence_.begin());
      TransitToNextPrimitive(next, states);
    }
    return;
  }
  current_primitive_->check_termination(states, commands);
  // Transition policy:
  //  - if current terminated and there’s a queued primitive, switch to it
  //  - else if terminated and queue empty, switch to Hold
  if (current_primitive_->terminated()) {
    // Harvest output parameters from the just-terminated primitive.
    ParameterItem merged_outputs;
    for (const auto &item : current_primitive_->output_parameters()) {
      for (const auto &[key, val] : item) {
        merged_outputs[key] = val;
      }
    }
    if (!merged_outputs.empty()) {
      const std::string &uname = current_primitive_->name();
      completed_outputs_[uname] = merged_outputs;
      auto logic_it = step_logical_names_.find(uname);
      if (logic_it != step_logical_names_.end()) {
        completed_outputs_[logic_it->second] = merged_outputs;
      }
      drake::log()->info("Collected {} output(s) from '{}'.",
                         merged_outputs.size(), uname);
    }

    Primitive *next = nullptr;
    if (!primitive_sequence_.empty()) {
      next = primitive_sequence_.front();
      primitive_sequence_.erase(primitive_sequence_.begin());
    } else {
      next = GetPrimitive(std::string("Hold"));
    }
    TransitToNextPrimitive(next, states);
  }
}

void PrimitiveRunner::AddToSequence(std::string primitive_name) {
  primitive_sequence_.push_back(GetPrimitive(primitive_name));
}

void PrimitiveRunner::ClearPrimitiveSequence() { primitive_sequence_.clear(); }

void PrimitiveRunner::PrintPrimitiveList() {
  for (const auto &[tape_name, tape] : tapes_) {
    drake::log()->info("Tape: {} ", tape_name);
  }
}

void PrimitiveRunner::TransitToNextPrimitive(Primitive *next_primitive,
                                             const StateContext &states) {
  if (!next_primitive) {
    drake::log()->error("TransitToNextPrimitive(): next is null");
    return;
  }

  if (current_primitive_) {
    drake::log()->info("{} terminated. Transitioning to {}.",
                       current_primitive_->name(), next_primitive->name());
  }

  // Resolve any ref-type input parameters before setup reads them.
  ResolveOutputReferences(next_primitive);

  // Re-enter next primitive cleanly.
  next_primitive->setup(states,
                        /*commands*/ nullptr); // commands set in execute()
  current_primitive_ = next_primitive;
}

Primitive *PrimitiveRunner::GetPrimitive(const std::string &primitive_name) {
  for (auto &primitive : primitive_list_) {
    if (primitive->name() == primitive_name) {
      return primitive.get();
    }
  }
  return nullptr;
}

void PrimitiveRunner::LoadTapeDocuments(
    const std::vector<std::string> &yaml_paths) {
  for (const auto &path : yaml_paths) {
    TapeDocument doc;
    try {
      doc = drake::yaml::LoadYamlFile<TapeDocument>(path);
    } catch (const std::exception &e) {
      drake::log()->error("Failed to parse {}: {}", path, e.what());
      continue;
    }

    for (auto &t : doc.tapes) {
      if (t.name.empty()) {
        drake::log()->warn("Encountered a tape with empty Name in {}", path);
        continue;
      }
      tapes_[t.name] = std::move(t);
      drake::log()->info("Loaded tape '{}' ({} items) from {}", t.name,
                         tapes_[t.name].items.size(), path);
    }
  }
}

void PrimitiveRunner::EnqueueTapeByName(const std::string &tape_name) {
  auto it = tapes_.find(tape_name);
  if (it == tapes_.end()) {
    drake::log()->error("No such tape '{}'", tape_name);
    return;
  }
  const TapeSpecifications &tape = it->second;
  if (tape.items.empty()) {
    drake::log()->warn("Tape '{}' is empty.", tape_name);
    return;
  }

  // Build unique instances for each item.
  std::map<std::string, PrimitiveConfigurationParameters> new_nodes;
  std::vector<std::string> to_enqueue;
  to_enqueue.reserve(tape.items.size());

  for (std::size_t i = 0; i < tape.items.size(); ++i) {
    const TapeItem &item = tape.items[i];

    // Look up a base primitive by Type
    auto base_it = std::find_if(
        library_by_name_.begin(), library_by_name_.end(),
        [&](const auto &kv) { return kv.second.type_ == item.type; });

    if (base_it == library_by_name_.end()) {
      drake::log()->error("Tape '{}': no primitive of Type '{}'", tape_name,
                          PrimitiveTypeToString(item.type));
      return;
    }

    PrimitiveConfigurationParameters cfg = base_it->second;

    // Apply per-item overrides (IOParameters version)
    if (item.override_cfg) {
      if (!item.override_cfg->input_parameters_.empty())
        cfg.input_parameters_ = item.override_cfg->input_parameters_;
      if (!item.override_cfg->output_parameters_.empty())
        cfg.output_parameters_ = item.override_cfg->output_parameters_;
      if (!item.override_cfg->transition_parameters_.empty())
        cfg.transition_parameters_ = item.override_cfg->transition_parameters_;
    }
    // Unique instance name for this step.
    const std::string unique =
        fmt::format("{}__{}_step{}", cfg.name_, tape.name, i);
    step_logical_names_[unique] = item.primitive;
    cfg.name_ = unique;

    new_nodes.emplace(unique, std::move(cfg));
    to_enqueue.push_back(unique);
  }

  // Merge: base library + new instances → reinitialize once.
  std::map<std::string, PrimitiveConfigurationParameters> merged =
      library_by_name_;
  merged.insert(new_nodes.begin(), new_nodes.end());
  initialize(merged); // rebuild internal registry from merged set
  library_by_name_ = std::move(merged); // keep it as the new base

  // Enqueue in order.
  for (const auto &name : to_enqueue) {
    AddToSequence(name);
  }

  drake::log()->info("Enqueued tape '{}' ({} items).", tape_name,
                     tape.items.size());
}

void PrimitiveRunner::ResolveOutputReferences(Primitive *primitive) {
  for (auto &item : primitive->mutable_input_parameters()) {
    for (auto &[param_name, typed_val] : item) {
      if (typed_val.type != "ref")
        continue;

      const std::string *ref_path =
          std::get_if<std::string>(&typed_val.value);
      if (!ref_path)
        continue;

      const auto dot = ref_path->find('.');
      if (dot == std::string::npos) {
        drake::log()->error(
            "Invalid ref '{}' in '{}': expected 'StepName.ParamName'",
            *ref_path, primitive->name());
        continue;
      }
      const std::string step  = ref_path->substr(0, dot);
      const std::string param = ref_path->substr(dot + 1);

      auto src_it = completed_outputs_.find(step);
      if (src_it == completed_outputs_.end()) {
        drake::log()->error("Ref '{}': no completed outputs for step '{}'",
                            *ref_path, step);
        continue;
      }
      auto val_it = src_it->second.find(param);
      if (val_it == src_it->second.end()) {
        drake::log()->error(
            "Ref '{}': param '{}' not found in outputs of step '{}'",
            *ref_path, param, step);
        continue;
      }

      typed_val = val_it->second;
      drake::log()->info(
          "Resolved ref '{}.{}' -> type='{}' for param '{}' in '{}'",
          step, param, typed_val.type, param_name, primitive->name());
    }
  }
}

} // namespace kalki
