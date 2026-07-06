// tape_model.h
#pragma once
#include <optional>
#include <string>
#include <vector>

#include "control/primitives/primitive_data.h"
#include "drake/common/yaml/yaml_io.h"

namespace kalki {

struct TapeItem {
  std::string primitive;
  PrimitiveType type;
  std::optional<IOParameters> override_cfg;

  template <typename Archive> void Serialize(Archive *a) {
    a->Visit(drake::MakeNameValue("Primitive", &primitive));

    std::string type_str;
    a->Visit(drake::MakeNameValue("Type", &type_str));
    type = PrimitiveTypeFromString(type_str);

    a->Visit(drake::MakeNameValue("Override", &override_cfg));
  }
};

struct TapeSpecifications {
  std::string name;
  std::vector<TapeItem> items;

  template <typename Archive> void Serialize(Archive *a) {
    a->Visit(drake::MakeNameValue("Name", &name));
    a->Visit(drake::MakeNameValue("Items", &items));
  }
};

struct TapeDocument {
  std::vector<TapeSpecifications> tapes;

  template <typename Archive> void Serialize(Archive *a) {
    a->Visit(drake::MakeNameValue("Tapes", &tapes));
  }
};

} // namespace kalki
