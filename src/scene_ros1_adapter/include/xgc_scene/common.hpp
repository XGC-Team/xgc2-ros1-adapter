#pragma once
// Shared vocabulary of the scene adapter's ROS-free authoring core.
#include <nlohmann/json.hpp>

#include <cstddef>
#include <stdexcept>

#include "xgc_scene/ordered_object.hpp"

namespace xgc_scene {

// The document model: the same shapes as the dicts of the Python scene runtime, kept as JSON values.
using Json = nlohmann::basic_json<OrderedObject>;

// Every validation and command failure of the authoring core; the text is the wire-visible error message.
class SceneError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Authored request and generator input budget.
constexpr std::size_t kMaxDocumentBytes = 8 * 1024 * 1024;
// Sealed working documents and compiled projections include explicit default poses and mesh data.
constexpr std::size_t kMaxSceneArtifactBytes = 64 * 1024 * 1024;

}  // namespace xgc_scene
