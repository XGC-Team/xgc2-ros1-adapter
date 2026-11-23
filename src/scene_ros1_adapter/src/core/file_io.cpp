#include "xgc_scene/yaml_io.hpp"

#include "xgc_scene/document.hpp"

#include <array>
#include <cerrno>
#include <fstream>
#include <system_error>

namespace xgc_scene {

std::string readSceneFile(const std::filesystem::path& path, const char* size_error) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) throw std::system_error(errno, std::generic_category(), path.string());
  std::error_code ec;
  const auto size = std::filesystem::file_size(path, ec);
  if (!ec && size > kMaxSceneArtifactBytes) throw SceneError(size_error);
  std::string data;
  if (!ec) data.reserve(size);
  std::array<char, 65536> chunk;
  while (stream) {
    stream.read(chunk.data(), chunk.size());
    const auto count = static_cast<std::size_t>(stream.gcount());
    if (count > kMaxSceneArtifactBytes - data.size()) throw SceneError(size_error);
    data.append(chunk.data(), count);
  }
  if (stream.bad()) throw std::system_error(errno, std::generic_category(), path.string());
  return data;
}

std::pair<Json, std::string> load(const std::filesystem::path& path) {
  const auto bytes = readSceneFile(path, "Scene file exceeds the supported size");
  return {document(parseYaml(bytes)), digest(bytes)};
}
std::string fileDigest(const std::filesystem::path& path) { return digest(readSceneFile(path, "Scene file exceeds the supported size")); }

}  // namespace xgc_scene
