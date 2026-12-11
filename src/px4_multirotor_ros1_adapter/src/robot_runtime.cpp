#include "xgc_px4_multirotor_ros1_adapter/robot_runtime.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <ros/names.h>

#include "xgc/semantic/aerial/v1/diagnostic.pb.h"
#include "xgc/semantic/aerial/v1/flight.pb.h"
#include "xgc/semantic/aerial/v1/setpoint.pb.h"
#include "xgc/semantic/common/v1/telemetry.pb.h"
#include "xgc_px4_multirotor_ros1_adapter/generated_contract.hpp"

namespace xgc_px4_multirotor_ros1_adapter {
namespace {

std::string cleanTopicPart(const std::string &value) {
  std::size_t begin = 0;
  std::size_t end = value.size();
  while (begin < end && value[begin] == '/') {
    ++begin;
  }
  while (end > begin && value[end - 1] == '/') {
    --end;
  }
  return value.substr(begin, end - begin);
}

struct PersistedAirborneLatch {
  double pos_jump_m = 0.0;
  double att_jump_rad = 0.0;
};

std::string buildAirborneFreezeLatchKey(const std::string &robot_id,
                                        const std::string &robot_namespace,
                                        const std::string &profile_id) {
  const std::string clean_ns = cleanTopicPart(robot_namespace);
  return std::to_string(robot_id.size()) + ":" + robot_id + "|" +
         std::to_string(clean_ns.size()) + ":" + clean_ns + "|" +
         std::to_string(profile_id.size()) + ":" + profile_id;
}

std::string sha256Hex(const std::string &input) {
  static constexpr std::array<std::uint32_t, 64> kRoundConstants = {
      0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu,
      0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u, 0xd807aa98u, 0x12835b01u,
      0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u,
      0xc19bf174u, 0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
      0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau, 0x983e5152u,
      0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u,
      0x06ca6351u, 0x14292967u, 0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu,
      0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
      0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u,
      0xd6990624u, 0xf40e3585u, 0x106aa070u, 0x19a4c116u, 0x1e376c08u,
      0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu,
      0x682e6ff3u, 0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
      0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};
  std::array<std::uint32_t, 8> state = {
      0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
      0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
  auto rotr = [](std::uint32_t value, unsigned bits) -> std::uint32_t {
    return (value >> bits) | (value << (32u - bits));
  };
  std::vector<std::uint8_t> data(input.begin(), input.end());
  const std::uint64_t bit_len = static_cast<std::uint64_t>(data.size()) * 8u;
  data.push_back(0x80u);
  while ((data.size() % 64u) != 56u) {
    data.push_back(0x00u);
  }
  for (int shift = 56; shift >= 0; shift -= 8) {
    data.push_back(static_cast<std::uint8_t>((bit_len >> shift) & 0xffu));
  }
  std::array<std::uint32_t, 64> w{};
  for (std::size_t offset = 0; offset < data.size(); offset += 64u) {
    for (std::size_t i = 0; i < 16u; ++i) {
      w[i] = (static_cast<std::uint32_t>(data[offset + i * 4u]) << 24u) |
             (static_cast<std::uint32_t>(data[offset + i * 4u + 1u]) << 16u) |
             (static_cast<std::uint32_t>(data[offset + i * 4u + 2u]) << 8u) |
             static_cast<std::uint32_t>(data[offset + i * 4u + 3u]);
    }
    for (std::size_t i = 16u; i < 64u; ++i) {
      const std::uint32_t s0 =
          rotr(w[i - 15u], 7u) ^ rotr(w[i - 15u], 18u) ^ (w[i - 15u] >> 3u);
      const std::uint32_t s1 =
          rotr(w[i - 2u], 17u) ^ rotr(w[i - 2u], 19u) ^ (w[i - 2u] >> 10u);
      w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
    }
    std::uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
    std::uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
    for (std::size_t i = 0; i < 64u; ++i) {
      const std::uint32_t s1 = rotr(e, 6u) ^ rotr(e, 11u) ^ rotr(e, 25u);
      const std::uint32_t ch = (e & f) ^ ((~e) & g);
      const std::uint32_t temp1 = h + s1 + ch + kRoundConstants[i] + w[i];
      const std::uint32_t s0 = rotr(a, 2u) ^ rotr(a, 13u) ^ rotr(a, 22u);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t temp2 = s0 + maj;
      h = g;
      g = f;
      f = e;
      e = d + temp1;
      d = c;
      c = b;
      b = a;
      a = temp1 + temp2;
    }
    state[0] += a;
    state[1] += b;
    state[2] += c;
    state[3] += d;
    state[4] += e;
    state[5] += f;
    state[6] += g;
    state[7] += h;
  }
  static constexpr char kHex[] = "0123456789abcdef";
  std::string hex;
  hex.reserve(64u);
  for (const std::uint32_t word : state) {
    for (int shift = 28; shift >= 0; shift -= 4) {
      hex.push_back(kHex[(word >> shift) & 0x0fu]);
    }
  }
  return hex;
}

std::string readKernelBootId() {
  std::ifstream file("/proc/sys/kernel/random/boot_id");
  std::string raw;
  if (!std::getline(file, raw)) {
    return "unknown";
  }
  std::string clean;
  clean.reserve(raw.size());
  for (const unsigned char ch : raw) {
    if ((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'z') ||
        (ch >= 'A' && ch <= 'Z') || ch == '-') {
      clean.push_back(static_cast<char>(ch));
    }
  }
  return clean.empty() ? std::string("unknown") : clean;
}

struct AirborneFreezeLatchRegistry {
  std::mutex mutex;
  std::unordered_map<std::string, PersistedAirborneLatch> entries;
  std::string boot_id = readKernelBootId();
  std::string directory_override;
  std::atomic<std::uint64_t> tmp_counter{0u};
};

AirborneFreezeLatchRegistry &airborneFreezeLatchRegistry() {
  // Intentionally heap-allocated to avoid teardown ordering races on shutdown.
  static auto *registry = new AirborneFreezeLatchRegistry();
  return *registry;
}

std::string latchFilePathLocked(const AirborneFreezeLatchRegistry &registry,
                                const std::string &key) {
  std::string dir = registry.directory_override;
  if (dir.empty()) {
    const char *env_dir = std::getenv("XGC2_PX4_FREEZE_LATCH_DIR");
    if (env_dir != nullptr && env_dir[0] != '\0') {
      dir = env_dir;
    } else {
      dir = "/tmp";
    }
  }
  while (dir.size() > 1u && dir.back() == '/') {
    dir.pop_back();
  }
  return dir + "/xgc2-px4-vrpn-freeze-latch-" + registry.boot_id + "-" +
         sha256Hex(key);
}

std::string formatLatchMetric(double value) {
  if (!std::isfinite(value)) {
    return "inf";
  }
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(17) << value;
  return out.str();
}

double parseLatchMetric(const std::string &token) {
  if (token == "inf" || token == "+inf" || token == "-inf" || token == "nan") {
    return std::numeric_limits<double>::infinity();
  }
  std::istringstream in(token);
  in.imbue(std::locale::classic());
  double value = 0.0;
  in >> value;
  if (!in || !in.eof()) {
    return 0.0;
  }
  return value;
}

bool storePersistedAirborneLatch(const std::string &key,
                                 const PersistedAirborneLatch &value) {
  auto &registry = airborneFreezeLatchRegistry();
  std::lock_guard<std::mutex> lock(registry.mutex);
  registry.entries[key] = value;
  const std::string final_path = latchFilePathLocked(registry, key);
  const std::uint64_t seq =
      registry.tmp_counter.fetch_add(1u, std::memory_order_relaxed);
  const std::string tmp_path = final_path + ".tmp." +
                               std::to_string(::getpid()) + "." +
                               std::to_string(seq);
  const int fd = ::open(
      tmp_path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC,
      0600);
  if (fd < 0) {
    return false;
  }
  const std::string payload = "v1 " + formatLatchMetric(value.pos_jump_m) +
                              " " + formatLatchMetric(value.att_jump_rad) +
                              "\n";
  const char *cursor = payload.data();
  std::size_t remaining = payload.size();
  while (remaining > 0u) {
    const ssize_t written = ::write(fd, cursor, remaining);
    if (written < 0) {
      if (errno == EINTR) {
        continue;
      }
      ::close(fd);
      ::unlink(tmp_path.c_str());
      return false;
    }
    cursor += written;
    remaining -= static_cast<std::size_t>(written);
  }
  const bool synced = (::fsync(fd) == 0);
  const bool closed = (::close(fd) == 0);
  if (!synced || !closed || ::rename(tmp_path.c_str(), final_path.c_str()) != 0) {
    ::unlink(tmp_path.c_str());
    return false;
  }
  return true;
}

bool loadPersistedAirborneLatch(const std::string &key,
                                PersistedAirborneLatch *output) {
  auto &registry = airborneFreezeLatchRegistry();
  std::lock_guard<std::mutex> lock(registry.mutex);
  const auto existing = registry.entries.find(key);
  if (existing != registry.entries.end()) {
    if (output != nullptr) {
      *output = existing->second;
    }
    return true;
  }
  const std::string final_path = latchFilePathLocked(registry, key);
  const int fd = ::open(final_path.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
  if (fd < 0) {
    return false;
  }
  struct stat st {};
  if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) ||
      st.st_uid != ::geteuid()) {
    ::close(fd);
    return false;
  }
  char buffer[256];
  std::size_t total = 0u;
  while (total < sizeof(buffer) - 1u) {
    const ssize_t count =
        ::read(fd, buffer + total, sizeof(buffer) - 1u - total);
    if (count < 0) {
      if (errno == EINTR) {
        continue;
      }
      break;
    }
    if (count == 0) {
      break;
    }
    total += static_cast<std::size_t>(count);
  }
  ::close(fd);
  buffer[total] = '\0';
  PersistedAirborneLatch parsed;
  std::istringstream in(buffer);
  in.imbue(std::locale::classic());
  std::string version, pos_tok, att_tok;
  if (in >> version >> pos_tok >> att_tok && version == "v1") {
    parsed.pos_jump_m = parseLatchMetric(pos_tok);
    parsed.att_jump_rad = parseLatchMetric(att_tok);
  }
  // Fail closed when an owned per-boot latch file exists, even if truncated.
  registry.entries[key] = parsed;
  if (output != nullptr) {
    *output = parsed;
  }
  return true;
}

void erasePersistedAirborneLatch(const std::string &key) {
  auto &registry = airborneFreezeLatchRegistry();
  std::lock_guard<std::mutex> lock(registry.mutex);
  registry.entries.erase(key);
  const std::string final_path = latchFilePathLocked(registry, key);
  ::unlink(final_path.c_str());
}

template <typename RosVector>
void copyVector(const RosVector &source,
                xgc::semantic::common::v1::Vector3 *target) {
  target->set_x(source.x);
  target->set_y(source.y);
  target->set_z(source.z);
}

template <typename RosVector>
void copySelectedVector(const RosVector &source,
                        xgc::semantic::common::v1::Vector3 *target,
                        std::uint32_t fields, std::uint32_t first_bit) {
  if ((fields & (1u << first_bit)) != 0)
    target->set_x(source.x);
  if ((fields & (1u << (first_bit + 1))) != 0)
    target->set_y(source.y);
  if ((fields & (1u << (first_bit + 2))) != 0)
    target->set_z(source.z);
}

template <typename RosQuaternion>
void copyQuaternion(const RosQuaternion &source,
                    xgc::semantic::common::v1::Quaternion *target) {
  target->set_x(source.x);
  target->set_y(source.y);
  target->set_z(source.z);
  target->set_w(source.w);
}

template <typename Covariance>
void copyCovariance(const Covariance &source,
                    google::protobuf::RepeatedField<double> *target) {
  target->Reserve(static_cast<int>(source.size()));
  for (const double value : source) {
    target->Add(value);
  }
}

void addFault(xgc::semantic::common::v1::VehicleHealth *health,
              const std::string &code, const std::string &summary,
              std::uint32_t severity) {
  auto *fault = health->add_faults();
  fault->set_code(code);
  fault->set_summary(summary);
  fault->set_severity(severity);
}

void addBlocker(xgc::semantic::aerial::v1::OffboardInputStatus *status,
                const std::string &code, const std::string &summary,
                std::uint32_t severity) {
  auto *fault = status->add_blockers();
  fault->set_code(code);
  fault->set_summary(summary);
  fault->set_severity(severity);
}

xgc::semantic::aerial::v1::LocalCoordinateFrame
localCoordinateFrame(std::uint8_t frame) {
  switch (frame) {
  case mavros_msgs::PositionTarget::FRAME_LOCAL_NED:
    return xgc::semantic::aerial::v1::LOCAL_COORDINATE_FRAME_NED;
  case mavros_msgs::PositionTarget::FRAME_LOCAL_OFFSET_NED:
    return xgc::semantic::aerial::v1::LOCAL_COORDINATE_FRAME_OFFSET_NED;
  case mavros_msgs::PositionTarget::FRAME_BODY_NED:
    return xgc::semantic::aerial::v1::LOCAL_COORDINATE_FRAME_BODY_NED;
  case mavros_msgs::PositionTarget::FRAME_BODY_OFFSET_NED:
    return xgc::semantic::aerial::v1::LOCAL_COORDINATE_FRAME_BODY_OFFSET_NED;
  default:
    return xgc::semantic::aerial::v1::LOCAL_COORDINATE_FRAME_UNSPECIFIED;
  }
}

std::uint32_t localValidFieldsImpl(std::uint16_t mask) {
  std::uint32_t fields = 0;
  const std::uint16_t ignore[] = {
      mavros_msgs::PositionTarget::IGNORE_PX,
      mavros_msgs::PositionTarget::IGNORE_PY,
      mavros_msgs::PositionTarget::IGNORE_PZ,
      mavros_msgs::PositionTarget::IGNORE_VX,
      mavros_msgs::PositionTarget::IGNORE_VY,
      mavros_msgs::PositionTarget::IGNORE_VZ,
      mavros_msgs::PositionTarget::IGNORE_AFX,
      mavros_msgs::PositionTarget::IGNORE_AFY,
      mavros_msgs::PositionTarget::IGNORE_AFZ,
      mavros_msgs::PositionTarget::IGNORE_YAW,
      mavros_msgs::PositionTarget::IGNORE_YAW_RATE,
  };
  for (std::size_t index = 0; index < sizeof(ignore) / sizeof(ignore[0]);
       ++index) {
    if ((mask & ignore[index]) == 0)
      fields |= (1u << index);
  }
  return fields;
}

std::uint32_t attitudeValidFieldsImpl(std::uint8_t mask) {
  std::uint32_t fields = 0;
  if ((mask & mavros_msgs::AttitudeTarget::IGNORE_ATTITUDE) == 0)
    fields |= 1u << 0;
  if ((mask & mavros_msgs::AttitudeTarget::IGNORE_ROLL_RATE) == 0)
    fields |= 1u << 1;
  if ((mask & mavros_msgs::AttitudeTarget::IGNORE_PITCH_RATE) == 0)
    fields |= 1u << 2;
  if ((mask & mavros_msgs::AttitudeTarget::IGNORE_YAW_RATE) == 0)
    fields |= 1u << 3;
  if ((mask & mavros_msgs::AttitudeTarget::IGNORE_THRUST) == 0)
    fields |= 1u << 4;
  return fields;
}

bool finiteLocalSetpoint(const mavros_msgs::PositionTarget &message,
                         std::uint32_t fields) {
  const double values[] = {
      message.position.x,
      message.position.y,
      message.position.z,
      message.velocity.x,
      message.velocity.y,
      message.velocity.z,
      message.acceleration_or_force.x,
      message.acceleration_or_force.y,
      message.acceleration_or_force.z,
      message.yaw,
      message.yaw_rate,
  };
  for (std::size_t index = 0; index < sizeof(values) / sizeof(values[0]);
       ++index) {
    if ((fields & (1u << index)) != 0 && !std::isfinite(values[index]))
      return false;
  }
  return true;
}

bool finiteAttitudeSetpoint(const mavros_msgs::AttitudeTarget &message,
                            std::uint32_t fields) {
  if ((fields & (1u << 4)) != 0 && !std::isfinite(message.thrust))
    return false;
  if ((fields & (1u << 0)) != 0) {
    const auto &q = message.orientation;
    const double norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!std::isfinite(norm_squared) || norm_squared <= 1e-12)
      return false;
  }
  const double rates[] = {message.body_rate.x, message.body_rate.y,
                          message.body_rate.z};
  for (std::size_t index = 0; index < 3; ++index) {
    if ((fields & (1u << (index + 1))) != 0 && !std::isfinite(rates[index]))
      return false;
  }
  return true;
}

template <typename Handle>
bool requireRosRegistration(const Handle &handle, const std::string &endpoint,
                            std::string *error) {
  if (handle)
    return true;
  if (error != nullptr)
    *error =
        "ROS master did not accept native endpoint registration: " + endpoint;
  return false;
}

bool fail(std::string *error, const std::string &message) {
  if (error != nullptr)
    *error = message;
  return false;
}

struct NativeChannelBinding {
  const char *id;
  const char *processor;
  contract::ChannelKind kind;
  const char *output_type;
  std::size_t endpoint_count;
  std::size_t policy_count;
  bool observes;
};

const std::array<NativeChannelBinding, 24u> kNativeBindings{{
    {"state.pose", "px4.pose-estimate", contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.PoseEstimate", 1u, 0u, false},
    {"state.mocap.pose", "px4.mocap-pose",
     contract::ChannelKind::kStreamOut, "xgc.semantic.common.v1.PoseEstimate",
     2u, 1u, false},
    {"state.vision.pose", "px4.vision-pose",
     contract::ChannelKind::kStreamOut, "xgc.semantic.common.v1.PoseEstimate",
     1u, 4u, true},
    {"state.velocity", "px4.velocity-estimate",
     contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.VelocityEstimate", 1u, 0u, false},
    {"state.mocap.velocity", "px4.mocap-velocity",
     contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.VelocityEstimate", 2u, 0u, false},
    {"state.mocap.acceleration", "px4.mocap-acceleration",
     contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.AccelerationEstimate", 2u, 0u, false},
    {"state.mocap.speed", "px4.mocap-speed",
     contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.SpeedEstimate", 1u, 0u, false},
    {"state.localization.error", "px4.localization-position-error",
     contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.DistanceEstimate", 0u, 1u, true},
    {"state.imu", "px4.imu-estimate", contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.ImuEstimate", 1u, 0u, false},
    {"state.power", "px4.power-status", contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.PowerStatus", 1u, 0u, false},
    {"state.health", "px4.vehicle-health", contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.VehicleHealth", 2u, 0u, true},
    {"state.flight", "px4.flight-status", contract::ChannelKind::kStreamOut,
     "xgc.semantic.aerial.v1.FlightStatus", 2u, 0u, false},
    {"state.controller", "px4.controller-status",
     contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.ControllerStatus", 1u, 0u, false},
    {"setpoint.local", "px4.local-trajectory-setpoint",
     contract::ChannelKind::kStreamOut,
     "xgc.semantic.aerial.v1.LocalTrajectorySetpoint", 1u, 0u, false},
    {"setpoint.attitude", "px4.attitude-setpoint",
     contract::ChannelKind::kStreamOut,
     "xgc.semantic.aerial.v1.AttitudeSetpoint", 1u, 0u, false},
    {"diagnostic.fcu-link", "px4.fcu-link-status",
     contract::ChannelKind::kStreamOut, "xgc.semantic.aerial.v1.FcuLinkStatus",
     1u, 0u, false},
    {"diagnostic.offboard-input", "px4.offboard-input-status",
     contract::ChannelKind::kStreamOut,
     "xgc.semantic.aerial.v1.OffboardInputStatus", 0u, 2u, true},
    {"diagnostic.stream-health", "common.stream-health-report",
     contract::ChannelKind::kStreamOut,
     "xgc.semantic.common.v1.StreamHealthReport", 0u, 0u, true},
    {"operation.arm", "px4.arm", contract::ChannelKind::kOperation,
     "xgc.v1.Empty", 1u, 1u, false},
    {"operation.mode", "px4.mode", contract::ChannelKind::kOperation,
     "xgc.v1.Empty", 1u, 2u, false},
    {"operation.autopilot-reboot", "px4.autopilot-reboot",
     contract::ChannelKind::kOperation, "xgc.v1.Empty", 1u, 8u, false},
    {"operation.force-disarm", "px4.force-disarm",
     contract::ChannelKind::kOperation, "xgc.v1.Empty", 1u, 3u, false},
    {"operation.motion-intent", "px4.set-motion-intent",
     contract::ChannelKind::kOperation, "xgc.v1.Empty", 1u, 6u, false},
    {"operation.motion-intent-release", "px4.release-motion-intent",
     contract::ChannelKind::kOperation, "xgc.v1.Empty", 1u, 1u, false},
}};

bool resolveEndpointTemplate(const contract::EndpointMetadata &endpoint,
                             const xgc2_ros1_robot_adapter::RobotConfig &config,
                             std::string *resolved, std::string *error) {
  if (resolved == nullptr)
    return fail(error, "resolved endpoint output is required");
  std::string value(endpoint.name_template);
  std::size_t begin = value.find('{');
  while (begin != std::string::npos) {
    const std::size_t end = value.find('}', begin + 1u);
    if (end == std::string::npos)
      return fail(error, "generated endpoint template is malformed");
    const std::string parameter = value.substr(begin + 1u, end - begin - 1u);
    const auto found = config.parameters.find(parameter);
    if (found == config.parameters.end())
      return fail(error, "endpoint template requires parameter " + parameter);
    value.replace(begin, end - begin + 1u, found->second);
    begin = value.find('{', begin + found->second.size());
  }
  if (value.find('}') != std::string::npos)
    return fail(error, "generated endpoint template is malformed");
  if (endpoint.scope == contract::EndpointScope::kGlobal) {
    *resolved = topicName("", value);
  } else {
    const auto namespace_value =
        config.parameters.find("namespace");
    if (namespace_value == config.parameters.end())
      return fail(error, "robot namespace parameter is missing");
    *resolved = topicName(namespace_value->second, value);
  }
  std::string ros_error;
  if (*resolved == "/" || !ros::names::validate(*resolved, ros_error)) {
    return fail(error, "generated native endpoint is invalid: " + ros_error);
  }
  return true;
}

bool resolveEndpoint(const xgc2_ros1_robot_adapter::RobotConfig &config,
                     const std::string &channel_id, contract::EndpointKind kind,
                     const std::string &role, const std::string &ros_type,
                     std::string *resolved, std::string *error) {
  contract::ChannelMetadata channel{};
  if (!InstalledContract().channelMetadata(config.profile_id, channel_id, &channel))
    return fail(error, "generated channel is missing: " + channel_id);
  const auto *endpoint = contract::channelEndpoint(channel, kind, role);
  if (endpoint == nullptr || endpoint->ros_type != ros_type)
    return fail(error, "native ROS endpoint binding drifted: " + channel_id);
  return resolveEndpointTemplate(*endpoint, config, resolved, error);
}

double channelStaleAfterSeconds(const std::string &profile_id,
                                const std::string &channel_id) {
  contract::ChannelMetadata channel{};
  if (!InstalledContract().channelMetadata(profile_id, channel_id, &channel) ||
      channel.stale_after_millis == 0u)
    throw std::logic_error("generated channel stale policy is invalid");
  return static_cast<double>(channel.stale_after_millis) / 1000.0;
}

} // namespace

std::uint32_t localSetpointValidFields(std::uint16_t type_mask) {
  return localValidFieldsImpl(type_mask);
}

std::uint32_t attitudeSetpointValidFields(std::uint8_t type_mask) {
  return attitudeValidFieldsImpl(type_mask);
}

std::string topicName(const std::string &robot_namespace,
                      const std::string &relative_name) {
  const std::string clean_namespace = cleanTopicPart(robot_namespace);
  const std::string clean_name = cleanTopicPart(relative_name);
  if (clean_namespace.empty()) {
    return "/" + clean_name;
  }
  return "/" + clean_namespace + "/" + clean_name;
}

bool resolveRemoteControlTopic(
    const xgc2_ros1_robot_adapter::RobotConfig &config, std::string *topic,
    std::string *error) {
  return resolveEndpoint(config, "operation.motion-intent",
                         contract::EndpointKind::kOutput, "output",
                         "mavros_msgs/PositionTarget", topic, error);
}

bool validRobotNamespace(const std::string &value, std::string *error) {
  if (value.empty() || value == "/") {
    if (error != nullptr) {
      *error = "namespace must not be empty or root";
    }
    return false;
  }
  if (value.front() != '/') {
    if (error != nullptr) {
      *error = "namespace must be absolute";
    }
    return false;
  }
  if (value.back() == '/') {
    if (error != nullptr) {
      *error = "namespace must not have a trailing slash";
    }
    return false;
  }
  if (value.find("//") != std::string::npos) {
    if (error != nullptr) {
      *error = "namespace must not contain repeated slashes";
    }
    return false;
  }
  std::string ros_error;
  if (!ros::names::validate(value, ros_error)) {
    if (error != nullptr) {
      *error = ros_error;
    }
    return false;
  }
  return true;
}

bool validMocapRigidBodyName(const std::string &value, std::string *error) {
  static const std::regex pattern("^[A-Za-z][A-Za-z0-9_]*$");
  if (!std::regex_match(value, pattern)) {
    if (error != nullptr)
      *error = "mocap rigid-body name must match ^[A-Za-z][A-Za-z0-9_]*$";
    return false;
  }
  return true;
}

bool loadPositioningLivenessConfig(
    const xgc2_ros1_robot_adapter::RobotConfig &config,
    xgc2_ros1_robot_adapter::PositioningHealthConfig *output,
    std::string *error) {
  if (!xgc2_ros1_robot_adapter::parsePositioningHealthConfig(
          config.parameters, output, error)) {
    return false;
  }
  const double profile_stale_s =
      channelStaleAfterSeconds(config.profile_id, "state.mocap.pose");
  if (std::isfinite(profile_stale_s) && profile_stale_s > output->timeout_seconds) {
    output->timeout_seconds = profile_stale_s;
  }
  return xgc2_ros1_robot_adapter::validPositioningHealthConfig(*output, error);
}

bool validVisionPose(const geometry_msgs::PoseStamped &message) {
  return xgc2_ros1_robot_adapter::validLocalizationPose(message);
}

bool normalizeVisionPose(geometry_msgs::PoseStamped *message) {
  if (message == nullptr || !validVisionPose(*message))
    return false;
  auto &orientation = message->pose.orientation;
  const double norm = std::hypot(std::hypot(orientation.x, orientation.y),
                                 std::hypot(orientation.z, orientation.w));
  orientation.x /= norm;
  orientation.y /= norm;
  orientation.z /= norm;
  orientation.w /= norm;
  return std::isfinite(orientation.x) && std::isfinite(orientation.y) &&
         std::isfinite(orientation.z) && std::isfinite(orientation.w);
}

bool sourceIsFresh(SteadyTimePoint last_seen, SteadyTimePoint now,
                   double stale_after_seconds) {
  if (last_seen == SteadyTimePoint{} || stale_after_seconds <= 0.0 ||
      now < last_seen) {
    return false;
  }
  return std::chrono::duration<double>(now - last_seen).count() <=
         stale_after_seconds;
}

bool px4IsOnline(bool state_known, bool state_fresh, bool connected) {
  return state_known && state_fresh && connected;
}

double quaternionAngularDistanceRad(const geometry_msgs::Quaternion &left,
                                    const geometry_msgs::Quaternion &right) {
  const double left_norm =
      std::hypot(std::hypot(left.x, left.y), std::hypot(left.z, left.w));
  const double right_norm =
      std::hypot(std::hypot(right.x, right.y), std::hypot(right.z, right.w));
  if (!std::isfinite(left_norm) || !std::isfinite(right_norm) ||
      left_norm <= 1e-9 || right_norm <= 1e-9) {
    return std::numeric_limits<double>::infinity();
  }
  const double dot =
      (left.x * right.x + left.y * right.y + left.z * right.z +
       left.w * right.w) /
      (left_norm * right_norm);
  if (!std::isfinite(dot)) {
    return std::numeric_limits<double>::infinity();
  }
  const double clamped = std::min(1.0, std::abs(dot));
  return 2.0 * std::acos(clamped);
}

bool posesRepeated7Dof(const geometry_msgs::PoseStamped &left,
                       const geometry_msgs::PoseStamped &right) {
  const auto &lp = left.pose.position;
  const auto &rp = right.pose.position;
  const auto &lq = left.pose.orientation;
  const auto &rq = right.pose.orientation;
  const double dot =
      lq.x * rq.x + lq.y * rq.y + lq.z * rq.z + lq.w * rq.w;
  if (!std::isfinite(dot)) {
    return false;
  }
  const double sign = dot < 0.0 ? -1.0 : 1.0;
  const double diffs[7] = {
      std::abs(lp.x - rp.x),
      std::abs(lp.y - rp.y),
      std::abs(lp.z - rp.z),
      std::abs(lq.x - sign * rq.x),
      std::abs(lq.y - sign * rq.y),
      std::abs(lq.z - sign * rq.z),
      std::abs(lq.w - sign * rq.w),
  };
  for (const double d : diffs) {
    if (!std::isfinite(d) || d > kAirborneFreezeMaxDiff) {
      return false;
    }
  }
  return true;
}

bool BuildNativeProfileConfig(
    const xgc2_ros1_robot_adapter::RobotConfig &config,
    NativeProfileConfig *output, std::string *error) {
  if (output == nullptr)
    return fail(error, "PX4 native profile output is required");
  if (!InstalledContract().profileDigest(config.profile_id))
    return fail(error, "PX4 native profile identity is unsupported");

  contract::ParameterMetadata mocap_descriptor{};
  const bool canonical_input = !InstalledContract().parameterMetadata(config.profile_id, "mocap_rigid_body", &mocap_descriptor);
  const bool zenoh_requested = config.parameters.count("zenoh_endpoint") != 0u ||
                               config.parameters.count("localization_source") != 0u;
  if (!canonical_input) {
    const std::size_t binding_count =
        config.parameters.size() - config.parameters.count("ros_master_uri") -
        config.parameters.count("ros_ip") -
        config.parameters.count("publish_vision") -
        config.parameters.count("localization_delay_ms") -
        config.parameters.count("localization_pose_topic") -
        config.parameters.count("localization_twist_topic") -
        config.parameters.count("zenoh_endpoint") -
        config.parameters.count("localization_source") -
        config.parameters.count("mocap_sensor") -
        config.parameters.count("mocap_frame_id") -
        config.parameters.count("mocap_marker_from_body");
    if (binding_count != 8u && !(zenoh_requested && binding_count == 7u))
      return fail(error, "PX4 native parameter binding is not exhaustive");
    contract::ParameterMetadata publish_vision_parameter{};
    contract::ParameterMetadata namespace_descriptor{};
    contract::ParameterMetadata mocap_parameter{};
    contract::ParameterMetadata positioning_frames{};
    contract::ParameterMetadata positioning_threshold{};
    contract::ParameterMetadata source_root{};
    contract::ParameterMetadata offset_x{};
    contract::ParameterMetadata offset_y{};
    contract::ParameterMetadata offset_z{};
    if (!InstalledContract().parameterMetadata(config.profile_id, "publish_vision",
                                     &publish_vision_parameter) ||
        publish_vision_parameter.type != contract::ParameterType::kBoolean ||
        publish_vision_parameter.required ||
        !InstalledContract().parameterMetadata(config.profile_id, "namespace",
                                     &namespace_descriptor) ||
        namespace_descriptor.type != contract::ParameterType::kString ||
        !namespace_descriptor.required ||
        !InstalledContract().parameterMetadata(config.profile_id, "mocap_rigid_body",
                                     &mocap_parameter) ||
        mocap_parameter.type != contract::ParameterType::kString ||
        !mocap_parameter.required ||
        std::string(mocap_parameter.pattern) != "^[A-Za-z][A-Za-z0-9_]*$" ||
        !InstalledContract().parameterMetadata(config.profile_id, "mocap_source_root", &source_root) ||
        source_root.type != contract::ParameterType::kString || source_root.required ||
        !std::string(source_root.pattern).empty() ||
        !InstalledContract().parameterMetadata(config.profile_id, "localization_offset_x", &offset_x) ||
        offset_x.type != contract::ParameterType::kNumber || offset_x.required ||
        !InstalledContract().parameterMetadata(config.profile_id, "localization_offset_y", &offset_y) ||
        offset_y.type != contract::ParameterType::kNumber || offset_y.required ||
        !InstalledContract().parameterMetadata(config.profile_id, "localization_offset_z", &offset_z) ||
        offset_z.type != contract::ParameterType::kNumber || offset_z.required ||
        !InstalledContract().parameterMetadata(config.profile_id, "positioning_frame_number", &positioning_frames) ||
        positioning_frames.type != contract::ParameterType::kInteger || !positioning_frames.required ||
        !InstalledContract().parameterMetadata(config.profile_id, "positioning_comparison_threshold_m", &positioning_threshold) ||
        positioning_threshold.type != contract::ParameterType::kNumber || !positioning_threshold.required) {
      return fail(error, "PX4 native parameter descriptors drifted");
    }
  }
  const auto namespace_value =
      config.parameters.find("namespace");
  const auto mocap_value = config.parameters.find("mocap_rigid_body");
  std::string parameter_error;
  if (namespace_value == config.parameters.end() ||
      !validRobotNamespace(namespace_value->second, &parameter_error)) {
    return fail(error,
                "PX4 namespace parameter is invalid: " + parameter_error);
  }
  if (!canonical_input && (mocap_value == config.parameters.end() ||
      !validMocapRigidBodyName(mocap_value->second, &parameter_error))) {
    return fail(error, "PX4 mocap parameter is invalid: " + parameter_error);
  }
  xgc2_ros1_robot_adapter::PositioningHealthConfig positioning_config;
  if (!loadPositioningLivenessConfig(config, &positioning_config,
                                     &parameter_error))
    return fail(error, "PX4 positioning parameters are invalid: " + parameter_error);
  xgc2_ros1_robot_adapter::LocalizationProjectionConfig localization;
  xgc2_ros1_robot_adapter::ZenohLocalizationConfig zenoh_localization;
  if (!canonical_input) {
    if (zenoh_requested) {
      const auto endpoint = config.parameters.find("zenoh_endpoint");
      const auto source = config.parameters.find("localization_source");
      if (endpoint == config.parameters.end() || endpoint->second.empty() ||
          source == config.parameters.end() || source->second.empty()) {
        return fail(error, "PX4 Zenoh localization requires endpoint and source");
      }
      zenoh_localization.enabled = true;
      zenoh_localization.endpoint = endpoint->second;
      zenoh_localization.source = source->second;
      zenoh_localization.tracker = mocap_value->second;
      const auto sensor = config.parameters.find("mocap_sensor");
      if (sensor != config.parameters.end()) {
        std::size_t parsed = 0u;
        try {
          const long value = std::stol(sensor->second, &parsed);
          if (parsed != sensor->second.size() ||
              value < std::numeric_limits<std::int32_t>::min() ||
              value > std::numeric_limits<std::int32_t>::max())
            return fail(error, "PX4 mocap_sensor is out of range");
          zenoh_localization.sensor = static_cast<std::int32_t>(value);
        } catch (const std::exception &) {
          return fail(error, "PX4 mocap_sensor is invalid");
        }
      }
      const auto frame = config.parameters.find("mocap_frame_id");
      if (frame != config.parameters.end() && !frame->second.empty())
        zenoh_localization.frame_id = frame->second;
      if (!xgc2_ros1_robot_adapter::parseLocalizationOffsets(
              config.parameters, &localization, &parameter_error))
        return fail(error, "PX4 localization parameters are invalid: " + parameter_error);
    } else if (!xgc2_ros1_robot_adapter::parseLocalizationProjectionConfig(
                   config.parameters, &localization, &parameter_error)) {
      return fail(error, "PX4 localization parameters are invalid: " + parameter_error);
    }
  }

  contract::ChannelMetadata pose_channel{};
  if (config.parameters.count("mocap_marker_from_body") != 0u &&
      config.profile_id != "px4-multirotor.physical.vrpn")
    return fail(error, "physical asset extrinsic cannot be applied to a simulation profile");
  if (!xgc2_ros1_robot_adapter::parseLocalizationExtrinsic(
          config.parameters, &localization, &parameter_error))
    return fail(error, "PX4 localization extrinsic is invalid: " + parameter_error);
  bool apply_world_offset = false;
  if (!InstalledContract().channelMetadata(config.profile_id, "state.mocap.pose", &pose_channel) ||
      !contract::channelPolicyBoolean(pose_channel, "apply_world_offset", &apply_world_offset))
    return fail(error, "PX4 localization offset policy is missing");
  if (!apply_world_offset)
    localization.offset_x = localization.offset_y = localization.offset_z = 0.0;

  std::size_t channel_count = 0u;
  const auto *channels =
      InstalledContract().profileChannels(config.profile_id, &channel_count);
  if (channels == nullptr || channel_count != kNativeBindings.size() - (canonical_input ? 3u : 0u))
    return fail(error, "PX4 native channel binding is not exhaustive");
  for (const auto &binding : kNativeBindings) {
    const std::string id(binding.id);
    if (canonical_input && (id == "state.vision.pose" ||
                            id == "state.mocap.acceleration" ||
                            id == "state.localization.error"))
      continue;
    const auto endpoint_count =
        binding.endpoint_count -
        (canonical_input &&
                 (id == "state.mocap.pose" || id == "state.mocap.velocity")
             ? 1u
             : 0u) +
        (id == "state.health" &&
                 config.profile_id == "px4-multirotor.physical.vrpn"
             ? 1u
             : 0u);
    const auto policy_count =
        binding.policy_count +
        (id == "state.vision.pose" &&
                 config.profile_id == "px4-multirotor.physical.vrpn"
             ? 1u
             : 0u);
    contract::ChannelMetadata channel{};
    if (!InstalledContract().channelMetadata(config.profile_id, binding.id, &channel) ||
        channel.kind != binding.kind ||
        std::string(channel.processor) != binding.processor ||
        channel.output_message_id == 0u ||
        channel.endpoint_count != endpoint_count ||
        channel.policy_count != policy_count ||
        (channel.observes_count > 0u) != binding.observes) {
      return fail(error, std::string("PX4 native channel binding drifted: ") +
                             binding.id);
    }
    contract::MessageMetadata message{};
    if (!InstalledContract().messageMetadata(channel.output_message_id, &message) ||
        std::string(message.type_name) != binding.output_type) {
      return fail(error, std::string("PX4 output schema binding drifted: ") +
                             binding.id);
    }
    if (binding.kind == contract::ChannelKind::kOperation) {
      if (channel.input_message_id == 0u ||
          channel.operation_timeout_millis == 0u ||
          channel.operation_timeout_millis > 5000u ||
          channel.stale_after_millis != 0u ||
          std::string(channel.operation_id).empty() ||
          std::string(channel.operation_contract.idempotency) != "required" ||
          channel.operation_contract.cancellation_supported ||
          !channel.operation_contract.deadline_required) {
        return fail(error, std::string("PX4 operation binding drifted: ") +
                               binding.id);
      }
      // Only the release operation makes the robot safer; it must say so,
      // since that is what keeps it dispatchable after an unknown result.
      if (std::string(channel.operation_contract.safety) !=
          (std::string(binding.id) == "operation.motion-intent-release"
               ? "release"
               : "none"))
        return fail(error, "PX4 operation safety contract drifted");
      const std::string expected_side_effect =
          (std::string(binding.id) == "operation.autopilot-reboot" ||
           std::string(binding.id) == "operation.force-disarm")
              ? "non-idempotent"
              : "idempotent";
      if (channel.operation_contract.side_effect != expected_side_effect)
        return fail(error, "PX4 operation side-effect contract drifted");
    } else if (channel.input_message_id != 0u ||
               channel.output_rate_hz <= 0.0 ||
               channel.operation_timeout_millis != 0u ||
               channel.stale_after_millis == 0u ||
               !std::string(channel.operation_id).empty() ||
               !std::string(channel.operation_contract.side_effect).empty()) {
      return fail(error,
                  std::string("PX4 stream binding drifted: ") + binding.id);
    }
    for (std::size_t index = 0u; index < channel.observes_count; ++index) {
      contract::ChannelMetadata observed{};
      if (!InstalledContract().channelMetadata(config.profile_id, channel.observes[index],
                                     &observed) ||
          observed.kind != contract::ChannelKind::kStreamOut)
        return fail(error, "PX4 observes binding references an invalid stream");
    }
  }

  NativeProfileConfig candidate;
  candidate.publish_vision = !canonical_input;
  const auto publish_vision = config.parameters.find("publish_vision");
  if (publish_vision != config.parameters.end()) {
    if (publish_vision->second != "true" && publish_vision->second != "false")
      return fail(error, "PX4 publish_vision parameter must be true or false");
    candidate.publish_vision = publish_vision->second == "true";
  }
  std::string flight_state_endpoint;
  std::string flight_extended_state_endpoint;
  std::string mocap_speed_endpoint;
  std::string force_disarm_endpoint;
  const auto input = contract::EndpointKind::kInput;
  const auto output_kind = contract::EndpointKind::kOutput;
  const auto service = contract::EndpointKind::kService;
  if (!resolveEndpoint(config, "state.pose", input, "pose",
                       "geometry_msgs/PoseStamped", &candidate.pose_endpoint,
                       error) ||
      !resolveEndpoint(config, "state.mocap.pose", input, "pose",
                       "geometry_msgs/PoseStamped", &candidate.mocap_endpoint,
                       error) ||
      (!canonical_input && !resolveEndpoint(config, "state.mocap.pose", output_kind, "output",
                       "geometry_msgs/PoseStamped", &candidate.canonical_pose_endpoint,
                       error)) ||
      (!canonical_input && !resolveEndpoint(config, "state.vision.pose", output_kind, "output",
                       "geometry_msgs/PoseStamped",
                       &candidate.vision_pose_endpoint, error)) ||
      !resolveEndpoint(config, "state.mocap.velocity", input, "velocity",
                       "geometry_msgs/TwistStamped",
                       &candidate.mocap_velocity_endpoint, error) ||
      (!canonical_input && !resolveEndpoint(config, "state.mocap.velocity", output_kind, "output",
                       "geometry_msgs/TwistStamped",
                       &candidate.canonical_velocity_endpoint, error)) ||
      (!canonical_input && !resolveEndpoint(config, "state.mocap.acceleration", input, "acceleration",
                       "geometry_msgs/TwistStamped",
                       &candidate.mocap_acceleration_endpoint, error)) ||
      (!canonical_input && !resolveEndpoint(config, "state.mocap.acceleration", output_kind, "output",
                       "geometry_msgs/AccelStamped",
                       &candidate.canonical_acceleration_endpoint, error)) ||
      !resolveEndpoint(config, "state.mocap.speed", input, "velocity",
                       "geometry_msgs/TwistStamped", &mocap_speed_endpoint,
                       error) ||
      !resolveEndpoint(config, "state.velocity", input, "velocity",
                       "geometry_msgs/TwistStamped",
                       &candidate.velocity_endpoint, error) ||
      !resolveEndpoint(config, "state.imu", input, "imu", "sensor_msgs/Imu",
                       &candidate.imu_endpoint, error) ||
      !resolveEndpoint(config, "state.power", input, "battery",
                       "sensor_msgs/BatteryState", &candidate.power_endpoint,
                       error) ||
      !resolveEndpoint(config, "state.controller", input, "status",
                       "std_msgs/String",
                       &candidate.controller_status_endpoint, error) ||
      !resolveEndpoint(config, "state.health", input, "state",
                       "mavros_msgs/State", &candidate.state_endpoint, error) ||
      !resolveEndpoint(config, "state.health", input, "extended_state",
                       "mavros_msgs/ExtendedState",
                       &candidate.extended_state_endpoint, error) ||
      (config.profile_id == "px4-multirotor.physical.vrpn" &&
       !resolveEndpoint(config, "state.health", input, "estimator_status",
                        "mavros_msgs/EstimatorStatus",
                        &candidate.estimator_status_endpoint, error)) ||
      !resolveEndpoint(config, "state.flight", input, "state",
                       "mavros_msgs/State", &flight_state_endpoint, error) ||
      !resolveEndpoint(config, "state.flight", input, "extended_state",
                       "mavros_msgs/ExtendedState",
                       &flight_extended_state_endpoint, error) ||
      !resolveEndpoint(config, "setpoint.local", input, "setpoint",
                       "mavros_msgs/PositionTarget",
                       &candidate.local_setpoint_endpoint, error) ||
      !resolveEndpoint(config, "setpoint.attitude", input, "setpoint",
                       "mavros_msgs/AttitudeTarget",
                       &candidate.attitude_setpoint_endpoint, error) ||
      !resolveEndpoint(config, "diagnostic.fcu-link", input, "timesync",
                       "mavros_msgs/TimesyncStatus",
                       &candidate.timesync_endpoint, error) ||
      !resolveEndpoint(config, "operation.arm", service, "service",
                       "mavros_msgs/CommandBool",
                       &candidate.arm_service_endpoint, error) ||
      !resolveEndpoint(config, "operation.mode", service, "service",
                       "mavros_msgs/SetMode", &candidate.mode_service_endpoint,
                       error) ||
      !resolveEndpoint(config, "operation.autopilot-reboot", service, "service",
                       "mavros_msgs/CommandLong",
                       &candidate.reboot_service_endpoint, error) ||
      !resolveEndpoint(config, "operation.force-disarm", service, "service",
                       "mavros_msgs/CommandLong", &force_disarm_endpoint,
                       error) ||
      !resolveRemoteControlTopic(config, &candidate.remote_control_endpoint,
                                 error)) {
    return false;
  }
  if (flight_state_endpoint != candidate.state_endpoint ||
      flight_extended_state_endpoint != candidate.extended_state_endpoint) {
    return fail(error,
                "PX4 health and flight channels must share state inputs");
  }
  if (force_disarm_endpoint != candidate.reboot_service_endpoint) {
    return fail(error,
                "PX4 force-disarm and reboot must share mavros/cmd/command");
  }
  if (!canonical_input) {
    contract::ChannelMetadata error_channel{};
    double delay_ms = 0.0;
    if (!InstalledContract().channelMetadata(config.profile_id, "state.localization.error", &error_channel) ||
        !contract::channelPolicyNumber(error_channel, "measurement_delay_ms", &delay_ms))
      return fail(error, "PX4 localization delay policy is missing");
    const auto override_delay = config.parameters.find("localization_delay_ms");
    if (override_delay != config.parameters.end()) {
      std::size_t parsed = 0;
      try {
        delay_ms = std::stod(override_delay->second, &parsed);
        if (parsed != override_delay->second.size())
          return fail(error, "PX4 localization_delay_ms must be numeric");
      } catch (const std::exception &) {
        return fail(error, "PX4 localization_delay_ms must be numeric");
      }
    }
    if (!std::isfinite(delay_ms) || delay_ms < 0.0 || delay_ms > 1000.0)
      return fail(error, "PX4 localization_delay_ms must be between 0 and 1000");
    candidate.localization_delay_seconds = delay_ms / 1000.0;
  }
  candidate.localization = localization;
  candidate.zenoh_localization = zenoh_localization;
  if (!canonical_input) {
    candidate.mocap_endpoint = topicName(localization.source_root, candidate.mocap_endpoint);
    candidate.mocap_velocity_endpoint =
        topicName(localization.source_root, candidate.mocap_velocity_endpoint);
    candidate.mocap_acceleration_endpoint =
        topicName(localization.source_root, candidate.mocap_acceleration_endpoint);
    mocap_speed_endpoint = topicName(localization.source_root, mocap_speed_endpoint);
  }
  if (candidate.mocap_velocity_endpoint != mocap_speed_endpoint) {
    return fail(error,
                "PX4 mocap velocity and speed must share the canonical twist input");
  }

  contract::ChannelMetadata offboard{};
  contract::ChannelMetadata arm{};
  contract::ChannelMetadata mode{};
  contract::ChannelMetadata reboot{};
  contract::ChannelMetadata remote{};
  InstalledContract().channelMetadata(config.profile_id, "diagnostic.offboard-input",
                            &offboard);
  InstalledContract().channelMetadata(config.profile_id, "operation.arm", &arm);
  InstalledContract().channelMetadata(config.profile_id, "operation.mode", &mode);
  InstalledContract().channelMetadata(config.profile_id, "operation.autopilot-reboot",
                            &reboot);
  InstalledContract().channelMetadata(config.profile_id, "operation.motion-intent",
                            &remote);
  double offboard_rate = 0.0;
  std::int64_t offboard_timeout = 0;
  const char *const *allowed_modes = nullptr;
  std::size_t allowed_mode_count = 0u;
  std::int64_t arm_timeout = 0;
  std::int64_t mode_timeout = 0;
  std::int64_t reboot_timeout = 0;
  std::int64_t state_timeout = 0;
  std::int64_t mav_command = 0;
  std::int64_t reboot_param = 0;
  bool require_known = false;
  bool require_fresh = false;
  bool require_connected = false;
  bool require_disarmed = false;
  double remote_altitude = 0.0;
  double remote_linear = 0.0;
  double remote_yaw = 0.0;
  std::int64_t remote_publish_rate = 0;
  std::int64_t remote_timeout = 0;
  std::int64_t remote_core_silence = 0;
  if (!contract::channelPolicyNumber(offboard, "minimum_rate_hz",
                                     &offboard_rate) ||
      !contract::channelPolicyInteger(offboard, "source_timeout_ms",
                                      &offboard_timeout) ||
      offboard_rate <= 0.0 || offboard_timeout <= 0 ||
      !contract::channelPolicyInteger(arm, "timeout_ms", &arm_timeout) ||
      !contract::channelPolicyInteger(mode, "timeout_ms", &mode_timeout) ||
      !contract::channelPolicyStringArray(mode, "allowed_modes", &allowed_modes,
                                          &allowed_mode_count) ||
      allowed_mode_count == 0u ||
      !contract::channelPolicyInteger(reboot, "timeout_ms", &reboot_timeout) ||
      !contract::channelPolicyInteger(reboot, "state_timeout_ms",
                                      &state_timeout) ||
      !contract::channelPolicyInteger(reboot, "mav_command", &mav_command) ||
      !contract::channelPolicyInteger(reboot, "normal_reboot_param1",
                                      &reboot_param) ||
      !contract::channelPolicyBoolean(reboot, "require_state_known",
                                      &require_known) ||
      !contract::channelPolicyBoolean(reboot, "require_state_fresh",
                                      &require_fresh) ||
      !contract::channelPolicyBoolean(reboot, "require_connected",
                                      &require_connected) ||
      !contract::channelPolicyBoolean(reboot, "require_disarmed",
                                      &require_disarmed) ||
      !contract::channelPolicyNumber(remote, "altitude_meters",
                                     &remote_altitude) ||
      !contract::channelPolicyNumber(remote, "maximum_linear_velocity_mps",
                                     &remote_linear) ||
      !contract::channelPolicyNumber(remote, "maximum_yaw_rate_rps",
                                     &remote_yaw) ||
      !contract::channelPolicyInteger(remote, "publish_rate_hz",
                                      &remote_publish_rate) ||
      !contract::channelPolicyInteger(remote, "timeout_ms", &remote_timeout) ||
      !contract::channelPolicyInteger(remote, "core_silence_ms",
                                      &remote_core_silence) ||
      mav_command != 246 || reboot_param != 1 || !require_known ||
      !require_fresh || !require_connected || !require_disarmed ||
      remote_altitude != 1.0 || remote_linear <= 0.0 || remote_yaw <= 0.0 ||
      remote_publish_rate != 10 || remote_timeout != 1000 ||
      remote_core_silence < 0 || remote_core_silence > 60000) {
    return fail(error, "PX4 native policy binding is incomplete or unsafe");
  }
  candidate.offboard_source_timeout_seconds =
      static_cast<double>(offboard_timeout) / 1000.0;
  candidate.offboard_minimum_rate_hz = offboard_rate;
  candidate.reboot_state_timeout_seconds =
      static_cast<double>(state_timeout) / 1000.0;
  const std::int64_t maximum_timeout =
      std::max(std::max(arm_timeout, mode_timeout),
               std::max(reboot_timeout, remote_timeout));
  if (maximum_timeout <= 0 || maximum_timeout > 5000)
    return fail(error, "PX4 operation timeout exceeds the native limit");
  candidate.maximum_operation_timeout_seconds =
      static_cast<double>(maximum_timeout) / 1000.0;
  candidate.remote_control_altitude_meters = remote_altitude;
  candidate.remote_control_maximum_linear_velocity_mps = remote_linear;
  candidate.remote_control_maximum_yaw_rate_rps = remote_yaw;
  candidate.remote_control_core_silence_ms = remote_core_silence;
  candidate.allowed_modes.reserve(allowed_mode_count);
  std::set<std::string> unique_modes;
  for (std::size_t index = 0u; index < allowed_mode_count; ++index) {
    if (allowed_modes[index] == nullptr || allowed_modes[index][0] == '\0' ||
        !unique_modes.insert(allowed_modes[index]).second) {
      return fail(error, "PX4 allowed-mode policy is empty or duplicated");
    }
    candidate.allowed_modes.emplace_back(allowed_modes[index]);
  }
  if (!canonical_input) {
    contract::ChannelMetadata vision_pose{};
    InstalledContract().channelMetadata(config.profile_id, "state.vision.pose",
                                        &vision_pose);
    double max_vision_attitude_jump_rad = 0.0;
    constexpr double kPi = 3.14159265358979323846;
    if (!contract::channelPolicyNumber(vision_pose,
                                       "max_vision_attitude_jump_rad",
                                       &max_vision_attitude_jump_rad) ||
        !std::isfinite(max_vision_attitude_jump_rad) ||
        max_vision_attitude_jump_rad <= 0.0 ||
        max_vision_attitude_jump_rad > kPi + 1e-9) {
      return fail(error, "PX4 vision attitude divergence threshold is invalid");
    }
    candidate.max_vision_attitude_jump_rad = max_vision_attitude_jump_rad;
    bool airborne_freeze_suppress_enabled = false;
    const bool require_freeze_flag =
        config.profile_id == "px4-multirotor.physical.vrpn";
    const bool has_freeze_flag =
        contract::channelPolicy(vision_pose,
                                "airborne_freeze_suppress_enabled") != nullptr;
    if (require_freeze_flag || has_freeze_flag) {
      if (!contract::channelPolicyBoolean(
              vision_pose, "airborne_freeze_suppress_enabled",
              &airborne_freeze_suppress_enabled)) {
        return fail(error,
                    "PX4 airborne freeze suppression policy is invalid");
      }
    }
    candidate.airborne_freeze_suppress_enabled =
        airborne_freeze_suppress_enabled;
  }

  *output = std::move(candidate);
  if (error != nullptr)
    error->clear();
  return true;
}

double positionDistanceMeters(const geometry_msgs::Point &left,
                              const geometry_msgs::Point &right) {
  return std::hypot(std::hypot(left.x - right.x, left.y - right.y),
                    left.z - right.z);
}

std::shared_ptr<RobotRuntime>
RobotRuntime::Create(ros::NodeHandle node_handle,
                     const xgc2_ros1_robot_adapter::RobotConfig &config,
                     EnvelopeEmitter emitter, std::string *error) {
  const auto namespace_it =
      config.parameters.find("namespace");
  if (namespace_it == config.parameters.end()) {
    if (error != nullptr) {
      *error = "robot configuration is missing required namespace parameter";
    }
    return nullptr;
  }
  std::string namespace_error;
  if (!validRobotNamespace(namespace_it->second, &namespace_error)) {
    if (error != nullptr) {
      *error = "invalid ROS namespace: " + namespace_error;
    }
    return nullptr;
  }
  std::set<std::string> enabled_channels;
  for (const auto &channel : config.channels) {
    if (channel.enabled) {
      enabled_channels.insert(channel.channel_id);
    }
  }

  std::set<std::string> required_channels = enabled_channels;
  bool expanded = true;
  while (expanded) {
    expanded = false;
    const std::vector<std::string> snapshot(required_channels.begin(),
                                            required_channels.end());
    for (const auto &channel_id : snapshot) {
      contract::ChannelMetadata channel{};
      if (!InstalledContract().channelMetadata(config.profile_id, channel_id, &channel))
        continue;
      for (std::size_t index = 0u; index < channel.observes_count; ++index) {
        if (required_channels.insert(channel.observes[index]).second)
          expanded = true;
      }
    }
  }

  NativeProfileConfig native_profile;
  if (!BuildNativeProfileConfig(config, &native_profile, error))
    return nullptr;
  xgc2_ros1_robot_adapter::PositioningHealthConfig positioning_health_config;
  if (!loadPositioningLivenessConfig(config, &positioning_health_config,
                                     error))
    return nullptr;

  auto runtime = std::shared_ptr<RobotRuntime>(new RobotRuntime(
      std::move(node_handle), config.robot_id, config.profile_id,
      namespace_it->second, std::move(enabled_channels),
      std::move(required_channels), std::move(native_profile),
      positioning_health_config, std::move(emitter)));
  try {
    if (!runtime->install(error)) {
      runtime->Stop();
      return nullptr;
    }
  } catch (...) {
    runtime->Stop();
    throw;
  }
  return runtime;
}

RobotRuntime::RobotRuntime(ros::NodeHandle node_handle, std::string robot_id,
                           std::string profile_id, std::string robot_namespace,
                           std::set<std::string> enabled_channels,
                           std::set<std::string> required_channels,
                           NativeProfileConfig native_profile,
                           xgc2_ros1_robot_adapter::PositioningHealthConfig
                               positioning_health_config,
                           EnvelopeEmitter emitter)
    : node_handle_(std::move(node_handle)), robot_id_(std::move(robot_id)),
      profile_id_(std::move(profile_id)),
      robot_namespace_(cleanTopicPart(robot_namespace)),
      enabled_channels_(std::move(enabled_channels)),
      required_channels_(std::move(required_channels)),
      emitter_(std::move(emitter)),
      offboard_source_timeout_seconds_(
          native_profile.offboard_source_timeout_seconds),
      offboard_minimum_rate_hz_(native_profile.offboard_minimum_rate_hz),
      max_vision_attitude_jump_rad_(
          native_profile.max_vision_attitude_jump_rad),
      positioning_health_(positioning_health_config),
      // The onboard physical vision path feeds projected world ENU to PX4.
      // MAVROS labels its local ENU pose "map". Only ERR uses this frame alias.
      position_error_(native_profile.localization_delay_seconds,
                      profile_id_ == "px4-multirotor.physical.vrpn" &&
                          native_profile.zenoh_localization.enabled &&
                          native_profile.publish_vision),
      pose_endpoint_(std::move(native_profile.pose_endpoint)),
      velocity_endpoint_(std::move(native_profile.velocity_endpoint)),
      imu_endpoint_(std::move(native_profile.imu_endpoint)),
      power_endpoint_(std::move(native_profile.power_endpoint)),
      controller_status_endpoint_(
          std::move(native_profile.controller_status_endpoint)),
      state_endpoint_(std::move(native_profile.state_endpoint)),
      extended_state_endpoint_(
          std::move(native_profile.extended_state_endpoint)),
      estimator_status_endpoint_(
          std::move(native_profile.estimator_status_endpoint)),
      mocap_endpoint_(std::move(native_profile.mocap_endpoint)),
      vision_pose_endpoint_(std::move(native_profile.vision_pose_endpoint)),
      publish_vision_(native_profile.publish_vision),
      airborne_freeze_suppress_enabled_(
          native_profile.airborne_freeze_suppress_enabled),
      airborne_latch_key_(
          buildAirborneFreezeLatchKey(robot_id_, robot_namespace_, profile_id_)),
      mocap_velocity_endpoint_(
          std::move(native_profile.mocap_velocity_endpoint)),
      mocap_acceleration_endpoint_(
          std::move(native_profile.mocap_acceleration_endpoint)),
      canonical_pose_endpoint_(
          std::move(native_profile.canonical_pose_endpoint)),
      canonical_velocity_endpoint_(
          std::move(native_profile.canonical_velocity_endpoint)),
      canonical_acceleration_endpoint_(
          std::move(native_profile.canonical_acceleration_endpoint)),
      local_setpoint_endpoint_(
          std::move(native_profile.local_setpoint_endpoint)),
      attitude_setpoint_endpoint_(
          std::move(native_profile.attitude_setpoint_endpoint)),
      timesync_endpoint_(std::move(native_profile.timesync_endpoint)),
      localization_(native_profile.localization),
      zenoh_localization_(native_profile.zenoh_localization) {
  vision_output_state_ =
      publish_vision_
          ? xgc2_ros1_robot_adapter::VisionOutputState::kUnobserved
          : xgc2_ros1_robot_adapter::VisionOutputState::kDisabled;
  if (restorePersistedAirborneLatchLocked()) {
    ROS_WARN("[%s] Restored persisted airborne mocap rejection latch "
             "(pos_jump=%.3fm, att_jump=%.3frad); canonical pose and "
             "vision_pose remain latched off until connected disarm",
             robot_id_.c_str(), airborne_latch_pos_jump_m_,
             airborne_latch_att_jump_rad_);
  }
}

RobotRuntime::~RobotRuntime() { Stop(); }

void RobotRuntime::Activate() noexcept {}

void RobotRuntime::Deactivate() noexcept {}

RobotRuntime::CallbackGuard::CallbackGuard(RobotRuntime *runtime)
    : runtime_(runtime),
      active_(runtime_ != nullptr && runtime_->beginCallback(&epoch_)) {}

RobotRuntime::CallbackGuard::~CallbackGuard() {
  if (active_)
    runtime_->endCallback(epoch_);
}

bool RobotRuntime::beginCallback(std::size_t *epoch) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopping_)
    return false;
  *epoch = callback_epoch_;
  ++active_callback_epochs_[*epoch];
  ++active_callbacks_;
  return true;
}

void RobotRuntime::endCallback(std::size_t epoch) {
  std::lock_guard<std::mutex> lock(mutex_);
  --active_callback_epochs_[epoch];
  if (active_callbacks_ > 0)
    --active_callbacks_;
  if (active_callback_epochs_[epoch] == 0)
    callbacks_idle_.notify_all();
}

RobotRuntime::StatusUpdateGuard::StatusUpdateGuard(RobotRuntime *runtime)
    : runtime_(runtime), active_(runtime_ != nullptr && runtime_->beginStatusUpdate()) {}

RobotRuntime::StatusUpdateGuard::~StatusUpdateGuard() {
  if (active_) runtime_->endStatusUpdate();
}

bool RobotRuntime::beginStatusUpdate() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopping_) return false;
  ++active_status_updates_;
  return true;
}

void RobotRuntime::endStatusUpdate() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (--active_status_updates_ == 0) callbacks_idle_.notify_all();
}

void RobotRuntime::Stop() {
  Deactivate();
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (stopping_) {
      callbacks_idle_.wait(lock, [this] { return stop_complete_; });
      return;
    }
    stopping_ = true;
  }

  // Subscriber::shutdown may wait for callbacks; never hold mutex_ here.
  // A concurrent demand update must finish installing/retiring its sources
  // before Stop takes ownership of the subscribers.
  {
    std::lock_guard<std::mutex> status_update(status_update_mutex_);
    pose_subscriber_.shutdown();
    mocap_subscriber_.shutdown();
    mocap_velocity_subscriber_.shutdown();
    mocap_acceleration_subscriber_.shutdown();
    velocity_subscriber_.shutdown();
    imu_subscriber_.shutdown();
    power_subscriber_.shutdown();
    controller_status_subscriber_.shutdown();
    state_subscriber_.shutdown();
    extended_state_subscriber_.shutdown();
    estimator_status_subscriber_.shutdown();
    local_setpoint_subscriber_.shutdown();
    attitude_setpoint_subscriber_.shutdown();
    timesync_subscriber_.shutdown();
  }
  if (zenoh_input_)
    zenoh_input_->Stop();

  {
    std::unique_lock<std::mutex> lock(mutex_);
    callbacks_idle_.wait(lock, [this] { return active_callbacks_ == 0 && active_status_updates_ == 0; });
  }
  canonical_pose_publisher_.shutdown();
  canonical_velocity_publisher_.shutdown();
  canonical_acceleration_publisher_.shutdown();
  vision_pose_publisher_.shutdown();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    resetArmedAndFreezeStateLocked();
    stop_complete_ = true;
  }
  callbacks_idle_.notify_all();
}

bool RobotRuntime::channelEnabled(const std::string &channel_id) const {
  return enabled_channels_.count(channel_id) != 0;
}

bool RobotRuntime::channelRequired(const std::string &channel_id) const {
  return required_channels_.count(channel_id) != 0;
}

bool RobotRuntime::install(std::string *error) {
  if (!InstalledContract().profileDigest(profile_id_)) {
    if (error != nullptr) {
      *error = "unsupported profile: " + profile_id_;
    }
    return false;
  }
  bool restored_latch = false;
  double restored_pos_jump_m = 0.0;
  double restored_att_jump_rad = 0.0;
  {
    // Build all tracking state before any subscriber callback can observe it.
    // Shared ROS callbacks may start as soon as the first subscription is
    // registered, so installation holds the same mutex used by callbacks.
    std::lock_guard<std::mutex> lock(mutex_);
    resetArmedAndFreezeStateLocked();
    restored_latch = restorePersistedAirborneLatchLocked();
    restored_pos_jump_m = airborne_latch_pos_jump_m_;
    restored_att_jump_rad = airborne_latch_att_jump_rad_;
    if (!installPx4(error))
      return false;
  }
  if (restored_latch) {
    ROS_WARN("[%s] Active airborne mocap rejection latch preserved across "
             "runtime install (pos_jump=%.3fm, att_jump=%.3frad); waiting for "
             "connected disarm",
             robot_id_.c_str(), restored_pos_jump_m, restored_att_jump_rad);
  }
  if (zenoh_localization_.enabled && !installZenohLocalization(error))
    return false;

  ROS_INFO_STREAM("XGC Robot Adapter robot="
                  << robot_id_ << " profile=" << profile_id_ << " namespace=/"
                  << robot_namespace_);
  return true;
}

bool RobotRuntime::installZenohLocalization(std::string *error) {
  xgc2_ros1_robot_adapter::ZenohLocalizationBinding binding;
  binding.endpoint = zenoh_localization_.endpoint;
  binding.source = zenoh_localization_.source;
  binding.tracker = zenoh_localization_.tracker;
  binding.sensor = zenoh_localization_.sensor;
  const std::weak_ptr<RobotRuntime> weak_self = shared_from_this();
  xgc2_ros1_robot_adapter::ZenohLocalizationInput::Callbacks callbacks;
  if (channelRequired("state.mocap.pose")) {
    callbacks.pose = [weak_self](
                         const xgc2_ros1_robot_adapter::ZenohPoseSample &sample) {
      if (const auto self = weak_self.lock())
        self->zenohPoseCallback(sample);
    };
  }
  // Never subscribe to VRPN velocity or acceleration over Wi-Fi on physical aircraft:
  // only pose is forwarded over Zenoh to protect 5 GHz flight airtime.
  const bool allow_zenoh_derivatives =
      profile_id_ != "px4-multirotor.physical.vrpn";
  if (allow_zenoh_derivatives &&
      (channelRequired("state.mocap.velocity") ||
       channelRequired("state.mocap.speed"))) {
    callbacks.velocity = [weak_self](
                             const xgc2_ros1_robot_adapter::ZenohVelocitySample &sample) {
      if (const auto self = weak_self.lock())
        self->zenohVelocityCallback(sample);
    };
  }
  if (allow_zenoh_derivatives && channelRequired("state.mocap.acceleration")) {
    callbacks.acceleration = [weak_self](
                                 const xgc2_ros1_robot_adapter::ZenohAccelerationSample &sample) {
      if (const auto self = weak_self.lock())
        self->zenohAccelerationCallback(sample);
    };
  }
  if (!callbacks.pose && !callbacks.velocity && !callbacks.acceleration)
    return true;
  auto input = xgc2_ros1_robot_adapter::ZenohLocalizationInput::Open(
      binding, std::move(callbacks), error);
  if (!input)
    return false;
  zenoh_input_ = std::move(input);
  return true;
}

bool RobotRuntime::installPx4(std::string *error) {
  const std::weak_ptr<RobotRuntime> weak_self = shared_from_this();
  if (!canonical_pose_endpoint_.empty()) {
    canonical_pose_publisher_ =
        node_handle_.advertise<geometry_msgs::PoseStamped>(canonical_pose_endpoint_, 20, false);
    canonical_velocity_publisher_ =
        node_handle_.advertise<geometry_msgs::TwistStamped>(canonical_velocity_endpoint_, 20, false);
    canonical_acceleration_publisher_ =
        node_handle_.advertise<geometry_msgs::AccelStamped>(canonical_acceleration_endpoint_, 20, false);
    if (!requireRosRegistration(canonical_pose_publisher_, canonical_pose_endpoint_, error) ||
        !requireRosRegistration(canonical_velocity_publisher_, canonical_velocity_endpoint_, error) ||
        !requireRosRegistration(canonical_acceleration_publisher_, canonical_acceleration_endpoint_, error))
      return false;
  }
  if (publish_vision_) {
    vision_pose_publisher_ =
        node_handle_.advertise<geometry_msgs::PoseStamped>(vision_pose_endpoint_, 20, false);
    if (!requireRosRegistration(vision_pose_publisher_, vision_pose_endpoint_, error))
      return false;
  }
  if (channelRequired("state.localization.error")) {
    ensureSourceLocked(
        "state.localization.error",
        channelStaleAfterSeconds(profile_id_, "state.localization.error"));
  }
  if (channelRequired("state.pose")) {
    ensureSourceLocked("state.pose",
                       channelStaleAfterSeconds(profile_id_, "state.pose"));
    pose_subscriber_ = node_handle_.subscribe<geometry_msgs::PoseStamped>(
        pose_endpoint_, 20,
        [weak_self](const geometry_msgs::PoseStamped::ConstPtr &message) {
          if (const auto self = weak_self.lock())
            self->px4PoseCallback(message);
        }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
    if (!requireRosRegistration(pose_subscriber_, pose_endpoint_, error))
      return false;
  }
  if (channelRequired("state.mocap.pose")) {
    ensureSourceLocked(
        "state.mocap.pose",
        channelStaleAfterSeconds(profile_id_, "state.mocap.pose"));
    if (!zenoh_localization_.enabled) {
      mocap_subscriber_ = node_handle_.subscribe<geometry_msgs::PoseStamped>(
          mocap_endpoint_, 1,
          [weak_self](const geometry_msgs::PoseStamped::ConstPtr &message) {
            if (const auto self = weak_self.lock())
              self->mocapPoseCallback(message);
          }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
      if (!requireRosRegistration(mocap_subscriber_, mocap_endpoint_, error))
        return false;
    }
  }
  if (publish_vision_ && channelRequired("state.vision.pose")) {
    ensureSourceLocked(
        "state.vision.pose",
        channelStaleAfterSeconds(profile_id_, "state.vision.pose"));
  }
  if (channelRequired("state.mocap.velocity") ||
      channelRequired("state.mocap.speed")) {
    if (channelRequired("state.mocap.velocity")) {
      ensureSourceLocked(
          "state.mocap.velocity",
          channelStaleAfterSeconds(profile_id_, "state.mocap.velocity"));
    }
    if (channelRequired("state.mocap.speed")) {
      ensureSourceLocked(
          "state.mocap.speed",
          channelStaleAfterSeconds(profile_id_, "state.mocap.speed"));
    }
    if (!zenoh_localization_.enabled) {
      mocap_velocity_subscriber_ =
          node_handle_.subscribe<geometry_msgs::TwistStamped>(
              mocap_velocity_endpoint_, 20,
              [weak_self](const geometry_msgs::TwistStamped::ConstPtr &message) {
                if (const auto self = weak_self.lock())
                  self->mocapVelocityCallback(message);
              }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
      if (!requireRosRegistration(mocap_velocity_subscriber_,
                                  mocap_velocity_endpoint_, error))
        return false;
    }
  }
  if (channelRequired("state.mocap.acceleration")) {
    ensureSourceLocked(
        "state.mocap.acceleration",
        channelStaleAfterSeconds(profile_id_, "state.mocap.acceleration"));
    if (!zenoh_localization_.enabled) {
      mocap_acceleration_subscriber_ =
          node_handle_.subscribe<geometry_msgs::TwistStamped>(
              mocap_acceleration_endpoint_, 20,
              [weak_self](const geometry_msgs::TwistStamped::ConstPtr &message) {
                if (const auto self = weak_self.lock())
                  self->mocapAccelerationCallback(
                      geometry_msgs::AccelStamped::Ptr(new geometry_msgs::AccelStamped(
                          xgc2_ros1_robot_adapter::projectVrpnAcceleration(*message))));
              }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
      if (!requireRosRegistration(mocap_acceleration_subscriber_,
                                  mocap_acceleration_endpoint_, error))
        return false;
    }
  }
  if (channelRequired("state.velocity")) {
    ensureSourceLocked("state.velocity",
                       channelStaleAfterSeconds(profile_id_, "state.velocity"));
  }
  if (channelRequired("state.imu")) {
    ensureSourceLocked("state.imu",
                       channelStaleAfterSeconds(profile_id_, "state.imu"));
  }
  if (channelRequired("state.power")) {
    ensureSourceLocked("state.power",
                       channelStaleAfterSeconds(profile_id_, "state.power"));
  }
  if (channelRequired("state.controller")) {
    ensureSourceLocked(
        "state.controller",
        channelStaleAfterSeconds(profile_id_, "state.controller"));
  }
  if (channelRequired("state.health")) {
    ensureSourceLocked("state.health",
                       channelStaleAfterSeconds(profile_id_, "state.health"));
  }
  if (channelRequired("state.flight")) {
    ensureSourceLocked("state.flight",
                       channelStaleAfterSeconds(profile_id_, "state.flight"));
  }
  if (channelRequired("state.health") || channelRequired("state.flight")) {
    state_subscriber_ = node_handle_.subscribe<mavros_msgs::State>(
        state_endpoint_, 10,
        [weak_self](const mavros_msgs::State::ConstPtr &message) {
          if (const auto self = weak_self.lock())
            self->mavrosStateCallback(message);
        }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
    if (!requireRosRegistration(state_subscriber_, state_endpoint_, error))
      return false;
    extended_state_subscriber_ =
        node_handle_.subscribe<mavros_msgs::ExtendedState>(
            extended_state_endpoint_, 10,
            [weak_self](const mavros_msgs::ExtendedState::ConstPtr &message) {
              if (const auto self = weak_self.lock())
                self->mavrosExtendedStateCallback(message);
            }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
    if (!requireRosRegistration(extended_state_subscriber_,
                                extended_state_endpoint_, error))
      return false;
    if (!estimator_status_endpoint_.empty()) {
      estimator_status_subscriber_ =
          node_handle_.subscribe<mavros_msgs::EstimatorStatus>(
              estimator_status_endpoint_, 10,
              [weak_self](const mavros_msgs::EstimatorStatus::ConstPtr &message) {
                if (const auto self = weak_self.lock())
                  self->mavrosEstimatorStatusCallback(message);
              }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
      if (!requireRosRegistration(estimator_status_subscriber_,
                                  estimator_status_endpoint_, error))
        return false;
    }
  }
  if (channelRequired("setpoint.local")) {
    ensureSourceLocked("setpoint.local",
                       channelStaleAfterSeconds(profile_id_, "setpoint.local"));
  }
  if (channelRequired("setpoint.attitude")) {
    ensureSourceLocked(
        "setpoint.attitude",
        channelStaleAfterSeconds(profile_id_, "setpoint.attitude"));
  }
  if (channelRequired("diagnostic.fcu-link")) {
    ensureSourceLocked(
        "diagnostic.fcu-link",
        channelStaleAfterSeconds(profile_id_, "diagnostic.fcu-link"));
  }
  if (channelRequired("diagnostic.offboard-input")) {
    ensureSourceLocked(
        "diagnostic.offboard-input",
        channelStaleAfterSeconds(profile_id_, "diagnostic.offboard-input"));
  }
  optional_sources_installed_ = true;
  return true;
}

bool RobotRuntime::shouldEmitLocked(const std::string &channel_id,
                                    SteadyTimePoint now) {
  if (!status_demand_.count(channel_id) ||
      (!forced_channel_.empty() && forced_channel_ != channel_id))
    return false;
  contract::ChannelMetadata metadata;
  if (!InstalledContract().channelMetadata(profile_id_, channel_id, &metadata) ||
      metadata.output_rate_hz <= 0.0) {
    return false;
  }
  auto &last = last_output_[channel_id];
  if (forced_channel_.empty() && last != SteadyTimePoint{} && now >= last &&
      std::chrono::duration<double>(now - last).count() <
          (1.0 / metadata.output_rate_hz)) {
    return false;
  }
  last = now;
  return true;
}

xgc::robot::v1::RobotMessage
RobotRuntime::makeEnvelopeLocked(const std::string &channel_id,
                                 const ros::Time &source_stamp,
                                 const google::protobuf::Message &payload,
                                 const xgc::v1::TimePoint *source_time) {
  auto cached = message_schemas_.find(channel_id);
  if (cached == message_schemas_.end()) {
    contract::ChannelMetadata channel;
    if (!InstalledContract().channelMetadata(profile_id_, channel_id, &channel) ||
        channel.output_message_id == 0u) {
      throw std::logic_error(
          "channel output is absent from generated XGC2 contract metadata");
    }
    contract::MessageMetadata metadata;
    if (!InstalledContract().messageMetadata(channel.output_message_id, &metadata)) {
      throw std::logic_error(
          "message ID is absent from generated XGC2 contract metadata");
    }
    xgc2_ros1_robot_adapter::MessageSchema schema;
    schema.message_id = channel.output_message_id;
    schema.type_name = metadata.type_name;
    schema.version = metadata.version;
    schema.fingerprint = metadata.fingerprint;

    cached = message_schemas_.emplace(channel_id, std::move(schema)).first;
  }
  const auto &schema = cached->second;

  xgc2_ros1_robot_adapter::RobotMessageContext context;
  context.robot_id = robot_id_;
  context.channel_id = channel_id;
  context.sequence = ++sequences_[channel_id];
  if (source_time != nullptr) {
    context.has_source_time = true;
    context.source_time_nanos = source_time->nanoseconds();
    context.source_clock_domain = source_time->clock_domain();
  } else if (!source_stamp.isZero()) {
    context.has_source_time = true;
    context.source_time_nanos =
        static_cast<std::int64_t>(source_stamp.toNSec());
    context.source_clock_domain = ros::Time::isSimTime()
                                      ? xgc::v1::CLOCK_DOMAIN_SIMULATION
                                      : xgc::v1::CLOCK_DOMAIN_NATIVE;
  }
    ros::WallTime observed = ros::WallTime::now();
  if (!forced_channel_.empty() && channel_id != "state.health" &&
      channel_id != "state.flight" && channel_id != "diagnostic.offboard-input" &&
      channel_id != "diagnostic.stream-health") {
    const auto source = sources_.find(channel_id);
    if (source != sources_.end() && !source->second.last_observed_wall.isZero())
      observed = source->second.last_observed_wall;
  }
  context.observed_unix_nanos = static_cast<std::int64_t>(observed.toNSec());

  xgc::robot::v1::RobotMessage envelope;
  std::string error;
  if (!xgc2_ros1_robot_adapter::EncodeRobotMessage(context, schema, payload,
                                                  &envelope, &error)) {
    throw std::runtime_error("failed to build robot telemetry item: " + error);
  }
  return envelope;
}

void RobotRuntime::emit(std::vector<xgc::robot::v1::RobotMessage> messages) {
  for (auto &message : messages) emitter_(std::move(message));
}

void RobotRuntime::ensureSourceLocked(const std::string &channel_id,
                                      double stale_after_seconds) {
  if (stale_after_seconds <= 0.0)
    throw std::logic_error("semantic source freshness must be positive");
  auto &source = sources_[channel_id];
  source.stale_after_seconds = stale_after_seconds;
}

void RobotRuntime::recordSourceLocked(const std::string &channel_id,
                                      SteadyTimePoint now) {
  auto source_it = sources_.find(channel_id);
  if (source_it == sources_.end())
    throw std::logic_error("semantic source was not installed: " + channel_id);
  auto &source = source_it->second;
  if (source.window_started == SteadyTimePoint{})
    source.window_started = now;
  if (source.last_seen != SteadyTimePoint{} && now > source.last_seen) {
    const double instantaneous_rate =
        1.0 / std::chrono::duration<double>(now - source.last_seen).count();
    source.source_rate_hz =
        source.source_rate_hz <= 0.0
            ? instantaneous_rate
            : 0.8 * source.source_rate_hz + 0.2 * instantaneous_rate;
  }
  source.last_seen = now;
  source.last_observed_wall = ros::WallTime::now();
  ++source.source_samples;
}

void RobotRuntime::recordStateSourceLocked(const std::string &channel_id,
                                           bool count_sample) {
  auto source_it = sources_.find(channel_id);
  if (source_it == sources_.end())
    throw std::logic_error("PX4 state source was not installed: " + channel_id);
  auto &source = source_it->second;
  if (source.window_started == SteadyTimePoint{}) {
    source.window_started = mavros_state_last_seen_ != SteadyTimePoint{}
                                ? mavros_state_last_seen_
                                : mavros_extended_state_last_seen_;
  }
  if (count_sample)
    ++source.source_samples;
  if (mavros_state_last_seen_ == SteadyTimePoint{}) {
    return;
  }
  const SteadyTimePoint complete_input_time = mavros_state_last_seen_;
  if (source.last_seen != SteadyTimePoint{} &&
      complete_input_time > source.last_seen) {
    const double instantaneous_rate =
        1.0 / std::chrono::duration<double>(complete_input_time -
                                            source.last_seen)
                  .count();
    source.source_rate_hz =
        source.source_rate_hz <= 0.0
            ? instantaneous_rate
            : 0.8 * source.source_rate_hz + 0.2 * instantaneous_rate;
  }
  if (source.last_seen != complete_input_time) {
    source.last_seen = complete_input_time;
    source.last_observed_wall = ros::WallTime::now();
  }
}

void RobotRuntime::recordOutputLocked(const std::string &channel_id) {
  auto source_it = sources_.find(channel_id);
  if (source_it == sources_.end())
    throw std::logic_error("semantic source was not installed: " + channel_id);
  ++source_it->second.output_samples;
}

void RobotRuntime::emitPositionErrorLocked(
    const ros::Time &, SteadyTimePoint now,
    std::vector<xgc::robot::v1::RobotMessage> *messages) {
  static const std::string localization_error_channel = "state.localization.error";
  const auto &result = position_error_.latest();
  if (!result || messages == nullptr)
    return;
  if (channelRequired(localization_error_channel))
    recordSourceLocked(localization_error_channel, now);
  if (!channelEnabled(localization_error_channel) ||
      !status_demand_.count(localization_error_channel))
    return;
  if (shouldEmitLocked(localization_error_channel, now)) {
    xgc::semantic::common::v1::DistanceEstimate payload;
    payload.set_frame_id(result->frame);
    payload.set_meters(result->meters);
    messages->push_back(makeEnvelopeLocked(localization_error_channel,
                                           result->stamp, payload));
    recordOutputLocked(localization_error_channel);
  } else {
    ++sources_[localization_error_channel].dropped_samples;
  }
}

void RobotRuntime::setPositioningHealthLocked(
    SteadyTimePoint  /*now*/,
    xgc::semantic::common::v1::VehicleHealth *payload) const {
  if (payload == nullptr)
    return;
  const auto result = positioning_health_.evaluate(
      xgc2_ros1_robot_adapter::monotonicPositioningNowSeconds());
  auto *positioning = payload->mutable_positioning();
  using Health = xgc::semantic::common::v1::PositioningHealth;
  using Reason = xgc2_ros1_robot_adapter::PositioningHealthReason;
  using State = xgc2_ros1_robot_adapter::PositioningHealthState;
  switch (result.state) {
  case State::kActive:
    positioning->set_state(Health::POSITIONING_STATE_ACTIVE);
    break;
  case State::kFrozen:
    positioning->set_state(Health::POSITIONING_STATE_FROZEN);
    addFault(payload, "mocap.position.frozen",
             "VRPN is publishing a repeated frozen pose", 2);
    break;
  case State::kTimedOut:
    positioning->set_state(Health::POSITIONING_STATE_TIMED_OUT);
    addFault(payload, "mocap.position.timeout",
             "VRPN pose exceeded the freshness boundary", 2);
    break;
  default:
    positioning->set_state(Health::POSITIONING_STATE_UNSPECIFIED);
    break;
  }
  switch (result.reason) {
  case Reason::kWindowVariationObserved:
    positioning->set_reason(
        Health::POSITIONING_REASON_WINDOW_VARIATION_OBSERVED);
    break;
  case Reason::kRepeatFrameWindowFrozen:
    positioning->set_reason(
        Health::POSITIONING_REASON_REPEAT_FRAME_WINDOW_FROZEN);
    break;
  case Reason::kVrpnTimeout:
    positioning->set_reason(Health::POSITIONING_REASON_VRPN_TIMEOUT);
    break;
  default:
    positioning->set_reason(Health::POSITIONING_REASON_UNSPECIFIED);
    break;
  }
  positioning->set_observed_age_ms(result.observed_age_ms);
  positioning->set_window_spread_m(result.comparison_metric_m);
  positioning->set_sample_count(
      static_cast<std::uint32_t>(result.sample_count));
}

bool RobotRuntime::sourceFreshLocked(const std::string &channel_id,
                                     SteadyTimePoint now) const {
  const auto it = sources_.find(channel_id);
  return it != sources_.end() &&
         sourceIsFresh(it->second.last_seen, now,
                       it->second.stale_after_seconds);
}

std::uint64_t
RobotRuntime::sourceAgeMillisLocked(const std::string &channel_id,
                                    SteadyTimePoint now) const {
  const auto it = sources_.find(channel_id);
  if (it == sources_.end() || it->second.last_seen == SteadyTimePoint{} ||
      now < it->second.last_seen) {
    return 0;
  }
  const double milliseconds =
      std::chrono::duration<double, std::milli>(now - it->second.last_seen)
          .count();
  return static_cast<std::uint64_t>(std::max(0.0, milliseconds));
}

const geometry_msgs::Quaternion *
RobotRuntime::onlineFcOrientationLocked(SteadyTimePoint now,
                                        bool fc_online) const {
  if (!fc_online || !latest_pose_) {
    return nullptr;
  }
  const auto source_it = sources_.find("state.pose");
  if (source_it == sources_.end() ||
      !sourceIsFresh(source_it->second.last_seen, now,
                     source_it->second.stale_after_seconds)) {
    return nullptr;
  }
  const auto &orientation = latest_pose_->pose.orientation;
  const double norm = std::hypot(std::hypot(orientation.x, orientation.y),
                                 std::hypot(orientation.z, orientation.w));
  if (!std::isfinite(orientation.x) || !std::isfinite(orientation.y) ||
      !std::isfinite(orientation.z) || !std::isfinite(orientation.w) ||
      !std::isfinite(norm) || norm <= 1e-6) {
    return nullptr;
  }
  return &orientation;
}

void RobotRuntime::px4PoseCallback(
    const geometry_msgs::PoseStamped::ConstPtr &message) {
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> output;
  const SteadyTimePoint now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recordSourceLocked("state.pose", now);
    const bool bounded_frame = message->header.frame_id.size() <=
                               xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes;
    if (channelEnabled("state.pose") && bounded_frame)
      latest_pose_ = message;
    else
      latest_pose_.reset();
    if (latest_pose_ && channelEnabled("state.pose") && shouldEmitLocked("state.pose", now)) {
      xgc::semantic::common::v1::PoseEstimate payload;
      payload.set_frame_id(message->header.frame_id);
      copyVector(message->pose.position, payload.mutable_position());
      copyQuaternion(message->pose.orientation, payload.mutable_orientation());
      output.push_back(
          makeEnvelopeLocked("state.pose", message->header.stamp, payload));
      recordOutputLocked("state.pose");
    } else if (status_demand_.count("state.pose") && channelEnabled("state.pose")) {
      ++sources_["state.pose"].dropped_samples;
    }
    if (!bounded_frame) position_error_.clear();
    else if (position_error_.local(*message))
      emitPositionErrorLocked(message->header.stamp, now, &output);
  }
  emit(std::move(output));
}

void RobotRuntime::zenohPoseCallback(
    const xgc2_ros1_robot_adapter::ZenohPoseSample &sample) {
  geometry_msgs::PoseStamped::Ptr message(new geometry_msgs::PoseStamped);
  message->header.stamp = ros::Time::now();
  message->header.frame_id = zenoh_localization_.frame_id;
  message->pose.position.x = sample.position[0];
  message->pose.position.y = sample.position[1];
  message->pose.position.z = sample.position[2];
  message->pose.orientation.x = sample.orientation[0];
  message->pose.orientation.y = sample.orientation[1];
  message->pose.orientation.z = sample.orientation[2];
  message->pose.orientation.w = sample.orientation[3];
  xgc::v1::TimePoint report_time;
  report_time.set_nanoseconds(sample.report_time_nanos);
  report_time.set_clock_domain(
      static_cast<xgc::v1::ClockDomain>(sample.clock_domain));
  mocapPoseCallback(message, &report_time);
}

void RobotRuntime::zenohVelocityCallback(
    const xgc2_ros1_robot_adapter::ZenohVelocitySample &sample) {
  double angular[3] = {0.0, 0.0, 0.0};
  const bool angular_valid = xgc2_ros1_robot_adapter::zenohAngularRate(
      sample.rotation, sample.interval_seconds, angular);
  geometry_msgs::TwistStamped::Ptr message(new geometry_msgs::TwistStamped);
  message->header.stamp = ros::Time::now();
  message->header.frame_id = zenoh_localization_.frame_id;
  message->twist.linear.x = sample.linear[0];
  message->twist.linear.y = sample.linear[1];
  message->twist.linear.z = sample.linear[2];
  message->twist.angular.x = angular[0];
  message->twist.angular.y = angular[1];
  message->twist.angular.z = angular[2];
  xgc::v1::TimePoint report_time;
  report_time.set_nanoseconds(sample.report_time_nanos);
  report_time.set_clock_domain(
      static_cast<xgc::v1::ClockDomain>(sample.clock_domain));
  mocapVelocityCallback(message, &report_time, angular_valid);
}

void RobotRuntime::zenohAccelerationCallback(
    const xgc2_ros1_robot_adapter::ZenohAccelerationSample &sample) {
  double angular[3];
  if (!xgc2_ros1_robot_adapter::zenohAngularRate(
          sample.rotation, sample.interval_seconds, angular))
    return;
  geometry_msgs::AccelStamped::Ptr message(new geometry_msgs::AccelStamped);
  message->header.stamp = ros::Time::now();
  message->header.frame_id = zenoh_localization_.frame_id;
  message->accel.linear.x = sample.linear[0];
  message->accel.linear.y = sample.linear[1];
  message->accel.linear.z = sample.linear[2];
  message->accel.angular.x = angular[0];
  message->accel.angular.y = angular[1];
  message->accel.angular.z = angular[2];
  xgc::v1::TimePoint report_time;
  report_time.set_nanoseconds(sample.report_time_nanos);
  report_time.set_clock_domain(
      static_cast<xgc::v1::ClockDomain>(sample.clock_domain));
  mocapAccelerationCallback(message, &report_time);
}

void RobotRuntime::resetAirborneRepeatAccumulatorLocked() {
  airborne_repeat_count_ = 0u;
  airborne_repeat_first_steady_ = SteadyTimePoint{};
  airborne_repeat_ref_ = geometry_msgs::PoseStamped{};
}

void RobotRuntime::resetAirborneRecoveryAccumulatorLocked() {
  airborne_recovery_count_ = 0u;
  has_airborne_recovery_prev_pose_ = false;
  airborne_recovery_prev_pose_ = geometry_msgs::PoseStamped{};
}

void RobotRuntime::resetAirborneFreezeStateLocked() {
  airborne_freeze_state_ = AirborneFreezeState::kPassThrough;
  suppressed_anchor_pose_ = geometry_msgs::PoseStamped{};
  airborne_latch_pos_jump_m_ = 0.0;
  airborne_latch_att_jump_rad_ = 0.0;
  resetAirborneRepeatAccumulatorLocked();
  resetAirborneRecoveryAccumulatorLocked();
}

void RobotRuntime::resetArmedAndFreezeStateLocked() {
  has_armed_since_ = false;
  armed_since_ = SteadyTimePoint{};
  resetAirborneFreezeStateLocked();
}

bool RobotRuntime::latchAirborneFreezeLocked(double pos_jump_m,
                                             double att_jump_rad) {
  airborne_freeze_state_ = AirborneFreezeState::kLatchedUntilDisarm;
  airborne_latch_pos_jump_m_ = pos_jump_m;
  airborne_latch_att_jump_rad_ = att_jump_rad;
  resetAirborneRepeatAccumulatorLocked();
  resetAirborneRecoveryAccumulatorLocked();
  if (!airborne_freeze_suppress_enabled_) {
    return true;
  }
  return storePersistedAirborneLatch(airborne_latch_key_,
                                     {pos_jump_m, att_jump_rad});
}

bool RobotRuntime::restorePersistedAirborneLatchLocked() {
  if (!airborne_freeze_suppress_enabled_) {
    return false;
  }
  PersistedAirborneLatch persisted;
  if (!loadPersistedAirborneLatch(airborne_latch_key_, &persisted)) {
    return false;
  }
  airborne_freeze_state_ = AirborneFreezeState::kLatchedUntilDisarm;
  airborne_latch_pos_jump_m_ = persisted.pos_jump_m;
  airborne_latch_att_jump_rad_ = persisted.att_jump_rad;
  resetAirborneRepeatAccumulatorLocked();
  resetAirborneRecoveryAccumulatorLocked();
  return true;
}

void RobotRuntime::clearPersistedAirborneLatchLocked() {
  if (!airborne_freeze_suppress_enabled_) {
    return;
  }
  erasePersistedAirborneLatch(airborne_latch_key_);
}

void RobotRuntime::setAirborneFreezeLatchDirectoryForTest(
    const std::string &directory) {
  auto &registry = airborneFreezeLatchRegistry();
  std::lock_guard<std::mutex> lock(registry.mutex);
  registry.directory_override = directory;
}

void RobotRuntime::clearInMemoryAirborneFreezeLatchesForTest() {
  auto &registry = airborneFreezeLatchRegistry();
  std::lock_guard<std::mutex> lock(registry.mutex);
  registry.entries.clear();
}

std::string RobotRuntime::airborneFreezeLatchFilePathForTest(
    const std::string &robot_id, const std::string &robot_namespace,
    const std::string &profile_id) {
  auto &registry = airborneFreezeLatchRegistry();
  std::lock_guard<std::mutex> lock(registry.mutex);
  return latchFilePathLocked(
      registry,
      buildAirborneFreezeLatchKey(robot_id, robot_namespace, profile_id));
}

void RobotRuntime::mocapPoseCallback(
    const geometry_msgs::PoseStamped::ConstPtr &message,
    const xgc::v1::TimePoint *source_time) {
  mocapPoseCallbackAt(message, source_time, std::chrono::steady_clock::now(),
                      xgc2_ros1_robot_adapter::monotonicPositioningNowSeconds());
}

void RobotRuntime::mocapPoseCallbackAt(
    const geometry_msgs::PoseStamped::ConstPtr &message,
    const xgc::v1::TimePoint *source_time, SteadyTimePoint now,
    double steady_now_s) {
  static const std::string state_mocap_pose_channel = "state.mocap.pose";
  static const std::string state_vision_pose_channel = "state.vision.pose";
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> output;
  geometry_msgs::PoseStamped projected;
  geometry_msgs::PoseStamped vision_payload;
  bool publish_canonical = false;
  bool publish_vision = false;
  bool log_enter_suppressed = false;
  std::size_t log_repeat_count = 0u;
  double log_repeat_duration_s = 0.0;
  bool log_smooth_recovery = false;
  bool log_latch_jump = false;
  bool log_latch_persist_failed = false;
  double log_pos_jump_m = 0.0;
  double log_att_jump_rad = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recordSourceLocked(state_mocap_pose_channel, now);
    if (!xgc2_ros1_robot_adapter::projectLocalizationPose(
            *message, localization_, &projected)) {
      latest_mocap_pose_.reset();
      has_mocap_pose_source_time_ = false;
      has_projected_mocap_pose_ = false;
      has_mocap_pose_observation_ = true;
      latest_mocap_pose_invalid_ = true;
      ++invalid_mocap_pose_count_;
      last_mocap_pose_rx_steady_s_ = steady_now_s;
      position_error_.clear();
      ++sources_[state_mocap_pose_channel].dropped_samples;
      if (airborne_freeze_state_ == AirborneFreezeState::kPassThrough) {
        resetAirborneRepeatAccumulatorLocked();
        has_vision_pose_ = false;
        has_vision_source_time_ = false;
        if (publish_vision_) {
          const double nan = std::numeric_limits<double>::quiet_NaN();
          vision_payload.header.stamp = message->header.stamp;
          if (message->header.frame_id.size() <=
              xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes) {
            vision_payload.header.frame_id = message->header.frame_id;
          } else {
            vision_payload.header.frame_id = message->header.frame_id.substr(
                0u, xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes);
          }
          vision_payload.pose.position.x = nan;
          vision_payload.pose.position.y = nan;
          vision_payload.pose.position.z = nan;
          vision_payload.pose.orientation.x = nan;
          vision_payload.pose.orientation.y = nan;
          vision_payload.pose.orientation.z = nan;
          vision_payload.pose.orientation.w = nan;
          publish_vision = true;
          vision_output_state_ =
              xgc2_ros1_robot_adapter::VisionOutputState::kPublishingInvalid;
          if (channelRequired(state_vision_pose_channel)) {
            recordSourceLocked(state_vision_pose_channel, now);
          }
          if (channelEnabled(state_vision_pose_channel) &&
              status_demand_.count(state_vision_pose_channel)) {
            ++sources_[state_vision_pose_channel].dropped_samples;
          }
        }
      } else {
        if (airborne_freeze_state_ == AirborneFreezeState::kSuppressedFrozen &&
            airborne_recovery_count_ > 0u) {
          const double inf = std::numeric_limits<double>::infinity();
          log_latch_persist_failed = !latchAirborneFreezeLocked(inf, inf);
          log_latch_jump = true;
          log_pos_jump_m = inf;
          log_att_jump_rad = inf;
        }
        if (publish_vision_) {
          // Keep active freeze suppression or recovery-jump latch intact and
          // maintain silent EKF blackout without refreshing state.vision.pose.
          vision_output_state_ =
              xgc2_ros1_robot_adapter::VisionOutputState::kUnobserved;
        }
      }
    } else {
      const auto prior_positioning = positioning_health_.evaluate(steady_now_s);
      if (has_mocap_pose_observation_ &&
          prior_positioning.state ==
              xgc2_ros1_robot_adapter::PositioningHealthState::kTimedOut) {
        ++timeout_transition_count_;
      }
      latest_projected_mocap_pose_ = projected;
      has_projected_mocap_pose_ = true;
      has_mocap_pose_observation_ = true;
      latest_mocap_pose_invalid_ = false;
      last_mocap_pose_rx_steady_s_ = steady_now_s;
      const bool bounded_frame =
          projected.header.frame_id.size() <=
          xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes;
      if (channelEnabled(state_mocap_pose_channel) && bounded_frame) {
        latest_mocap_pose_ = message;
        has_mocap_pose_source_time_ = source_time != nullptr;
        if (source_time != nullptr)
          latest_mocap_pose_source_time_ = *source_time;
      } else {
        latest_mocap_pose_.reset();
        has_mocap_pose_source_time_ = false;
      }

      positioning_health_.recordPose(
          steady_now_s, projected.pose.position.x,
          projected.pose.position.y, projected.pose.position.z);

      const bool freeze_eligible =
          airborne_freeze_suppress_enabled_ && has_mavros_state_ &&
          mavros_state_.connected && mavros_state_.armed && has_armed_since_ &&
          std::chrono::duration<double>(now - armed_since_).count() >=
              kAirborneFreezeArmGraceSeconds;
      if (airborne_freeze_state_ == AirborneFreezeState::kPassThrough) {
        if (!freeze_eligible) {
          resetAirborneRepeatAccumulatorLocked();
        } else if (airborne_repeat_count_ == 0u ||
                   !posesRepeated7Dof(airborne_repeat_ref_, projected)) {
          airborne_repeat_ref_ = projected;
          airborne_repeat_first_steady_ = now;
          airborne_repeat_count_ = 1u;
        } else {
          ++airborne_repeat_count_;
          const double repeat_duration_s =
              std::chrono::duration<double>(now - airborne_repeat_first_steady_)
                  .count();
          if (airborne_repeat_count_ >= kAirborneFreezeMinFrames &&
              repeat_duration_s >= kAirborneFreezeMinDurationSeconds) {
            airborne_freeze_state_ = AirborneFreezeState::kSuppressedFrozen;
            suppressed_anchor_pose_ = airborne_repeat_ref_;
            log_enter_suppressed = true;
            log_repeat_count = airborne_repeat_count_;
            log_repeat_duration_s = repeat_duration_s;
          }
        }
      } else if (airborne_freeze_state_ ==
                 AirborneFreezeState::kSuppressedFrozen) {
        const bool repeats_anchor =
            posesRepeated7Dof(suppressed_anchor_pose_, projected);
        const bool repeats_prev =
            has_airborne_recovery_prev_pose_ &&
            posesRepeated7Dof(airborne_recovery_prev_pose_, projected);
        if (repeats_anchor || repeats_prev) {
          // Still frozen or stuttering mid-recovery: keep the original anchor
          // and last observed pose so continued repeats stay pinned at 0.
          airborne_recovery_count_ = 0u;
          airborne_recovery_prev_pose_ = projected;
          has_airborne_recovery_prev_pose_ = true;
        } else {
          const double pos_jump_m = positionDistanceMeters(
              suppressed_anchor_pose_.pose.position, projected.pose.position);
          const double att_jump_rad = quaternionAngularDistanceRad(
              suppressed_anchor_pose_.pose.orientation,
              projected.pose.orientation);
          const bool anchor_ok =
              std::isfinite(pos_jump_m) && std::isfinite(att_jump_rad) &&
              pos_jump_m <= kAirborneFreezeRecoveryMaxPosJumpM &&
              att_jump_rad <= kAirborneFreezeRecoveryMaxAttJumpRad;
          bool step_ok = true;
          double step_pos_m = 0.0;
          double step_att_rad = 0.0;
          if (airborne_recovery_count_ > 0u) {
            step_pos_m = positionDistanceMeters(
                airborne_recovery_prev_pose_.pose.position,
                projected.pose.position);
            step_att_rad = quaternionAngularDistanceRad(
                airborne_recovery_prev_pose_.pose.orientation,
                projected.pose.orientation);
            step_ok =
                std::isfinite(step_pos_m) && std::isfinite(step_att_rad) &&
                step_pos_m <= kAirborneFreezeRecoveryMaxStepPosM &&
                step_att_rad <= kAirborneFreezeRecoveryMaxStepAttRad;
          }
          if (anchor_ok && step_ok) {
            airborne_recovery_prev_pose_ = projected;
            has_airborne_recovery_prev_pose_ = true;
            ++airborne_recovery_count_;
            if (airborne_recovery_count_ >= kAirborneFreezeRecoveryFrames) {
              resetAirborneFreezeStateLocked();
              if (freeze_eligible) {
                airborne_repeat_ref_ = projected;
                airborne_repeat_first_steady_ = now;
                airborne_repeat_count_ = 1u;
              }
              log_smooth_recovery = true;
              log_pos_jump_m = pos_jump_m;
              log_att_jump_rad = att_jump_rad;
            }
          } else {
            const double reported_pos_m = anchor_ok ? step_pos_m : pos_jump_m;
            const double reported_att_rad =
                anchor_ok ? step_att_rad : att_jump_rad;
            log_latch_persist_failed =
                !latchAirborneFreezeLocked(reported_pos_m, reported_att_rad);
            log_latch_jump = true;
            log_pos_jump_m = reported_pos_m;
            log_att_jump_rad = reported_att_rad;
          }
        }
      }
      const bool suppress_outputs =
          airborne_freeze_state_ != AirborneFreezeState::kPassThrough;
      publish_canonical = !suppress_outputs;

      if (latest_mocap_pose_ && channelEnabled(state_mocap_pose_channel) &&
          shouldEmitLocked(state_mocap_pose_channel, now)) {
        xgc::semantic::common::v1::PoseEstimate payload;
        payload.set_frame_id(projected.header.frame_id);
        copyVector(projected.pose.position, payload.mutable_position());
        copyQuaternion(projected.pose.orientation,
                       payload.mutable_orientation());
        output.push_back(makeEnvelopeLocked(
            state_mocap_pose_channel, projected.header.stamp, payload,
            source_time));
        recordOutputLocked(state_mocap_pose_channel);
      } else if (status_demand_.count(state_mocap_pose_channel) &&
                 channelEnabled(state_mocap_pose_channel)) {
        ++sources_[state_mocap_pose_channel].dropped_samples;
      }
      if (publish_vision_) {
        if (suppress_outputs) {
          vision_output_state_ =
              xgc2_ros1_robot_adapter::VisionOutputState::kUnobserved;
        } else {
          publish_vision = true;
          vision_payload = projected;
          vision_output_state_ =
              xgc2_ros1_robot_adapter::VisionOutputState::kPublishingValid;
          if (channelRequired(state_vision_pose_channel)) {
            recordSourceLocked(state_vision_pose_channel, now);
          }
          if (channelEnabled(state_vision_pose_channel) && bounded_frame) {
            latest_vision_pose_ = projected;
            has_vision_pose_ = true;
            has_vision_source_time_ = source_time != nullptr;
            if (source_time != nullptr)
              latest_vision_source_time_ = *source_time;
          } else {
            has_vision_pose_ = false;
            has_vision_source_time_ = false;
          }
          if (has_vision_pose_ && channelEnabled(state_vision_pose_channel) &&
              shouldEmitLocked(state_vision_pose_channel, now)) {
            xgc::semantic::common::v1::PoseEstimate payload;
            payload.set_frame_id(projected.header.frame_id);
            copyVector(projected.pose.position, payload.mutable_position());
            copyQuaternion(projected.pose.orientation,
                           payload.mutable_orientation());
            output.push_back(makeEnvelopeLocked(
                state_vision_pose_channel, projected.header.stamp, payload,
                source_time));
            recordOutputLocked(state_vision_pose_channel);
          }
        }
        const double health_stale_after =
            channelStaleAfterSeconds(profile_id_, "state.health");
        const bool health_state_fresh =
            has_mavros_state_ &&
            sourceIsFresh(mavros_state_last_seen_, now, health_stale_after);
        const bool fc_online = px4IsOnline(has_mavros_state_, health_state_fresh,
                                           mavros_state_.connected);
        const geometry_msgs::Quaternion *fc_orientation =
            onlineFcOrientationLocked(now, fc_online);
        if (fc_orientation != nullptr &&
            quaternionAngularDistanceRad(projected.pose.orientation,
                                         *fc_orientation) >
                max_vision_attitude_jump_rad_) {
          ++attitude_divergence_count_;
        }
      }
      if (!bounded_frame) {
        position_error_.clear();
      } else if (position_error_.mocap(projected)) {
        emitPositionErrorLocked(projected.header.stamp, now, &output);
      }
    }
  }
  if (log_enter_suppressed) {
    ROS_WARN("[%s] Airborne mocap pose frozen (%zu identical frames over %.3fs); "
             "suppressing canonical pose and vision_pose output",
             robot_id_.c_str(), log_repeat_count, log_repeat_duration_s);
  } else if (log_smooth_recovery) {
    ROS_INFO("[%s] Airborne mocap pose resumed smoothly (pos_jump=%.3fm, "
             "att_jump=%.3frad); resuming canonical pose and vision_pose output",
             robot_id_.c_str(), log_pos_jump_m, log_att_jump_rad);
  } else if (log_latch_jump) {
    ROS_WARN("[%s] Airborne mocap pose recovery jump exceeded limit "
             "(pos_jump=%.3fm, att_jump=%.3frad); latching canonical pose and "
             "vision_pose output off until disarm",
             robot_id_.c_str(), log_pos_jump_m, log_att_jump_rad);
    if (log_latch_persist_failed) {
      ROS_WARN("[%s] Failed to persist airborne mocap rejection latch to tmpfs; "
               "in-memory latch remains active for this process",
               robot_id_.c_str());
    }
  }
  // Canonical /uavN/pose MUST receive finite projected poses only; never write
  // Canonical Invalid NaN payloads onto the canonical topic consumed by DMPC.
  if (publish_canonical && canonical_pose_publisher_)
    canonical_pose_publisher_.publish(projected);
  if (publish_vision && vision_pose_publisher_)
    vision_pose_publisher_.publish(vision_payload);
  emit(std::move(output));
}

void RobotRuntime::mocapVelocityCallback(
    const geometry_msgs::TwistStamped::ConstPtr &message,
    const xgc::v1::TimePoint *source_time, bool angular_valid) {
  static const std::string state_mocap_speed_channel = "state.mocap.speed";
  static const std::string state_mocap_velocity_channel = "state.mocap.velocity";
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> output;
  const SteadyTimePoint now = std::chrono::steady_clock::now();
  if (!(angular_valid ? xgc2_ros1_robot_adapter::validLocalizationTwist(*message)
                     : xgc2_ros1_robot_adapter::validLocalizationLinear(*message))) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_mocap_velocity_.reset();
    has_mocap_velocity_source_time_ = false;
    has_mocap_velocity_angular_ = false;
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if ((channelEnabled(state_mocap_velocity_channel) || channelEnabled(state_mocap_speed_channel)) &&
        message->header.frame_id.size() <= xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes) {
      latest_mocap_velocity_ = message;
      has_mocap_velocity_angular_ = angular_valid;
      has_mocap_velocity_source_time_ = source_time != nullptr;
      if (source_time != nullptr)
        latest_mocap_velocity_source_time_ = *source_time;
    } else {
      latest_mocap_velocity_.reset();
      has_mocap_velocity_source_time_ = false;
      has_mocap_velocity_angular_ = false;
    }
    if (channelRequired(state_mocap_velocity_channel))
      recordSourceLocked(state_mocap_velocity_channel, now);
    if (channelRequired(state_mocap_speed_channel))
      recordSourceLocked(state_mocap_speed_channel, now);

    if (has_mocap_velocity_angular_ && latest_mocap_velocity_ &&
        channelEnabled(state_mocap_velocity_channel) &&
        shouldEmitLocked(state_mocap_velocity_channel, now)) {
      xgc::semantic::common::v1::VelocityEstimate payload;
      payload.set_frame_id(message->header.frame_id);
      copyVector(message->twist.linear, payload.mutable_linear());
      copyVector(message->twist.angular, payload.mutable_angular());
      output.push_back(makeEnvelopeLocked(
          state_mocap_velocity_channel, message->header.stamp, payload,
          source_time));
      recordOutputLocked(state_mocap_velocity_channel);
    } else if (status_demand_.count(state_mocap_velocity_channel) && channelEnabled(state_mocap_velocity_channel)) {
      ++sources_[state_mocap_velocity_channel].dropped_samples;
    }

    const double speed = status_demand_.count(state_mocap_speed_channel)
                             ? std::hypot(std::hypot(message->twist.linear.x,
                                                    message->twist.linear.y),
                                          message->twist.linear.z)
                             : std::numeric_limits<double>::quiet_NaN();
    if (latest_mocap_velocity_ && channelEnabled(state_mocap_speed_channel) && std::isfinite(speed) &&
        shouldEmitLocked(state_mocap_speed_channel, now)) {
      xgc::semantic::common::v1::SpeedEstimate payload;
      payload.set_frame_id(message->header.frame_id);
      payload.set_meters_per_second(speed);
      output.push_back(makeEnvelopeLocked(
          state_mocap_speed_channel, message->header.stamp, payload,
          source_time));
      recordOutputLocked(state_mocap_speed_channel);
    } else if (status_demand_.count(state_mocap_speed_channel) && channelEnabled(state_mocap_speed_channel)) {
      ++sources_[state_mocap_speed_channel].dropped_samples;
    }
  }
  if (angular_valid && canonical_velocity_publisher_)
    canonical_velocity_publisher_.publish(*message);
  emit(std::move(output));
}

void RobotRuntime::mocapAccelerationCallback(
    const geometry_msgs::AccelStamped::ConstPtr &message,
    const xgc::v1::TimePoint *source_time) {
  static const std::string state_mocap_acceleration_channel = "state.mocap.acceleration";
  CallbackGuard callback(this);
  if (!callback)
    return;
  if (!xgc2_ros1_robot_adapter::validLocalizationAcceleration(*message)) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_mocap_acceleration_.reset();
    has_mocap_acceleration_source_time_ = false;
    return;
  }
  std::vector<xgc::robot::v1::RobotMessage> output;
  const SteadyTimePoint now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (channelEnabled(state_mocap_acceleration_channel) &&
        message->header.frame_id.size() <= xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes) {
      latest_mocap_acceleration_ = message;
      has_mocap_acceleration_source_time_ = source_time != nullptr;
      if (source_time != nullptr)
        latest_mocap_acceleration_source_time_ = *source_time;
    } else {
      latest_mocap_acceleration_.reset();
      has_mocap_acceleration_source_time_ = false;
    }
    recordSourceLocked(state_mocap_acceleration_channel, now);
    if (latest_mocap_acceleration_ && channelEnabled(state_mocap_acceleration_channel) &&
        shouldEmitLocked(state_mocap_acceleration_channel, now)) {
      xgc::semantic::common::v1::AccelerationEstimate payload;
      payload.set_frame_id(message->header.frame_id);
      copyVector(message->accel.linear, payload.mutable_linear());
      copyVector(message->accel.angular, payload.mutable_angular());
      output.push_back(makeEnvelopeLocked(
          state_mocap_acceleration_channel, message->header.stamp, payload,
          source_time));
      recordOutputLocked(state_mocap_acceleration_channel);
    } else if (status_demand_.count(state_mocap_acceleration_channel) && channelEnabled(state_mocap_acceleration_channel)) {
      ++sources_[state_mocap_acceleration_channel].dropped_samples;
    }
  }
  if (canonical_acceleration_publisher_) canonical_acceleration_publisher_.publish(*message);
  emit(std::move(output));
}

void RobotRuntime::px4VelocityCallback(
    const geometry_msgs::TwistStamped::ConstPtr &message) {
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> output;
  const SteadyTimePoint now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (channelEnabled("state.velocity") &&
        message->header.frame_id.size() <= xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes)
      latest_velocity_ = message;
    else
      latest_velocity_.reset();
    recordSourceLocked("state.velocity", now);
    if (latest_velocity_ && channelEnabled("state.velocity") &&
        shouldEmitLocked("state.velocity", now)) {
      xgc::semantic::common::v1::VelocityEstimate payload;
      payload.set_frame_id(message->header.frame_id);
      copyVector(message->twist.linear, payload.mutable_linear());
      copyVector(message->twist.angular, payload.mutable_angular());
      output.push_back(
          makeEnvelopeLocked("state.velocity", message->header.stamp, payload));
      recordOutputLocked("state.velocity");
    } else if (status_demand_.count("state.velocity") && channelEnabled("state.velocity")) {
      ++sources_["state.velocity"].dropped_samples;
    }
  }
  emit(std::move(output));
}

void RobotRuntime::imuCallback(const sensor_msgs::Imu::ConstPtr &message) {
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> output;
  const SteadyTimePoint now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (channelEnabled("state.imu") &&
        message->header.frame_id.size() <= xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes)
      latest_imu_ = message;
    else
      latest_imu_.reset();
    recordSourceLocked("state.imu", now);
    if (latest_imu_ && channelEnabled("state.imu") && shouldEmitLocked("state.imu", now)) {
      xgc::semantic::common::v1::ImuEstimate payload;
      payload.set_frame_id(message->header.frame_id);
      copyQuaternion(message->orientation, payload.mutable_orientation());
      copyVector(message->angular_velocity, payload.mutable_angular_velocity());
      copyVector(message->linear_acceleration,
                 payload.mutable_linear_acceleration());
      copyCovariance(message->orientation_covariance,
                     payload.mutable_orientation_covariance());
      copyCovariance(message->angular_velocity_covariance,
                     payload.mutable_angular_velocity_covariance());
      copyCovariance(message->linear_acceleration_covariance,
                     payload.mutable_linear_acceleration_covariance());
      output.push_back(
          makeEnvelopeLocked("state.imu", message->header.stamp, payload));
      recordOutputLocked("state.imu");
    } else if (status_demand_.count("state.imu") && channelEnabled("state.imu")) {
      ++sources_["state.imu"].dropped_samples;
    }
  }
  emit(std::move(output));
}

void RobotRuntime::batteryCallback(
    const sensor_msgs::BatteryState::ConstPtr &message) {
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> output;
  const SteadyTimePoint now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recordSourceLocked("state.power", now);
    if (channelEnabled("state.power")) {
      latest_power_.present = true;
      latest_power_.percentage = message->percentage;
      latest_power_.voltage = message->voltage;
      latest_power_.current = message->current;
      latest_power_.temperature = message->temperature;
      latest_power_.status = message->power_supply_status;
      latest_power_.stamp = message->header.stamp;
    }
    if (channelEnabled("state.power") && shouldEmitLocked("state.power", now)) {
      xgc::semantic::common::v1::PowerStatus payload;
      if (std::isfinite(message->percentage))
        payload.set_percentage(message->percentage);
      if (std::isfinite(message->voltage))
        payload.set_voltage_v(message->voltage);
      if (std::isfinite(message->current))
        payload.set_current_a(message->current);
      if (std::isfinite(message->temperature))
        payload.set_temperature_c(message->temperature);
      payload.set_charging(
          message->power_supply_status ==
          sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_CHARGING);
      output.push_back(
          makeEnvelopeLocked("state.power", message->header.stamp, payload));
      recordOutputLocked("state.power");
    } else if (status_demand_.count("state.power") && channelEnabled("state.power")) {
      ++sources_["state.power"].dropped_samples;
    }
  }
  emit(std::move(output));
}

void RobotRuntime::controllerStatusCallback(
    const std_msgs::String::ConstPtr &message) {
  static const std::string state_controller_channel = "state.controller";
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> output;
  const SteadyTimePoint now = std::chrono::steady_clock::now();
  const ros::Time stamp = ros::Time::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recordSourceLocked(state_controller_channel, now);
    if (channelEnabled(state_controller_channel) &&
        message->data.size() <= xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes) {
      latest_controller_ = message;
      latest_controller_stamp_ = stamp;
    } else {
      latest_controller_.reset();
    }
    if (latest_controller_ && channelEnabled(state_controller_channel) &&
        shouldEmitLocked(state_controller_channel, now)) {
      xgc::semantic::common::v1::ControllerStatus payload;
      payload.set_text(message->data);
      output.push_back(makeEnvelopeLocked(state_controller_channel, stamp, payload));
      recordOutputLocked(state_controller_channel);
    } else if (status_demand_.count(state_controller_channel) && channelEnabled(state_controller_channel)) {
      ++sources_[state_controller_channel].dropped_samples;
    }
  }
  emit(std::move(output));
}

void RobotRuntime::mavrosStateCallback(
    const mavros_msgs::State::ConstPtr &message) {
  mavrosStateCallbackAt(message, std::chrono::steady_clock::now());
}

void RobotRuntime::mavrosStateCallbackAt(
    const mavros_msgs::State::ConstPtr &message, SteadyTimePoint now) {
  CallbackGuard callback(this);
  if (!callback || !message)
    return;
  bool log_cleared_on_disarm = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    mavros_state_.header.stamp = message->header.stamp;
    mavros_state_.connected = message->connected;
    mavros_state_.armed = message->armed;
    mavros_state_.system_status = message->system_status;
    flight_mode_valid_ =
        channelEnabled("state.flight") &&
        message->mode.size() <=
            xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes;
    mavros_state_.mode = flight_mode_valid_ ? message->mode : std::string();
    has_mavros_state_ = true;
    mavros_state_last_seen_ = now;
    if (message->connected && message->armed) {
      if (!has_armed_since_) {
        has_armed_since_ = true;
        armed_since_ = now;
      }
    } else if (message->connected && !message->armed) {
      log_cleared_on_disarm =
          airborne_freeze_state_ != AirborneFreezeState::kPassThrough;
      resetArmedAndFreezeStateLocked();
      clearPersistedAirborneLatchLocked();
    } else {
      // Disconnected mid-air: keep armed_since_ and any active suppression or
      // latch intact while clearing pre-trigger repeat and partial recovery
      // accumulation.
      resetAirborneRepeatAccumulatorLocked();
      resetAirborneRecoveryAccumulatorLocked();
    }
    if (channelRequired("state.health"))
      recordStateSourceLocked("state.health", true);
    if (channelRequired("state.flight"))
      recordStateSourceLocked("state.flight", true);
  }
  if (log_cleared_on_disarm) {
    ROS_INFO("[%s] Vehicle confirmed connected and disarmed; clearing airborne "
             "mocap freeze suppression state",
             robot_id_.c_str());
  }
}

void RobotRuntime::mavrosExtendedStateCallback(
    const mavros_msgs::ExtendedState::ConstPtr &message) {
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::lock_guard<std::mutex> lock(mutex_);
  mavros_extended_state_.landed_state = message->landed_state;
  has_mavros_extended_state_ = true;
  mavros_extended_state_last_seen_ = std::chrono::steady_clock::now();
  if (channelRequired("state.health"))
    recordStateSourceLocked("state.health", false);
}

void RobotRuntime::mavrosEstimatorStatusCallback(
    const mavros_msgs::EstimatorStatus::ConstPtr &message) {
  CallbackGuard callback(this);
  if (!callback || !message)
    return;
  std::lock_guard<std::mutex> lock(mutex_);
  mavros_estimator_status_ = *message;
  has_mavros_estimator_status_ = true;
  mavros_estimator_status_last_seen_ = std::chrono::steady_clock::now();
  if (!message->attitude_status_flag || message->const_pos_mode_status_flag ||
      message->gps_glitch_status_flag || message->accel_error_status_flag) {
    ++estimator_degraded_count_;
  }
}

void RobotRuntime::localSetpointCallback(
    const mavros_msgs::PositionTarget::ConstPtr &message) {
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> output;
  const SteadyTimePoint now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    local_setpoint_.header.seq = message->header.seq;
    local_setpoint_.header.stamp = message->header.stamp;
    local_setpoint_frame_valid_ = message->header.frame_id.size() <=
                                  xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes;
    local_setpoint_.header.frame_id = local_setpoint_frame_valid_ ? message->header.frame_id : std::string();
    local_setpoint_.coordinate_frame = message->coordinate_frame;
    local_setpoint_.type_mask = message->type_mask;
    local_setpoint_.position = message->position;
    local_setpoint_.velocity = message->velocity;
    local_setpoint_.acceleration_or_force = message->acceleration_or_force;
    local_setpoint_.yaw = message->yaw;
    local_setpoint_.yaw_rate = message->yaw_rate;
    has_local_setpoint_ = true;
    recordSourceLocked("setpoint.local", now);
    if (local_setpoint_frame_valid_ && channelEnabled("setpoint.local") &&
        shouldEmitLocked("setpoint.local", now)) {
      const auto fields = localSetpointValidFields(message->type_mask);
      const auto frame = localCoordinateFrame(message->coordinate_frame);
      xgc::semantic::aerial::v1::LocalTrajectorySetpoint payload;
      payload.set_frame_id(message->header.frame_id);
      payload.set_coordinate_frame(frame);
      payload.set_valid_fields(fields);
      copySelectedVector(message->position, payload.mutable_position(), fields,
                         0);
      copySelectedVector(message->velocity, payload.mutable_velocity(), fields,
                         3);
      copySelectedVector(message->acceleration_or_force,
                         payload.mutable_acceleration_or_force(), fields, 6);
      if ((fields & (1u << 9)) != 0 && std::isfinite(message->yaw))
        payload.set_yaw_rad(message->yaw);
      if ((fields & (1u << 10)) != 0 && std::isfinite(message->yaw_rate))
        payload.set_yaw_rate_rad_s(message->yaw_rate);
      payload.set_acceleration_is_force(
          (message->type_mask & mavros_msgs::PositionTarget::FORCE) != 0);
      output.push_back(
          makeEnvelopeLocked("setpoint.local", message->header.stamp, payload));
      recordOutputLocked("setpoint.local");
    } else if (status_demand_.count("setpoint.local") && channelEnabled("setpoint.local")) {
      ++sources_["setpoint.local"].dropped_samples;
    }
  }
  emit(std::move(output));
}

void RobotRuntime::attitudeSetpointCallback(
    const mavros_msgs::AttitudeTarget::ConstPtr &message) {
  static const std::string setpoint_attitude_channel = "setpoint.attitude";
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> output;
  const SteadyTimePoint now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    attitude_setpoint_.header.seq = message->header.seq;
    attitude_setpoint_.header.stamp = message->header.stamp;
    attitude_setpoint_frame_valid_ = message->header.frame_id.size() <=
                                     xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes;
    attitude_setpoint_.header.frame_id = attitude_setpoint_frame_valid_ ? message->header.frame_id : std::string();
    attitude_setpoint_.type_mask = message->type_mask;
    attitude_setpoint_.orientation = message->orientation;
    attitude_setpoint_.body_rate = message->body_rate;
    attitude_setpoint_.thrust = message->thrust;
    has_attitude_setpoint_ = true;
    recordSourceLocked(setpoint_attitude_channel, now);
    if (attitude_setpoint_frame_valid_ && channelEnabled(setpoint_attitude_channel) &&
        shouldEmitLocked(setpoint_attitude_channel, now)) {
      const auto fields = attitudeSetpointValidFields(message->type_mask);
      xgc::semantic::aerial::v1::AttitudeSetpoint payload;
      payload.set_frame_id(message->header.frame_id);
      payload.set_valid_fields(fields);
      if ((fields & (1u << 0)) != 0)
        copyQuaternion(message->orientation, payload.mutable_orientation());
      copySelectedVector(message->body_rate, payload.mutable_body_rate_rad_s(),
                         fields, 1);
      if ((fields & (1u << 4)) != 0 && std::isfinite(message->thrust))
        payload.set_thrust(message->thrust);
      output.push_back(makeEnvelopeLocked(setpoint_attitude_channel,
                                          message->header.stamp, payload));
      recordOutputLocked(setpoint_attitude_channel);
    } else if (status_demand_.count(setpoint_attitude_channel) && channelEnabled(setpoint_attitude_channel)) {
      ++sources_[setpoint_attitude_channel].dropped_samples;
    }
  }
  emit(std::move(output));
}

void RobotRuntime::timesyncStatusCallback(
    const mavros_msgs::TimesyncStatus::ConstPtr &message) {
  static const std::string diagnostic_fcu_link_channel = "diagnostic.fcu-link";
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> output;
  const SteadyTimePoint now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recordSourceLocked(diagnostic_fcu_link_channel, now);
    if (channelEnabled(diagnostic_fcu_link_channel)) {
      latest_timesync_.present = true;
      latest_timesync_.remote_timestamp_ns = message->remote_timestamp_ns;
      latest_timesync_.observed_offset_ns = message->observed_offset_ns;
      latest_timesync_.estimated_offset_ns = message->estimated_offset_ns;
      latest_timesync_.round_trip_time_ms = message->round_trip_time_ms;
      latest_timesync_.stamp = message->header.stamp;
    }
    if (channelEnabled(diagnostic_fcu_link_channel) &&
        shouldEmitLocked(diagnostic_fcu_link_channel, now)) {
      xgc::semantic::aerial::v1::FcuLinkStatus payload;
      payload.set_remote_timestamp_ns(
          static_cast<std::int64_t>(std::min<std::uint64_t>(
              message->remote_timestamp_ns,
              static_cast<std::uint64_t>(
                  std::numeric_limits<std::int64_t>::max()))));
      payload.set_observed_offset_ns(message->observed_offset_ns);
      payload.set_estimated_offset_ns(message->estimated_offset_ns);
      if (std::isfinite(message->round_trip_time_ms))
        payload.set_round_trip_time_ms(message->round_trip_time_ms);
      output.push_back(makeEnvelopeLocked(diagnostic_fcu_link_channel,
                                          message->header.stamp, payload));
      recordOutputLocked(diagnostic_fcu_link_channel);
    } else if (status_demand_.count(diagnostic_fcu_link_channel) && channelEnabled(diagnostic_fcu_link_channel)) {
      ++sources_[diagnostic_fcu_link_channel].dropped_samples;
    }
  }
  emit(std::move(output));
}

void RobotRuntime::emitPeriodic() {
  CallbackGuard callback(this);
  if (!callback)
    return;
  std::vector<xgc::robot::v1::RobotMessage> messages;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // Source callbacks record their wall time under this same lock. Sampling
    // earlier can make a freshly recorded source appear to be in the future.
    const auto now = std::chrono::steady_clock::now();
    emitPx4PeriodicLocked(now, &messages);
    emitStreamHealthLocked(now, &messages);
  }
  emit(std::move(messages));
}

std::set<std::string> RobotRuntime::statusInputs(
    const std::set<std::string> &channels) const {
  std::set<std::string> needed;
  for (const auto &channel : channels)
    if (channelEnabled(channel)) needed.insert(channel);
  bool changed = true;
  while (changed) {
    changed = false;
    const std::vector<std::string> pending(needed.begin(), needed.end());
    for (const auto &channel : pending) {
      contract::ChannelMetadata metadata{};
      if (!InstalledContract().channelMetadata(profile_id_, channel, &metadata))
        continue;
      for (std::size_t i = 0; i < metadata.observes_count; ++i)
        changed = needed.insert(metadata.observes[i]).second || changed;
    }
  }
  return needed;
}

// Only status-owned inputs belong here. MAVROS state, localization/vision and
// their local ROS forwarding remain installed for health and native operations.
// Caller owns status_update_mutex_ and never holds mutex_.
std::vector<std::string> RobotRuntime::reconcileOptionalSources(
    const std::set<std::string> &needed) {
  std::vector<std::string> retired;
  const auto weak_self = std::weak_ptr<RobotRuntime>(shared_from_this());
  auto update = [&](const char *channel, ros::Subscriber &subscriber, auto subscribe) {
    const bool wanted = channelRequired(channel) && needed.count(channel);
    if (!wanted && subscriber) {
      subscriber.shutdown();
      retired.emplace_back(channel);
    } else if (wanted && !subscriber) {
      subscriber = subscribe();
      if (!subscriber)
        throw std::runtime_error(std::string("failed to subscribe status input: ") + channel);
    }
  };
  update("state.velocity", velocity_subscriber_, [&] {
    return node_handle_.subscribe<geometry_msgs::TwistStamped>(velocity_endpoint_, 20,
        [weak_self](const geometry_msgs::TwistStamped::ConstPtr &message) {
          if (const auto self = weak_self.lock()) self->px4VelocityCallback(message);
        }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
  });
  update("state.imu", imu_subscriber_, [&] {
    return node_handle_.subscribe<sensor_msgs::Imu>(imu_endpoint_, 20,
        [weak_self](const sensor_msgs::Imu::ConstPtr &message) {
          if (const auto self = weak_self.lock()) self->imuCallback(message);
        }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
  });
  update("state.power", power_subscriber_, [&] {
    return node_handle_.subscribe<sensor_msgs::BatteryState>(power_endpoint_, 10,
        [weak_self](const sensor_msgs::BatteryState::ConstPtr &message) {
          if (const auto self = weak_self.lock()) self->batteryCallback(message);
        }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
  });
  update("state.controller", controller_status_subscriber_, [&] {
    return node_handle_.subscribe<std_msgs::String>(controller_status_endpoint_, 10,
        [weak_self](const std_msgs::String::ConstPtr &message) {
          if (const auto self = weak_self.lock()) self->controllerStatusCallback(message);
        }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
  });
  update("setpoint.local", local_setpoint_subscriber_, [&] {
    return node_handle_.subscribe<mavros_msgs::PositionTarget>(local_setpoint_endpoint_, 50,
        [weak_self](const mavros_msgs::PositionTarget::ConstPtr &message) {
          if (const auto self = weak_self.lock()) self->localSetpointCallback(message);
        }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
  });
  update("setpoint.attitude", attitude_setpoint_subscriber_, [&] {
    return node_handle_.subscribe<mavros_msgs::AttitudeTarget>(attitude_setpoint_endpoint_, 50,
        [weak_self](const mavros_msgs::AttitudeTarget::ConstPtr &message) {
          if (const auto self = weak_self.lock()) self->attitudeSetpointCallback(message);
        }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
  });
  update("diagnostic.fcu-link", timesync_subscriber_, [&] {
    return node_handle_.subscribe<mavros_msgs::TimesyncStatus>(timesync_endpoint_, 20,
        [weak_self](const mavros_msgs::TimesyncStatus::ConstPtr &message) {
          if (const auto self = weak_self.lock()) self->timesyncStatusCallback(message);
        }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
  });
  return retired;
}

void RobotRuntime::clearRetiredSourceLocked(const std::string &channel) {
  auto source = sources_.find(channel);
  if (source != sources_.end()) {
    const auto stale_after = source->second.stale_after_seconds;
    source->second = SourceTracker{};
    source->second.stale_after_seconds = stale_after;
  }
  last_output_.erase(channel);
  if (channel == "state.velocity") latest_velocity_.reset();
  else if (channel == "state.imu") latest_imu_.reset();
  else if (channel == "state.power") latest_power_ = PowerSample{};
  else if (channel == "state.controller") latest_controller_.reset();
  else if (channel == "setpoint.local") has_local_setpoint_ = false;
  else if (channel == "setpoint.attitude") has_attitude_setpoint_ = false;
  else if (channel == "diagnostic.fcu-link") latest_timesync_ = TimesyncSample{};
}

void RobotRuntime::SetStatusDemand(const std::set<std::string> &channels) {
  StatusUpdateGuard update(this);
  if (!update) return;
  std::lock_guard<std::mutex> status_update(status_update_mutex_);
  std::vector<xgc::robot::v1::RobotMessage> messages;
  std::unique_lock<std::mutex> lock(mutex_);
  if (stopping_)
    return;
  std::vector<std::string> added;
  bool removed = false;
  for (const auto &channel : channels)
    if (channelEnabled(channel) && !status_demand_.count(channel))
      added.push_back(channel);
  for (const auto &channel : status_demand_)
    if (!channels.count(channel))
      removed = true;
  status_demand_ = channels;
  const auto old_epoch = callback_epoch_;
  if (removed) callback_epoch_ ^= 1u;
  const bool reconcile = optional_sources_installed_;
  const auto needed = reconcile ? statusInputs(channels) : std::set<std::string>{};
  lock.unlock();
  // Unregister before joining the old callback epoch; neither operation may
  // hold the mutex needed by those callbacks.
  const auto retired = reconcile ? reconcileOptionalSources(needed)
                                 : std::vector<std::string>{};
  lock.lock();
  if (removed)
    callbacks_idle_.wait(lock, [&] { return active_callback_epochs_[old_epoch] == 0; });
  for (const auto &channel : retired) clearRetiredSourceLocked(channel);
  if (stopping_) return;
  try {
    const auto now = std::chrono::steady_clock::now();
    for (const auto &channel : added) {
      forced_channel_ = channel;
      emitSnapshotLocked(channel, now, &messages);
    }
    forced_channel_.clear();
  } catch (...) {
    forced_channel_.clear();
    throw;
  }
  lock.unlock();
  emit(std::move(messages));
}

void RobotRuntime::emitSnapshotLocked(
    const std::string &channel, SteadyTimePoint now,
    std::vector<xgc::robot::v1::RobotMessage> *messages) {
  if (channel == "state.health" || channel == "diagnostic.offboard-input") {
    emitPx4PeriodicLocked(now, messages);
    return;
  }
  if (channel == "diagnostic.stream-health") {
    emitStreamHealthLocked(now, messages);
    return;
  }
  if (!sourceFreshLocked(channel, now)) {
    return;
  }
  if (channel == "state.flight") {
    emitPx4PeriodicLocked(now, messages);
    return;
  }
  if (channel == "state.pose" && latest_pose_) {
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::common::v1::PoseEstimate payload;
    payload.set_frame_id(latest_pose_->header.frame_id);
    copyVector(latest_pose_->pose.position, payload.mutable_position());
    copyQuaternion(latest_pose_->pose.orientation, payload.mutable_orientation());
    messages->push_back(makeEnvelopeLocked(channel, latest_pose_->header.stamp, payload));
  } else if (channel == "state.mocap.pose" && latest_mocap_pose_) {
    geometry_msgs::PoseStamped projected;
    if (!xgc2_ros1_robot_adapter::projectLocalizationPose(*latest_mocap_pose_, localization_, &projected) ||
        !shouldEmitLocked(channel, now)) return;
    xgc::semantic::common::v1::PoseEstimate payload;
    payload.set_frame_id(projected.header.frame_id);
    copyVector(projected.pose.position, payload.mutable_position());
    copyQuaternion(projected.pose.orientation, payload.mutable_orientation());
    messages->push_back(makeEnvelopeLocked(
        channel, projected.header.stamp, payload,
        has_mocap_pose_source_time_ ? &latest_mocap_pose_source_time_
                                    : nullptr));
  } else if (channel == "state.vision.pose" && has_vision_pose_ &&
             airborne_freeze_state_ == AirborneFreezeState::kPassThrough) {
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::common::v1::PoseEstimate payload;
    payload.set_frame_id(latest_vision_pose_.header.frame_id);
    copyVector(latest_vision_pose_.pose.position, payload.mutable_position());
    copyQuaternion(latest_vision_pose_.pose.orientation, payload.mutable_orientation());
    messages->push_back(makeEnvelopeLocked(
        channel, latest_vision_pose_.header.stamp, payload,
        has_vision_source_time_ ? &latest_vision_source_time_ : nullptr));
  } else if ((channel == "state.mocap.velocity" && latest_mocap_velocity_ &&
              has_mocap_velocity_angular_) ||
             (channel == "state.velocity" && latest_velocity_)) {
    const auto &sample = channel == "state.velocity" ? latest_velocity_ : latest_mocap_velocity_;
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::common::v1::VelocityEstimate payload;
    payload.set_frame_id(sample->header.frame_id);
    copyVector(sample->twist.linear, payload.mutable_linear());
    copyVector(sample->twist.angular, payload.mutable_angular());
    messages->push_back(makeEnvelopeLocked(
        channel, sample->header.stamp, payload,
        channel == "state.mocap.velocity" && has_mocap_velocity_source_time_
            ? &latest_mocap_velocity_source_time_
            : nullptr));
  } else if (channel == "state.mocap.speed" && latest_mocap_velocity_) {
    const auto &sample = *latest_mocap_velocity_;
    const double speed = std::hypot(std::hypot(sample.twist.linear.x, sample.twist.linear.y),
                                    sample.twist.linear.z);
    if (!std::isfinite(speed) || !shouldEmitLocked(channel, now)) return;
    xgc::semantic::common::v1::SpeedEstimate payload;
    payload.set_frame_id(sample.header.frame_id);
    payload.set_meters_per_second(speed);
    messages->push_back(makeEnvelopeLocked(
        channel, sample.header.stamp, payload,
        has_mocap_velocity_source_time_ ? &latest_mocap_velocity_source_time_
                                        : nullptr));
  } else if (channel == "state.mocap.acceleration" && latest_mocap_acceleration_) {
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::common::v1::AccelerationEstimate payload;
    payload.set_frame_id(latest_mocap_acceleration_->header.frame_id);
    copyVector(latest_mocap_acceleration_->accel.linear, payload.mutable_linear());
    copyVector(latest_mocap_acceleration_->accel.angular, payload.mutable_angular());
    messages->push_back(makeEnvelopeLocked(
        channel, latest_mocap_acceleration_->header.stamp, payload,
        has_mocap_acceleration_source_time_
            ? &latest_mocap_acceleration_source_time_
            : nullptr));
  } else if (channel == "state.localization.error" && position_error_.latest()) {
    const auto &result = *position_error_.latest();
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::common::v1::DistanceEstimate payload;
    payload.set_frame_id(result.frame);
    payload.set_meters(result.meters);
    messages->push_back(makeEnvelopeLocked(channel, result.stamp, payload));
  } else if (channel == "state.imu" && latest_imu_) {
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::common::v1::ImuEstimate payload;
    payload.set_frame_id(latest_imu_->header.frame_id);
    copyQuaternion(latest_imu_->orientation, payload.mutable_orientation());
    copyVector(latest_imu_->angular_velocity, payload.mutable_angular_velocity());
    copyVector(latest_imu_->linear_acceleration, payload.mutable_linear_acceleration());
    copyCovariance(latest_imu_->orientation_covariance, payload.mutable_orientation_covariance());
    copyCovariance(latest_imu_->angular_velocity_covariance, payload.mutable_angular_velocity_covariance());
    copyCovariance(latest_imu_->linear_acceleration_covariance, payload.mutable_linear_acceleration_covariance());
    messages->push_back(makeEnvelopeLocked(channel, latest_imu_->header.stamp, payload));
  } else if (channel == "state.power" && latest_power_.present) {
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::common::v1::PowerStatus payload;
    if (std::isfinite(latest_power_.percentage)) payload.set_percentage(latest_power_.percentage);
    if (std::isfinite(latest_power_.voltage)) payload.set_voltage_v(latest_power_.voltage);
    if (std::isfinite(latest_power_.current)) payload.set_current_a(latest_power_.current);
    if (std::isfinite(latest_power_.temperature)) payload.set_temperature_c(latest_power_.temperature);
    payload.set_charging(latest_power_.status == sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_CHARGING);
    messages->push_back(makeEnvelopeLocked(channel, latest_power_.stamp, payload));
  } else if (channel == "state.controller" && latest_controller_) {
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::common::v1::ControllerStatus payload;
    payload.set_text(latest_controller_->data);
    messages->push_back(makeEnvelopeLocked(channel, latest_controller_stamp_, payload));
  } else if (channel == "setpoint.local" && has_local_setpoint_ && local_setpoint_frame_valid_) {
    const auto &sample = local_setpoint_;
    const auto fields = localSetpointValidFields(sample.type_mask);
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::aerial::v1::LocalTrajectorySetpoint payload;
    payload.set_frame_id(sample.header.frame_id);
    payload.set_coordinate_frame(localCoordinateFrame(sample.coordinate_frame));
    payload.set_valid_fields(fields);
    copySelectedVector(sample.position, payload.mutable_position(), fields, 0);
    copySelectedVector(sample.velocity, payload.mutable_velocity(), fields, 3);
    copySelectedVector(sample.acceleration_or_force, payload.mutable_acceleration_or_force(), fields, 6);
    if ((fields & (1u << 9)) && std::isfinite(sample.yaw)) payload.set_yaw_rad(sample.yaw);
    if ((fields & (1u << 10)) && std::isfinite(sample.yaw_rate)) payload.set_yaw_rate_rad_s(sample.yaw_rate);
    payload.set_acceleration_is_force((sample.type_mask & mavros_msgs::PositionTarget::FORCE) != 0);
    messages->push_back(makeEnvelopeLocked(channel, sample.header.stamp, payload));
  } else if (channel == "setpoint.attitude" && has_attitude_setpoint_ && attitude_setpoint_frame_valid_) {
    const auto &sample = attitude_setpoint_;
    const auto fields = attitudeSetpointValidFields(sample.type_mask);
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::aerial::v1::AttitudeSetpoint payload;
    payload.set_frame_id(sample.header.frame_id);
    payload.set_valid_fields(fields);
    if (fields & 1u) copyQuaternion(sample.orientation, payload.mutable_orientation());
    copySelectedVector(sample.body_rate, payload.mutable_body_rate_rad_s(), fields, 1);
    if ((fields & (1u << 4)) && std::isfinite(sample.thrust)) payload.set_thrust(sample.thrust);
    messages->push_back(makeEnvelopeLocked(channel, sample.header.stamp, payload));
  } else if (channel == "diagnostic.fcu-link" && latest_timesync_.present) {
    if (!shouldEmitLocked(channel, now)) return;
    xgc::semantic::aerial::v1::FcuLinkStatus payload;
    payload.set_remote_timestamp_ns(static_cast<std::int64_t>(std::min<std::uint64_t>(
        latest_timesync_.remote_timestamp_ns, static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()))));
    payload.set_observed_offset_ns(latest_timesync_.observed_offset_ns);
    payload.set_estimated_offset_ns(latest_timesync_.estimated_offset_ns);
    if (std::isfinite(latest_timesync_.round_trip_time_ms))
      payload.set_round_trip_time_ms(latest_timesync_.round_trip_time_ms);
    messages->push_back(makeEnvelopeLocked(channel, latest_timesync_.stamp, payload));
  } else {
    return;
  }
  recordOutputLocked(channel);
}

xgc2_ros1_robot_adapter::Px4HealthTruth
RobotRuntime::healthTruthLocked(SteadyTimePoint now) const {
  const double health_stale_after =
      channelStaleAfterSeconds(profile_id_, "state.health");
  const bool health_state_fresh =
      has_mavros_state_ &&
      sourceIsFresh(mavros_state_last_seen_, now, health_stale_after);
  const bool online = px4IsOnline(has_mavros_state_, health_state_fresh,
                                  mavros_state_.connected);
  const double steady_now_s =
      xgc2_ros1_robot_adapter::monotonicPositioningNowSeconds();
  const auto pos_result = positioning_health_.evaluate(steady_now_s);
  const double timeout_seconds = positioning_health_.config().timeout_seconds;
  const bool input_timed_out =
      !has_mocap_pose_observation_ || last_mocap_pose_rx_steady_s_ < 0.0 ||
      steady_now_s < last_mocap_pose_rx_steady_s_ ||
      (steady_now_s - last_mocap_pose_rx_steady_s_) >= timeout_seconds;

  const geometry_msgs::Quaternion *fc_orientation =
      onlineFcOrientationLocked(now, online);
  double attitude_divergence_rad = 0.0;
  bool attitude_diverged = false;
  if (publish_vision_ && online && fc_orientation != nullptr &&
      has_projected_mocap_pose_ && !latest_mocap_pose_invalid_ &&
      pos_result.state !=
          xgc2_ros1_robot_adapter::PositioningHealthState::kTimedOut) {
    attitude_divergence_rad = quaternionAngularDistanceRad(
        latest_projected_mocap_pose_.pose.orientation, *fc_orientation);
    attitude_diverged =
        attitude_divergence_rad > max_vision_attitude_jump_rad_;
  }

  xgc2_ros1_robot_adapter::Px4HealthTruthInput truth_input;
  truth_input.mocap_observed = has_mocap_pose_observation_;
  truth_input.mocap_input_timed_out = input_timed_out;
  truth_input.latest_mocap_invalid = latest_mocap_pose_invalid_;
  truth_input.invalid_mocap_count = invalid_mocap_pose_count_;
  truth_input.timeout_transition_count = timeout_transition_count_;
  truth_input.attitude_divergence_count = attitude_divergence_count_;
  truth_input.estimator_degraded_count = estimator_degraded_count_;
  truth_input.positioning = pos_result;
  truth_input.attitude_diverged = attitude_diverged;
  truth_input.attitude_divergence_rad = attitude_divergence_rad;
  truth_input.vision_output_enabled = publish_vision_;
  truth_input.vision_output_state =
      publish_vision_ ? vision_output_state_
                      : xgc2_ros1_robot_adapter::VisionOutputState::kDisabled;

  truth_input.estimator_flags.observed = has_mavros_estimator_status_;
  if (has_mavros_estimator_status_) {
    truth_input.estimator_flags.stale = !sourceIsFresh(
        mavros_estimator_status_last_seen_, now, health_stale_after);
    truth_input.estimator_flags.attitude_ok =
        mavros_estimator_status_.attitude_status_flag;
    truth_input.estimator_flags.velocity_horiz_ok =
        mavros_estimator_status_.velocity_horiz_status_flag;
    truth_input.estimator_flags.velocity_vert_ok =
        mavros_estimator_status_.velocity_vert_status_flag;
    truth_input.estimator_flags.pos_horiz_rel_ok =
        mavros_estimator_status_.pos_horiz_rel_status_flag;
    truth_input.estimator_flags.pos_horiz_abs_ok =
        mavros_estimator_status_.pos_horiz_abs_status_flag;
    truth_input.estimator_flags.pos_vert_abs_ok =
        mavros_estimator_status_.pos_vert_abs_status_flag;
    truth_input.estimator_flags.pos_vert_agl_ok =
        mavros_estimator_status_.pos_vert_agl_status_flag;
    truth_input.estimator_flags.const_pos_mode =
        mavros_estimator_status_.const_pos_mode_status_flag;
    truth_input.estimator_flags.pred_pos_horiz_rel_ok =
        mavros_estimator_status_.pred_pos_horiz_rel_status_flag;
    truth_input.estimator_flags.pred_pos_horiz_abs_ok =
        mavros_estimator_status_.pred_pos_horiz_abs_status_flag;
    truth_input.estimator_flags.gps_glitch =
        mavros_estimator_status_.gps_glitch_status_flag;
    truth_input.estimator_flags.accel_error =
        mavros_estimator_status_.accel_error_status_flag;
  }
  return xgc2_ros1_robot_adapter::evaluatePx4HealthTruth(truth_input);
}

xgc::semantic::common::v1::VehicleHealth RobotRuntime::healthLocked(
    SteadyTimePoint now,
    const xgc2_ros1_robot_adapter::Px4HealthTruth *truth_override) const {
  const double health_stale_after =
      channelStaleAfterSeconds(profile_id_, "state.health");
  const bool health_state_fresh =
      has_mavros_state_ &&
      sourceIsFresh(mavros_state_last_seen_, now, health_stale_after);
  const bool health_extended_fresh =
      has_mavros_extended_state_ &&
      sourceIsFresh(mavros_extended_state_last_seen_, now, health_stale_after);
  xgc::semantic::common::v1::VehicleHealth payload;
  const bool online = px4IsOnline(has_mavros_state_, health_state_fresh,
                                  mavros_state_.connected);
  payload.set_online(online);
  setPositioningHealthLocked(now, &payload);

  const auto truth =
      truth_override != nullptr ? *truth_override : healthTruthLocked(now);
  if (!has_mavros_state_) {
    payload.set_summary("MAVROS state has not been observed");
    addFault(&payload, "mavros.state.missing",
             "MAVROS state has not been observed", 2);
  } else if (!health_state_fresh) {
    payload.set_summary("MAVROS state is stale");
    addFault(&payload, "mavros.state.stale",
             "MAVROS state exceeded its freshness limit", 2);
  } else if (!mavros_state_.connected) {
    payload.set_summary("MAVROS is disconnected from the autopilot");
    addFault(&payload, "mavros.autopilot.disconnected",
             "MAVROS is not connected to the autopilot", 2);
  } else {
    payload.set_summary("MAVROS telemetry is healthy");
  }
  if (!has_mavros_extended_state_) {
    addFault(&payload, "mavros.extended-state.missing",
             "MAVROS extended state has not been observed", 1);
  } else if (!health_extended_fresh) {
    addFault(&payload, "mavros.extended-state.stale",
             "MAVROS extended state exceeded its freshness limit", 1);
  }

  if (truth.mocap_input.state ==
      xgc2_ros1_robot_adapter::MocapInputState::kInvalid) {
    addFault(&payload, "mocap.input.invalid",
             "Mocap pose failed finite or unit-quaternion validation "
             "(total_invalid=" +
                 std::to_string(truth.mocap_input.invalid_sample_count) + ")",
             2);
  } else if (truth.mocap_input.invalid_sample_count >
             reported_invalid_mocap_pose_count_) {
    const std::uint64_t interval_invalid =
        truth.mocap_input.invalid_sample_count -
        reported_invalid_mocap_pose_count_;
    addFault(&payload, "mocap.input.invalid_observed",
             "Transient invalid mocap poses observed since last health tick "
             "(window_invalid=" +
                 std::to_string(interval_invalid) + ", total_invalid=" +
                 std::to_string(truth.mocap_input.invalid_sample_count) + ")",
             1);
  }
  if (publish_vision_ &&
      truth.vision_output ==
          xgc2_ros1_robot_adapter::VisionOutputState::kPublishingInvalid) {
    addFault(&payload, "vision.output.invalid",
             "Publishing Canonical Invalid NaN pose on MAVROS vision_pose", 2);
  }
  if (airborne_freeze_state_ == AirborneFreezeState::kSuppressedFrozen) {
    addFault(&payload, "mocap.vision.injection_suppressed",
             "Airborne mocap pose freeze active; suppressing canonical pose "
             "and MAVROS vision_pose output",
             2);
  } else if (airborne_freeze_state_ ==
             AirborneFreezeState::kLatchedUntilDisarm) {
    std::ostringstream detail;
    detail << std::fixed << std::setprecision(3)
           << "Airborne mocap recovery jump exceeded limit (pos_jump_m="
           << airborne_latch_pos_jump_m_
           << ", att_jump_rad=" << airborne_latch_att_jump_rad_
           << "); canonical pose and MAVROS vision_pose latched off until "
              "disarm";
    addFault(&payload, "mocap.vision.injection_suppressed", detail.str(), 2);
  }
  if (payload.positioning().state() !=
          xgc::semantic::common::v1::PositioningHealth::
              POSITIONING_STATE_TIMED_OUT &&
      truth.mocap_input.timeout_transition_count >
          reported_timeout_transition_count_) {
    const std::uint64_t interval_timeouts =
        truth.mocap_input.timeout_transition_count -
        reported_timeout_transition_count_;
    addFault(&payload, "mocap.position.timeout_observed",
             "Transient VRPN positioning timeout recovered since last health "
             "tick (window_timeouts=" +
                 std::to_string(interval_timeouts) + ", total_timeouts=" +
                 std::to_string(truth.mocap_input.timeout_transition_count) +
                 ")",
             1);
  }
  if (truth.mocap_input.attitude_diverged) {
    addFault(&payload, "mocap.attitude.divergence",
             "Mocap attitude diverges from the flight controller orientation",
             2);
  } else if (truth.mocap_input.attitude_divergence_count >
             reported_attitude_divergence_count_) {
    const std::uint64_t interval_div =
        truth.mocap_input.attitude_divergence_count -
        reported_attitude_divergence_count_;
    addFault(&payload, "mocap.attitude.divergence_observed",
             "Transient mocap attitude divergence observed since last health "
             "tick (window_divergences=" +
                 std::to_string(interval_div) + ", total_divergences=" +
                 std::to_string(truth.mocap_input.attitude_divergence_count) +
                 ")",
             1);
  }

  using EstState = xgc2_ros1_robot_adapter::EstimatorHealthState;
  if (truth.estimator_health.state == EstState::kStale) {
    addFault(&payload, "estimator.status.stale",
             "MAVROS estimator status exceeded its freshness limit", 1);
  } else if (truth.estimator_health.state == EstState::kDegraded) {
    for (const auto &flag : truth.estimator_health.active_degraded_flags) {
      if (flag == "attitude_unhealthy") {
        addFault(&payload, "estimator.attitude.unhealthy",
                 "PX4 estimator reports unhealthy attitude flag", 2);
      } else if (flag == "const_pos_mode") {
        addFault(&payload, "estimator.const_pos_mode",
                 "PX4 estimator reports constant-position mode flag", 2);
      } else if (flag == "gps_glitch") {
        addFault(&payload, "estimator.gps_glitch",
                 "PX4 estimator reports GPS glitch flag", 2);
      } else if (flag == "accel_error") {
        addFault(&payload, "estimator.accel_error",
                 "PX4 estimator reports accelerometer error flag", 2);
      }
    }
  } else if (truth.estimator_health.degraded_sample_count >
             reported_estimator_degraded_count_) {
    const std::uint64_t interval_degraded =
        truth.estimator_health.degraded_sample_count -
        reported_estimator_degraded_count_;
    addFault(&payload, "estimator.degraded_observed",
             "Transient degraded MAVLink #230 flags observed since last "
             "health tick (window_degraded=" +
                 std::to_string(interval_degraded) + ", total_degraded=" +
                 std::to_string(truth.estimator_health.degraded_sample_count) +
                 ")",
             1);
  }

  const auto pos_state = payload.positioning().state();
  if (online &&
      pos_state == xgc::semantic::common::v1::PositioningHealth::
                       POSITIONING_STATE_TIMED_OUT) {
    payload.set_summary("VRPN positioning is unavailable");
  } else if (online && airborne_freeze_state_ ==
                           AirborneFreezeState::kLatchedUntilDisarm) {
    payload.set_summary(
        "Mocap vision injection latched off after recovery jump until disarm");
  } else if (online && airborne_freeze_state_ ==
                           AirborneFreezeState::kSuppressedFrozen) {
    payload.set_summary(
        "VRPN positioning is frozen; suppressing airborne vision injection");
  } else if (online &&
             truth.mocap_input.state ==
                 xgc2_ros1_robot_adapter::MocapInputState::kInvalid) {
    payload.set_summary(
        publish_vision_ &&
                truth.vision_output ==
                    xgc2_ros1_robot_adapter::VisionOutputState::kPublishingInvalid
            ? "VRPN mocap input is invalid; publishing "
              "Canonical Invalid vision pose"
            : "VRPN mocap input is invalid");
  } else if (online &&
             pos_state == xgc::semantic::common::v1::PositioningHealth::
                              POSITIONING_STATE_FROZEN) {
    payload.set_summary("VRPN positioning data is frozen");
  } else if (online && truth.mocap_input.attitude_diverged) {
    payload.set_summary("Mocap attitude diverges from flight controller");
  } else if (online && truth.estimator_health.state == EstState::kDegraded) {
    payload.set_summary("PX4 estimator reports degraded health flags");
  }
  return payload;
}

void RobotRuntime::advanceReportedHealthCountersLocked(
    const xgc2_ros1_robot_adapter::Px4HealthTruth &truth) {
  reported_invalid_mocap_pose_count_ = truth.mocap_input.invalid_sample_count;
  reported_timeout_transition_count_ =
      truth.mocap_input.timeout_transition_count;
  reported_attitude_divergence_count_ =
      truth.mocap_input.attitude_divergence_count;
  reported_estimator_degraded_count_ =
      truth.estimator_health.degraded_sample_count;
}

std::pair<bool, std::string> RobotRuntime::DescribeHealth() {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto health = healthLocked(std::chrono::steady_clock::now());
  return {health.online(), health.summary()};
}

xgc2_ros1_robot_adapter::Px4HealthTruth RobotRuntime::HealthTruth() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return healthTruthLocked(std::chrono::steady_clock::now());
}

void RobotRuntime::emitPx4PeriodicLocked(
    SteadyTimePoint now,
    std::vector<xgc::robot::v1::RobotMessage> *messages) {
  const bool needs_flight = status_demand_.count("state.flight") ||
                            status_demand_.count("diagnostic.offboard-input");
  bool flight_state_fresh = false, flight_extended_fresh = false;
  if (needs_flight) {
    const double flight_stale_after = channelStaleAfterSeconds(profile_id_, "state.flight");
    flight_state_fresh = has_mavros_state_ &&
        sourceIsFresh(mavros_state_last_seen_, now, flight_stale_after);
    flight_extended_fresh = has_mavros_extended_state_ &&
        sourceIsFresh(mavros_extended_state_last_seen_, now, flight_stale_after);
  }

  if (channelEnabled("state.health") && shouldEmitLocked("state.health", now)) {
    const auto truth = healthTruthLocked(now);
    auto payload = healthLocked(now, &truth);
    const ros::Time stamp =
        has_mavros_state_ ? mavros_state_.header.stamp : ros::Time();
    messages->push_back(makeEnvelopeLocked("state.health", stamp, payload));
    recordOutputLocked("state.health");
    advanceReportedHealthCountersLocked(truth);
  }

  // An unobserved source has no flight state. Publishing default false/empty
  // fields would turn unknown ARM/MODE into fresh semantic measurements.
  if (has_mavros_state_ && flight_mode_valid_ && channelEnabled("state.flight") &&
      shouldEmitLocked("state.flight", now)) {
    xgc::semantic::aerial::v1::FlightStatus payload;
    payload.set_connected(flight_state_fresh && mavros_state_.connected);
    payload.set_armed(flight_state_fresh && mavros_state_.armed);
    payload.set_mode(flight_state_fresh ? mavros_state_.mode : std::string());
    payload.set_system_status(flight_state_fresh ? mavros_state_.system_status
                                                 : 0u);
    payload.set_landed_state(
        flight_extended_fresh ? mavros_extended_state_.landed_state : 0u);
    const ros::Time stamp =
        has_mavros_state_ ? mavros_state_.header.stamp : ros::Time();
    messages->push_back(makeEnvelopeLocked("state.flight", stamp, payload));
    recordOutputLocked("state.flight");
  }

  if (forced_channel_.empty() && channelRequired("diagnostic.offboard-input") &&
      (status_demand_.count("diagnostic.offboard-input") ||
       status_demand_.count("diagnostic.stream-health"))) {
    recordSourceLocked("diagnostic.offboard-input", now);
  }
  if (channelEnabled("diagnostic.offboard-input") &&
      shouldEmitLocked("diagnostic.offboard-input", now)) {
    xgc::semantic::aerial::v1::OffboardInputStatus payload;
    const auto local_it = sources_.find("setpoint.local");
    const auto attitude_it = sources_.find("setpoint.attitude");
    const bool local_seen = has_local_setpoint_ && local_it != sources_.end() &&
                            local_it->second.last_seen != SteadyTimePoint{};
    const bool attitude_seen = has_attitude_setpoint_ &&
                               attitude_it != sources_.end() &&
                               attitude_it->second.last_seen != SteadyTimePoint{};
    const bool use_local =
        local_seen && (!attitude_seen || local_it->second.last_seen >=
                                             attitude_it->second.last_seen);
    const bool has_setpoint = local_seen || attitude_seen;
    const std::string active_channel =
        use_local ? "setpoint.local"
                  : (attitude_seen ? "setpoint.attitude" : std::string());
    bool setpoint_valid = false;
    if (use_local) {
      const auto fields = localSetpointValidFields(local_setpoint_.type_mask);
      setpoint_valid =
          localCoordinateFrame(local_setpoint_.coordinate_frame) !=
              xgc::semantic::aerial::v1::LOCAL_COORDINATE_FRAME_UNSPECIFIED &&
          fields != 0 && finiteLocalSetpoint(local_setpoint_, fields);
    } else if (attitude_seen) {
      const auto fields = attitudeSetpointValidFields(attitude_setpoint_.type_mask);
      setpoint_valid = fields != 0 && finiteAttitudeSetpoint(attitude_setpoint_, fields);
    }
    const auto active_it = use_local ? local_it : attitude_it;
    const bool setpoint_fresh =
        has_setpoint && sourceIsFresh(active_it->second.last_seen, now,
                                      offboard_source_timeout_seconds_);
    const double source_rate =
        has_setpoint ? active_it->second.source_rate_hz : 0.0;

    payload.set_active_setpoint_channel(active_channel);
    payload.set_source_rate_hz(source_rate);
    if (has_setpoint)
      payload.set_source_age_ms(sourceAgeMillisLocked(active_channel, now));

    if (!has_mavros_state_) {
      addBlocker(&payload, "mavros.state.missing",
                 "MAVROS state has not been observed", 2);
    } else if (!flight_state_fresh) {
      addBlocker(&payload, "mavros.state.stale",
                 "MAVROS state exceeded its freshness limit", 2);
    } else if (!mavros_state_.connected) {
      addBlocker(&payload, "mavros.autopilot.disconnected",
                 "MAVROS is not connected to the autopilot", 2);
    }
    if (!has_setpoint) {
      addBlocker(&payload, "offboard.setpoint.missing",
                 "No local or attitude setpoint has been observed", 2);
    } else if (!setpoint_valid) {
      addBlocker(&payload, "offboard.setpoint.invalid",
                 "Latest setpoint has invalid fields or coordinate frame", 2);
    } else if (!setpoint_fresh) {
      addBlocker(&payload, "offboard.setpoint.stale",
                 "Latest setpoint exceeded the configured source timeout", 2);
    } else if (source_rate < offboard_minimum_rate_hz_) {
      addBlocker(&payload, "offboard.setpoint.rate-low",
                 "Setpoint rate is below the configured minimum", 2);
    }
    payload.set_ready(has_mavros_state_ && flight_state_fresh &&
                      mavros_state_.connected && has_setpoint &&
                      setpoint_valid && setpoint_fresh &&
                      source_rate >= offboard_minimum_rate_hz_);
    const ros::Time stamp =
        use_local
            ? local_setpoint_.header.stamp
            : (attitude_seen ? attitude_setpoint_.header.stamp : ros::Time());
    messages->push_back(
        makeEnvelopeLocked("diagnostic.offboard-input", stamp, payload));
    recordOutputLocked("diagnostic.offboard-input");
  }
}

void RobotRuntime::emitStreamHealthLocked(
    SteadyTimePoint now,
    std::vector<xgc::robot::v1::RobotMessage> *messages) {
  if (!channelEnabled("diagnostic.stream-health") ||
      !shouldEmitLocked("diagnostic.stream-health", now)) {
    return;
  }
  contract::ChannelMetadata health_channel{};
  if (!InstalledContract().channelMetadata(profile_id_, "diagnostic.stream-health",
                                 &health_channel)) {
    throw std::logic_error("stream-health descriptor is missing");
  }
  xgc::semantic::common::v1::StreamHealthReport report;
  for (std::size_t index = 0u; index < health_channel.observes_count; ++index) {
    const std::string channel_id = health_channel.observes[index];
    if (!publish_vision_ && channel_id == "state.vision.pose")
      continue;
    auto source_it = sources_.find(channel_id);
    if (source_it == sources_.end()) {
      throw std::logic_error("observed semantic source was not installed: " +
                             channel_id);
    }
    auto &source = source_it->second;
    if (source.window_started == SteadyTimePoint{})
      source.window_started = now;
    const double elapsed =
        now >= source.window_started
            ? std::chrono::duration<double>(now - source.window_started).count()
            : 0.0;
    if (elapsed > 0.0) {
      source.source_rate_hz =
          static_cast<double>(source.source_samples) / elapsed;
      source.output_rate_hz =
          static_cast<double>(source.output_samples) / elapsed;
    }
    source.source_samples = 0;
    source.output_samples = 0;
    source.window_started = now;

    auto *payload = report.add_channels();
    payload->set_channel_id(channel_id);
    payload->set_source_rate_hz(source.source_rate_hz);
    payload->set_output_rate_hz(source.output_rate_hz);
    payload->set_dropped_samples(source.dropped_samples);
    payload->set_source_age_ms(sourceAgeMillisLocked(channel_id, now));
    payload->set_stale(
        !sourceIsFresh(source.last_seen, now, source.stale_after_seconds));
  }
  messages->push_back(
      makeEnvelopeLocked("diagnostic.stream-health", ros::Time(), report));
}

} // namespace xgc_px4_multirotor_ros1_adapter
