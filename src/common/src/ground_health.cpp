#include "xgc2_ros1_robot_adapter/ground_health.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iterator>
#include <limits>

namespace xgc2_ros1_robot_adapter {
namespace {

bool fail(std::string *error, const std::string &message) {
  if (error != nullptr)
    *error = message;
  return false;
}

bool parseFiniteDouble(const std::string &value, double *output) {
  if (output == nullptr || value.empty())
    return false;
  errno = 0;
  char *end = nullptr;
  const double parsed = std::strtod(value.c_str(), &end);
  if (errno != 0 || end == value.c_str() || end == nullptr || *end != '\0' ||
      !std::isfinite(parsed)) {
    return false;
  }
  *output = parsed;
  return true;
}

std::uint64_t ageMillis(double now_seconds, double observed_seconds) {
  if (!std::isfinite(now_seconds) || !std::isfinite(observed_seconds) ||
      now_seconds < observed_seconds) {
    return 0u;
  }
  const double milliseconds = (now_seconds - observed_seconds) * 1000.0;
  if (milliseconds >=
      static_cast<double>(std::numeric_limits<std::uint64_t>::max())) {
    return std::numeric_limits<std::uint64_t>::max();
  }
  const double rounded = std::floor(std::max(0.0, milliseconds) + 0.5);
  if (rounded >=
      static_cast<double>(std::numeric_limits<std::uint64_t>::max())) {
    return std::numeric_limits<std::uint64_t>::max();
  }
  return static_cast<std::uint64_t>(rounded);
}

} // namespace

bool parseBatteryCurve(const char *const *entries, std::size_t count,
                       std::vector<BatteryCurvePoint> *curve,
                       std::string *error) {
  if (curve == nullptr)
    return fail(error, "battery curve output is required");
  curve->clear();
  if (entries == nullptr || count == 0u)
    return true;
  if (count < 2u)
    return fail(error, "battery curve requires at least two points");

  for (std::size_t index = 0u; index < count; ++index) {
    const std::string entry(entries[index] == nullptr ? "" : entries[index]);
    const std::size_t separator = entry.find('=');
    if (separator == std::string::npos || separator == 0u ||
        separator + 1u >= entry.size() ||
        entry.find('=', separator + 1u) != std::string::npos) {
      return fail(error, "battery curve points must use voltage=percentage");
    }
    BatteryCurvePoint point;
    if (!parseFiniteDouble(entry.substr(0u, separator), &point.voltage_v) ||
        !parseFiniteDouble(entry.substr(separator + 1u), &point.percentage)) {
      return fail(error, "battery curve contains a non-finite point");
    }
    if (point.percentage < 0.0 || point.percentage > 1.0)
      return fail(error, "battery curve percentage must be within [0,1]");
    if (!curve->empty()) {
      const auto &previous = curve->back();
      if (point.voltage_v <= previous.voltage_v)
        return fail(error, "battery curve voltages must increase strictly");
      if (point.percentage < previous.percentage)
        return fail(error, "battery curve percentages must not decrease");
    }
    curve->push_back(point);
  }
  return true;
}

bool batteryPercentage(const std::vector<BatteryCurvePoint> &curve,
                       double voltage_v, double *percentage) {
  if (percentage == nullptr || curve.size() < 2u || !std::isfinite(voltage_v))
    return false;
  if (voltage_v <= curve.front().voltage_v) {
    *percentage = curve.front().percentage;
    return true;
  }
  if (voltage_v >= curve.back().voltage_v) {
    *percentage = curve.back().percentage;
    return true;
  }
  for (std::size_t index = 1u; index < curve.size(); ++index) {
    const auto &upper = curve[index];
    if (voltage_v > upper.voltage_v)
      continue;
    const auto &lower = curve[index - 1u];
    const double ratio =
        (voltage_v - lower.voltage_v) / (upper.voltage_v - lower.voltage_v);
    *percentage =
        lower.percentage + ratio * (upper.percentage - lower.percentage);
    return true;
  }
  return false;
}

bool BatteryVoltageFilter::update(double voltage_v, double now, double *output) {
  if (output == nullptr || !std::isfinite(voltage_v) || voltage_v <= 0.0 ||
      !std::isfinite(now)) {
    samples_.clear();
    return false;
  }
  // Forget an old pack/readout after a source gap or clock discontinuity.
  if (samples_.empty() || now <= last_seconds_ || now - last_seconds_ > 5.0) {
    samples_.clear();
    filtered_v_ = voltage_v;
  }
  samples_.push_back(voltage_v);
  if (samples_.size() > 3u) samples_.pop_front();
  auto sorted = samples_;
  std::sort(sorted.begin(), sorted.end());
  const double median = sorted[sorted.size() / 2u];
  if (samples_.size() > 1u) {
    const double alpha = -std::expm1(-(now - last_seconds_) / 10.0);
    filtered_v_ += alpha * (median - filtered_v_);
  }
  last_seconds_ = now;
  *output = filtered_v_;
  return true;
}

bool validPositioningHealthConfig(const PositioningHealthConfig &config,
                                  std::string *error) {
  if (config.frame_number < 1u || config.frame_number > 999u)
    return fail(error, "positioning frame number must be between 1 and 999");
  if (!std::isfinite(config.comparison_threshold_m) ||
      config.comparison_threshold_m < 1.0e-10 ||
      config.comparison_threshold_m > 10.0)
    return fail(error,
                "positioning comparison threshold must be between 1e-10 and 10 metres");
  if (!std::isfinite(config.timeout_seconds) || config.timeout_seconds <= 0.0)
    return fail(error, "positioning timeout must be positive");
  return true;
}

bool parsePositioningHealthConfig(
    const std::map<std::string, std::string> &parameters,
    PositioningHealthConfig *config, std::string *error) {
  if (config == nullptr)
    return fail(error, "positioning health configuration output is required");
  const auto frames = parameters.find("positioning_frame_number");
  const auto threshold =
      parameters.find("positioning_comparison_threshold_m");
  if (frames == parameters.end() || threshold == parameters.end()) {
    return fail(
        error,
        "positioning_frame_number and positioning_comparison_threshold_m are required");
  }
  PositioningHealthConfig candidate;
  try {
    std::size_t parsed = 0u;
    const unsigned long long value = std::stoull(frames->second, &parsed, 10);
    if (parsed != frames->second.size())
      return fail(error, "positioning frame number is not canonical");
    candidate.frame_number = static_cast<std::size_t>(value);
    parsed = 0u;
    candidate.comparison_threshold_m = std::stod(threshold->second, &parsed);
    if (parsed != threshold->second.size())
      return fail(error, "positioning comparison threshold is not canonical");
  } catch (const std::exception &) {
    return fail(error, "positioning health parameters are not canonical numbers");
  }
  // Default to a 1.0 s monotonic freshness boundary (callers may widen from profile stale timeout).
  candidate.timeout_seconds = 1.0;
  if (!validPositioningHealthConfig(candidate, error))
    return false;
  *config = candidate;
  return true;
}

double monotonicPositioningNowSeconds() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

PositioningHealthWindow::PositioningHealthWindow(PositioningHealthConfig config)
    : config_(config), registers_(config.frame_number + 1u) {}

void PositioningHealthWindow::recordPose(double observed_seconds, double x,
                                         double y, double z) {
  if (!std::isfinite(observed_seconds) || !std::isfinite(x) ||
      !std::isfinite(y) || !std::isfinite(z)) {
    return;
  }
  if (has_observation_ && observed_seconds < last_observed_seconds_) {
    first_ = retained_ = 0u;
    active_ = false;
    comparison_metric_m_ = 0.0;
  }
  last_observed_seconds_ = observed_seconds;
  has_observation_ = true;
  const std::array<double, 3> newest{{x, y, z}};
  registers_[(first_ + retained_) % registers_.size()] = newest;
  ++retained_;

  // XGC1 evaluates after frame_number retained samples plus the newest frame,
  // then removes the oldest frame. Keep this order exactly.
  if (retained_ <= config_.frame_number) {
    active_ = false;
    comparison_metric_m_ = 0.0;
    return;
  }
  active_ = false;
  comparison_metric_m_ = 0.0;
  const double threshold_squared =
      config_.comparison_threshold_m * config_.comparison_threshold_m;
  for (std::size_t axis = 0u; axis < newest.size(); ++axis) {
    double sum_squared_difference = 0.0;
    std::size_t index = first_;
    for (std::size_t sample = 0u; sample < retained_; ++sample) {
      const double difference = registers_[index][axis] - newest[axis];
      sum_squared_difference += difference * difference;
      if (++index == registers_.size()) index = 0u;
    }
    comparison_metric_m_ =
        std::max(comparison_metric_m_, std::sqrt(sum_squared_difference));
    // XGC1 physical PX4 and UGV modules enable the single-axis check: natural
    // variation on any axis proves that the source is not replaying one pose.
    active_ = active_ || sum_squared_difference > threshold_squared;
  }
  if (++first_ == registers_.size()) first_ = 0u;
  --retained_;
}

PositioningHealthResult
PositioningHealthWindow::evaluate(double now_seconds) const {
  PositioningHealthResult result;
  result.comparison_metric_m = comparison_metric_m_;
  result.sample_count = retained_;
  result.state = PositioningHealthState::kTimedOut;
  result.reason = PositioningHealthReason::kVrpnTimeout;
  if (!has_observation_ || !std::isfinite(now_seconds) ||
      now_seconds < last_observed_seconds_)
    return result;
  result.observed_age_ms = ageMillis(now_seconds, last_observed_seconds_);
  if (now_seconds - last_observed_seconds_ >= config_.timeout_seconds)
    return result;
  result.state = active_ ? PositioningHealthState::kActive
                         : PositioningHealthState::kFrozen;
  result.reason = active_
                      ? PositioningHealthReason::kWindowVariationObserved
                      : PositioningHealthReason::kRepeatFrameWindowFrozen;
  return result;
}

const char *mocapInputStateName(MocapInputState state) {
  switch (state) {
  case MocapInputState::kUnobserved:
    return "UNOBSERVED";
  case MocapInputState::kActive:
    return "ACTIVE";
  case MocapInputState::kFrozen:
    return "FROZEN";
  case MocapInputState::kTimedOut:
    return "TIMED_OUT";
  case MocapInputState::kInvalid:
    return "INVALID";
  }
  return "UNSPECIFIED";
}

const char *visionOutputStateName(VisionOutputState state) {
  switch (state) {
  case VisionOutputState::kDisabled:
    return "DISABLED";
  case VisionOutputState::kUnobserved:
    return "UNOBSERVED";
  case VisionOutputState::kPublishingValid:
    return "PUBLISHING_VALID";
  case VisionOutputState::kPublishingInvalid:
    return "PUBLISHING_INVALID";
  }
  return "UNSPECIFIED";
}

const char *estimatorHealthStateName(EstimatorHealthState state) {
  switch (state) {
  case EstimatorHealthState::kUnobserved:
    return "UNOBSERVED";
  case EstimatorHealthState::kStale:
    return "STALE";
  case EstimatorHealthState::kHealthy:
    return "HEALTHY";
  case EstimatorHealthState::kDegraded:
    return "DEGRADED";
  }
  return "UNSPECIFIED";
}

Px4HealthTruth evaluatePx4HealthTruth(const Px4HealthTruthInput &input) {
  Px4HealthTruth truth;
  truth.mocap_input.positioning = input.positioning;
  truth.mocap_input.latest_sample_invalid = input.latest_mocap_invalid;
  truth.mocap_input.invalid_sample_count = input.invalid_mocap_count;
  truth.mocap_input.timeout_transition_count = input.timeout_transition_count;
  truth.mocap_input.attitude_divergence_count = input.attitude_divergence_count;
  truth.mocap_input.attitude_divergence_rad = input.attitude_divergence_rad;
  truth.mocap_input.attitude_diverged = input.attitude_diverged;

  if (!input.mocap_observed) {
    truth.mocap_input.state = MocapInputState::kUnobserved;
  } else if (input.mocap_input_timed_out) {
    truth.mocap_input.state = MocapInputState::kTimedOut;
  } else if (input.latest_mocap_invalid) {
    truth.mocap_input.state = MocapInputState::kInvalid;
  } else if (input.positioning.state == PositioningHealthState::kTimedOut) {
    truth.mocap_input.state = MocapInputState::kTimedOut;
  } else if (input.positioning.state == PositioningHealthState::kFrozen) {
    truth.mocap_input.state = MocapInputState::kFrozen;
  } else {
    truth.mocap_input.state = MocapInputState::kActive;
  }

  truth.vision_output = input.vision_output_enabled
                            ? input.vision_output_state
                            : VisionOutputState::kDisabled;

  truth.estimator_health.flags = input.estimator_flags;
  truth.estimator_health.degraded_sample_count = input.estimator_degraded_count;
  if (!input.estimator_flags.observed) {
    truth.estimator_health.state = EstimatorHealthState::kUnobserved;
  } else if (input.estimator_flags.stale) {
    truth.estimator_health.state = EstimatorHealthState::kStale;
  } else {
    if (!input.estimator_flags.attitude_ok) {
      truth.estimator_health.active_degraded_flags.emplace_back(
          "attitude_unhealthy");
    }
    if (input.estimator_flags.const_pos_mode) {
      truth.estimator_health.active_degraded_flags.emplace_back(
          "const_pos_mode");
    }
    if (input.estimator_flags.gps_glitch) {
      truth.estimator_health.active_degraded_flags.emplace_back("gps_glitch");
    }
    if (input.estimator_flags.accel_error) {
      truth.estimator_health.active_degraded_flags.emplace_back("accel_error");
    }
    truth.estimator_health.state =
        truth.estimator_health.active_degraded_flags.empty()
            ? EstimatorHealthState::kHealthy
            : EstimatorHealthState::kDegraded;
  }

  truth.ev_fusion_state = "UNKNOWN";
  return truth;
}

} // namespace xgc2_ros1_robot_adapter
