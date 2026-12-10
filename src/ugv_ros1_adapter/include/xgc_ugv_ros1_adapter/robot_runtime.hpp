#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/AccelStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Float32.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt32.h>
#include <ugv_reset_msgs/ResetResult.h>
#include <ugv_reset_msgs/ResetSession.h>

#include "xgc/robot/v1/message.pb.h"
#include "xgc/semantic/common/v1/acceleration.pb.h"
#include "xgc/semantic/common/v1/telemetry.pb.h"
#include "xgc/semantic/ground/v1/chassis.pb.h"
#include "xgc2_ros1_robot_adapter/ground_health.hpp"
#include "xgc2_ros1_robot_adapter/localization_projection.hpp"
#include "xgc2_ros1_robot_adapter/zenoh_localization_input.hpp"
#include "xgc2_ros1_robot_adapter/robot_domain.hpp"
#include "xgc_ugv_ros1_adapter/variant.hpp"

namespace xgc_ugv_ros1_adapter {

std::string topicName(const std::string &robot_namespace,
                      const std::string &relative_name);
bool validRobotNamespace(const std::string &value, std::string *error);
bool validMocapRigidBodyName(const std::string &value, std::string *error);
bool resolveMotionCommandTopic(
    const UgvVariant &variant,
    const xgc2_ros1_robot_adapter::RobotConfig &config, std::string *topic,
    std::string *error);
using SteadyTimePoint = std::chrono::steady_clock::time_point;
bool sourceIsFresh(SteadyTimePoint last_seen, SteadyTimePoint now,
                   double stale_after_seconds);
struct StreamRateEstimate {
  double source_rate_hz = 0.0;
  double output_rate_hz = 0.0;
};
StreamRateEstimate updateStreamRateEstimate(
    const StreamRateEstimate &previous, std::uint64_t source_samples,
    std::uint64_t output_samples, double elapsed_seconds, bool source_fresh);
// One stream-health emit: `close` tells whether the observation window ended
// and its sample counters restart. A window of zero seconds ends at every emit.
struct StreamRateWindow {
  StreamRateEstimate rates;
  bool close = false;
};
StreamRateWindow updateStreamRateWindow(
    const StreamRateEstimate &previous, std::uint64_t source_samples,
    std::uint64_t output_samples, double elapsed_seconds, bool source_fresh,
    double window_seconds);
double vrpnForwardSpeedMetersPerSecond(
    double velocity_x, double velocity_y, double velocity_z,
    double orientation_x, double orientation_y, double orientation_z,
    double orientation_w);
xgc::semantic::ground::v1::ChassisStatus::ControlMode
chassisControlMode(std::uint8_t native_mode);
xgc::semantic::common::v1::AccelerationEstimate
vrpnAccelerationEstimate(const geometry_msgs::AccelStamped &message);

// The chassis state word a Scout publishes: control mode, base state, fault.
struct ChassisState {
  unsigned control_mode = 0;
  unsigned base_state = 0;
  unsigned fault_code = 0;
};

std::uint32_t packChassisState(unsigned control_mode, unsigned base_state,
                               unsigned fault_code);
bool unpackChassisState(std::uint32_t word, ChassisState *out);
// Checks that the installed profiles of this robot type bind the topics,
// payloads and operations the runtime implements.
bool validateNativeProfileContract(const UgvVariant &variant,
                                   std::string *error);
class ResetObservationHarness;

class RobotRuntime : public std::enable_shared_from_this<RobotRuntime> {
public:
  using EnvelopeEmitter = std::function<void(xgc::robot::v1::RobotMessage)>;

  static std::shared_ptr<RobotRuntime>
  Create(const UgvVariant &variant, ros::NodeHandle node_handle,
         const xgc2_ros1_robot_adapter::RobotConfig &config,
         EnvelopeEmitter emitter, std::string *error);

  ~RobotRuntime();

  // Synchronously fences every ROS callback. After Stop returns no telemetry
  // item can be emitted by this runtime.
  void Stop();

  const std::string &robotId() const { return robot_id_; }
  const std::string &profileId() const { return profile_id_; }
  bool channelEnabled(const std::string &channel_id) const;

  void emitPeriodic();
  void SetStatusDemand(const std::set<std::string> &channels);
  std::pair<bool, std::string> DescribeHealth();

private:
  friend class ResetObservationHarness;
  friend class StatusDemandHarness;

  class CallbackGuard {
  public:
    explicit CallbackGuard(RobotRuntime *runtime);
    ~CallbackGuard();
    explicit operator bool() const { return active_; }

  private:
    RobotRuntime *runtime_;
    std::size_t epoch_ = 0;
    bool active_;
  };
  class StatusUpdateGuard {
  public:
    explicit StatusUpdateGuard(RobotRuntime *runtime);
    ~StatusUpdateGuard();
    explicit operator bool() const { return active_; }
  private:
    RobotRuntime *runtime_;
    bool active_;
  };

  struct ResetSessionSlot {
    bool present = false;
    std::uint32_t session = 0;
    std::uint8_t phase = 0;
    ros::Time source_stamp;
  };

  struct ResetResultSlot {
    bool present = false;
    std::uint32_t session = 0;
    std::uint32_t outcome = 0;
    std::uint32_t reason = 0;
    double final_planar_error_m = 0.0;
    double final_yaw_error_rad = 0.0;
    double duration_s = 0.0;
    std::string detail;
    ros::Time source_stamp;
  };

  struct ResetTuple {
    bool valid = false;
    std::uint32_t generation = 0;
    int phase = 0;
    bool matched = false;
    int outcome = 0;
    int reason = 0;
  };

  struct SourceTracker {
    SteadyTimePoint last_seen{};
    SteadyTimePoint window_started{};
    ros::WallTime last_observed_wall;
    std::uint64_t source_samples = 0;
    std::uint64_t output_samples = 0;
    std::uint64_t dropped_samples = 0;
    double source_rate_hz = 0.0;
    double output_rate_hz = 0.0;
    double stale_after_seconds = 1.0;
  };

  RobotRuntime(const UgvVariant &variant, ros::NodeHandle node_handle,
               std::string robot_id, std::string profile_id,
               std::string robot_namespace,
               std::set<std::string> enabled_channels,
               std::set<std::string> required_channels,
               std::string mocap_rigid_body, std::string pose_endpoint,
               std::string vrpn_velocity_endpoint,
               std::string vrpn_acceleration_endpoint,
               std::string canonical_pose_endpoint,
               std::string canonical_velocity_endpoint,
               std::string canonical_acceleration_endpoint,
               xgc2_ros1_robot_adapter::LocalizationProjectionConfig localization,
               xgc2_ros1_robot_adapter::ZenohLocalizationConfig zenoh_localization,
               std::string command_velocity_endpoint, std::string imu_endpoint,
               std::string voltage_endpoint, std::string chassis_state_endpoint,
               std::string controller_status_endpoint,
               std::string reset_session_endpoint,
               std::string reset_result_endpoint,
               xgc2_ros1_robot_adapter::PositioningHealthConfig positioning_config,
               std::vector<xgc2_ros1_robot_adapter::BatteryCurvePoint> battery_curve,
               EnvelopeEmitter emitter);

  bool install(std::string *error);
  std::set<std::string> statusInputs(const std::set<std::string> &channels) const;
  std::vector<std::string> reconcileOptionalSources(const std::set<std::string> &needed);
  void clearRetiredSourceLocked(const std::string &channel);
  bool beginCallback(std::size_t *epoch);
  void endCallback(std::size_t epoch);
  bool beginStatusUpdate();
  void endStatusUpdate();
  bool shouldEmitLocked(const std::string &channel_id,
                        SteadyTimePoint now);
  xgc::robot::v1::RobotMessage
  makeEnvelopeLocked(const std::string &channel_id,
                     const ros::Time &source_stamp,
                     const google::protobuf::Message &payload,
                     const xgc::v1::TimePoint *source_time = nullptr);
  void emit(std::vector<xgc::robot::v1::RobotMessage> messages);
  void ensureSourceLocked(const std::string &endpoint,
                          double stale_after_seconds);
  void recordSourceLocked(const std::string &endpoint,
                          SteadyTimePoint now);
  void recordOutputLocked(const std::string &endpoint);
  bool sourceFreshLocked(const std::string &endpoint,
                         SteadyTimePoint now) const;
  std::uint64_t sourceAgeMillisLocked(const std::string &endpoint,
                                      SteadyTimePoint now) const;

  void poseCallback(const geometry_msgs::PoseStamped::ConstPtr &message,
                    const xgc::v1::TimePoint *source_time = nullptr);
  void zenohPoseCallback(const xgc2_ros1_robot_adapter::ZenohPoseSample &sample);
  bool installZenohLocalization(std::string *error);
  void vrpnVelocityCallback(
      const geometry_msgs::TwistStamped::ConstPtr &message,
      const xgc::v1::TimePoint *source_time = nullptr,
      bool angular_valid = true);
  void vrpnAccelerationCallback(
      const geometry_msgs::AccelStamped::ConstPtr &message,
      const xgc::v1::TimePoint *source_time = nullptr);
  void zenohVelocityCallback(
      const xgc2_ros1_robot_adapter::ZenohVelocitySample &sample);
  void zenohAccelerationCallback(
      const xgc2_ros1_robot_adapter::ZenohAccelerationSample &sample);
  void commandVelocityCallback(const geometry_msgs::Twist::ConstPtr &message);
  void imuCallback(const sensor_msgs::Imu::ConstPtr &message);
  void voltageCallback(const std_msgs::Float32::ConstPtr &message);
  void chassisStateCallback(const std_msgs::UInt32::ConstPtr &message);
  void controllerStatusCallback(const std_msgs::String::ConstPtr &message);
  void resetSessionCallback(
      const ugv_reset_msgs::ResetSession::ConstPtr &message);
  void resetResultCallback(
      const ugv_reset_msgs::ResetResult::ConstPtr &message);
  void noteResetSessionLocked(const ugv_reset_msgs::ResetSession &message,
                              SteadyTimePoint now,
                              std::vector<xgc::robot::v1::RobotMessage> *output);
  void noteResetResultLocked(const ugv_reset_msgs::ResetResult &message,
                             SteadyTimePoint now,
                             std::vector<xgc::robot::v1::RobotMessage> *output);
  void publishResetLocked(SteadyTimePoint now,
                          std::vector<xgc::robot::v1::RobotMessage> *output);
  void emitHealthLocked(SteadyTimePoint now,
                        std::vector<xgc::robot::v1::RobotMessage> *messages);
  void emitStreamHealthLocked(SteadyTimePoint now,
                              std::vector<xgc::robot::v1::RobotMessage> *messages);
  void emitSnapshotLocked(const std::string &channel, SteadyTimePoint now,
                          std::vector<xgc::robot::v1::RobotMessage> *messages);
  xgc::semantic::common::v1::VehicleHealth healthLocked(SteadyTimePoint now) const;

  const UgvVariant &variant_;
  ros::NodeHandle node_handle_;
  const std::string robot_id_;
  const std::string profile_id_;
  const std::string robot_namespace_;
  const std::string mocap_rigid_body_;
  const std::set<std::string> enabled_channels_;
  const std::set<std::string> required_channels_;
  std::map<std::string, xgc2_ros1_robot_adapter::MessageSchema> message_schemas_;
  const EnvelopeEmitter emitter_;

  const std::string pose_endpoint_;
  const std::string vrpn_velocity_endpoint_;
  const std::string vrpn_acceleration_endpoint_;
  const std::string canonical_pose_endpoint_;
  const std::string canonical_velocity_endpoint_;
  const std::string canonical_acceleration_endpoint_;
  const std::string command_velocity_endpoint_;
  const std::string imu_endpoint_;
  const std::string voltage_endpoint_;
  const std::string chassis_state_endpoint_;
  const std::string controller_status_endpoint_;
  const std::string reset_session_endpoint_;
  const std::string reset_result_endpoint_;
  const xgc2_ros1_robot_adapter::LocalizationProjectionConfig localization_;
  xgc2_ros1_robot_adapter::ZenohLocalizationConfig zenoh_localization_;
  std::unique_ptr<xgc2_ros1_robot_adapter::ZenohLocalizationInput> zenoh_input_;
  xgc2_ros1_robot_adapter::PositioningHealthWindow positioning_health_;
  const std::vector<xgc2_ros1_robot_adapter::BatteryCurvePoint> battery_curve_;
  xgc2_ros1_robot_adapter::BatteryVoltageFilter battery_voltage_filter_;

  // Do not hold the callback mutex while roscpp unregisters and joins sources.
  std::mutex status_update_mutex_;
  mutable std::mutex mutex_;
  std::condition_variable callbacks_idle_;
  bool stopping_ = false;
  bool stop_complete_ = false;
  bool optional_sources_installed_ = false;
  std::size_t active_callbacks_ = 0;
  std::size_t active_status_updates_ = 0;
  std::array<std::size_t, 2> active_callback_epochs_{};
  std::size_t callback_epoch_ = 0;
  std::set<std::string> status_demand_;
  std::string forced_channel_;
  std::map<std::string, SourceTracker> sources_;
  std::map<std::string, SteadyTimePoint> last_output_;
  std::map<std::string, std::uint64_t> sequences_;

  ChassisState chassis_status_;
  ros::Time status_stamp_;
  bool has_chassis_ = false;
  geometry_msgs::Quaternion vrpn_orientation_;
  bool has_vrpn_orientation_ = false;
  geometry_msgs::PoseStamped::ConstPtr latest_pose_;
  xgc::v1::TimePoint latest_pose_source_time_;
  bool has_pose_source_time_ = false;
  geometry_msgs::Twist::ConstPtr latest_command_velocity_;
  geometry_msgs::TwistStamped::ConstPtr latest_velocity_;
  xgc::v1::TimePoint latest_velocity_source_time_;
  bool has_velocity_source_time_ = false;
  bool has_velocity_angular_ = false;
  geometry_msgs::Twist latest_velocity_value_;
  ros::Time latest_velocity_stamp_;
  bool has_velocity_ = false;
  geometry_msgs::AccelStamped::ConstPtr latest_acceleration_;
  xgc::v1::TimePoint latest_acceleration_source_time_;
  bool has_acceleration_source_time_ = false;
  sensor_msgs::Imu::ConstPtr latest_imu_;
  std_msgs::String::ConstPtr latest_controller_;
  ros::Time latest_controller_stamp_;
  bool has_power_ = false, latest_power_valid_ = false;
  double latest_power_voltage_ = 0, latest_power_filtered_ = 0;
  ros::Time latest_power_stamp_;
  ResetSessionSlot reset_session_;
  // Oldest result receipt is [0]. A non-zero current session protects its
  // equal slot; the other slot holds one unmatched candidate.
  std::array<ResetResultSlot, 2> reset_results_{};
  ResetTuple last_reset_tuple_;

  ros::Subscriber pose_subscriber_;
  ros::Subscriber vrpn_velocity_subscriber_;
  ros::Subscriber vrpn_acceleration_subscriber_;
  ros::Subscriber command_velocity_subscriber_;
  ros::Subscriber imu_subscriber_;
  ros::Subscriber voltage_subscriber_;
  ros::Subscriber chassis_state_subscriber_;
  ros::Subscriber controller_status_subscriber_;
  ros::Subscriber reset_session_subscriber_;
  ros::Subscriber reset_result_subscriber_;
  ros::Publisher canonical_pose_publisher_;
  ros::Publisher canonical_velocity_publisher_;
  ros::Publisher canonical_acceleration_publisher_;
};

} // namespace xgc_ugv_ros1_adapter
