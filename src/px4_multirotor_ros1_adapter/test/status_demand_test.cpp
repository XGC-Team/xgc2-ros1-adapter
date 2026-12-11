#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <atomic>
#include <condition_variable>
#include <future>
#include <limits>
#include <mutex>
#include <thread>
#include <vector>
#include <ros/ros.h>
#include <zenoh.h>

#include <dirent.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <nlohmann/json.hpp>
#include <mavros_msgs/EstimatorStatus.h>
#include <ros/callback_queue.h>
#include "xgc_px4_multirotor_ros1_adapter/generated_contract.hpp"
#include "xgc_px4_multirotor_ros1_adapter/native_robot.hpp"
#include "xgc_px4_multirotor_ros1_adapter/robot_runtime.hpp"
#include "xgc2_ros1_robot_adapter/async_ros_services.hpp"
#include "xgc2_ros1_robot_adapter/robot_server.hpp"
#include "xgc2_ros1_robot_adapter/ros1_binding.hpp"
#include "xgc2/xrpc/grpc.hpp"
#include "xgc/robot/v1/server.grpc.pb.h"
#include "xgc/semantic/common/v1/telemetry.pb.h"
#include "xgc/semantic/aerial/v1/diagnostic.pb.h"
#include "xgc2/vrpn_zenoh/v1/tracker.pb.h"

namespace xgc_px4_multirotor_ros1_adapter {
class ZenohPosePublisher {
public:
  ZenohPosePublisher(const std::string &endpoint, const std::string &key) {
    const std::string config =
        "{\"mode\":\"peer\",\"listen\":{\"endpoints\":[\"" + endpoint +
        "\"]},\"scouting\":{\"multicast\":{\"enabled\":false},"
        "\"gossip\":{\"enabled\":false}}}";
    if (zc_config_from_str(&config_, config.c_str()) < 0 ||
        z_open(&session_, z_move(config_), nullptr) < 0) {
      return;
    }
    session_open_ = true;
    if (z_view_keyexpr_from_str(&key_expression_, key.c_str()) < 0 ||
        z_declare_publisher(z_loan(session_), &publisher_,
                            z_loan(key_expression_), nullptr) < 0) {
      return;
    }
    publisher_open_ = true;
  }
  ~ZenohPosePublisher() {
    if (publisher_open_) z_drop(z_move(publisher_));
    if (session_open_) z_drop(z_move(session_));
  }
  bool ready() const { return publisher_open_; }
  void publish(const xgc2::vrpn_zenoh::v1::Pose &sample) {
    std::string payload;
    if (!sample.SerializeToString(&payload)) return;
    z_owned_bytes_t bytes;
    if (z_bytes_copy_from_buf(
            &bytes, reinterpret_cast<const std::uint8_t *>(payload.data()),
            payload.size()) < 0)
      return;
    z_publisher_put(z_loan(publisher_), z_move(bytes), nullptr);
  }
private:
  z_owned_config_t config_{};
  z_owned_session_t session_{};
  z_view_keyexpr_t key_expression_{};
  z_owned_publisher_t publisher_{};
  bool session_open_ = false, publisher_open_ = false;
};

class StatusDemandHarness {
public:
  explicit StatusDemandHarness(bool live_sources = false,
                               const std::string &canonical_pose = "/demand_sources/canonical_pose",
                               const std::string &vision_pose = "/demand_sources/vision",
                               const xgc2_ros1_robot_adapter::LocalizationProjectionConfig &localization = {},
                               const xgc2_ros1_robot_adapter::ZenohLocalizationConfig &zenoh = {},
                               double localization_delay_seconds = 0.0,
                               const std::string &robot_id = "r1",
                               const std::string &prefix = "/demand_sources",
                               bool airborne_freeze_suppress_enabled = false) {
    ros::NodeHandle node;
    std::set<std::string> channels{"state.pose", "state.mocap.pose", "state.vision.pose", "state.velocity",
        "state.mocap.velocity", "state.mocap.acceleration", "state.mocap.speed", "state.localization.error",
        "state.imu", "state.power", "state.health", "state.flight", "state.controller", "setpoint.local",
        "setpoint.attitude", "diagnostic.fcu-link", "diagnostic.offboard-input", "diagnostic.stream-health"};
    NativeProfileConfig native;
    native.publish_vision = true;
    native.airborne_freeze_suppress_enabled = airborne_freeze_suppress_enabled;
    native.localization = localization;
    native.localization_delay_seconds = localization_delay_seconds;
    native.zenoh_localization = zenoh;
    if (live_sources) {
      const std::string base_prefix =
          prefix.empty() ? std::string("/demand_sources") : prefix;
      native.pose_endpoint = base_prefix + "/pose";
      native.mocap_endpoint = base_prefix + "/mocap";
      native.mocap_velocity_endpoint = base_prefix + "/mocap_velocity";
      native.mocap_acceleration_endpoint = base_prefix + "/mocap_acceleration";
      native.canonical_pose_endpoint = canonical_pose;
      native.canonical_velocity_endpoint = base_prefix + "/canonical_velocity";
      native.canonical_acceleration_endpoint = base_prefix + "/canonical_acceleration";
      native.vision_pose_endpoint = vision_pose;
      native.velocity_endpoint = base_prefix + "/velocity";
      native.imu_endpoint = base_prefix + "/imu";
      native.power_endpoint = base_prefix + "/power";
      native.controller_status_endpoint = base_prefix + "/controller";
      native.state_endpoint = base_prefix + "/state";
      native.extended_state_endpoint = base_prefix + "/extended";
      native.estimator_status_endpoint = base_prefix + "/estimator_status";
      native.local_setpoint_endpoint = base_prefix + "/local_setpoint";
      native.attitude_setpoint_endpoint = base_prefix + "/attitude_setpoint";
      native.timesync_endpoint = base_prefix + "/timesync";
    }
    const std::string ns =
        (!robot_id.empty() && robot_id.front() == '/') ? robot_id : ("/" + robot_id);
    runtime_.reset(new RobotRuntime(std::move(node), robot_id, InstalledContract().primaryProfile().profile_id,
        ns, channels, channels, std::move(native), {},
        [this](xgc::robot::v1::RobotMessage message) {
          std::unique_lock<std::mutex> lock(mutex_);
          messages_.push_back(std::move(message));
          if (block_) {
            entered_ = true;
            changed_.notify_all();
            changed_.wait(lock, [this] { return released_; });
          }
        }));
    if (live_sources) {
      std::string error;
      if (!runtime_->install(&error))
        throw std::runtime_error(error);
    } else {
      runtime_->vision_pose_publisher_ = runtime_->node_handle_.advertise<geometry_msgs::PoseStamped>("status_test_vision", 1);
      std::lock_guard<std::mutex> lock(runtime_->mutex_);
      for (const auto &channel : channels)
        runtime_->ensureSourceLocked(channel, 5.0);
    }
  }

  ~StatusDemandHarness() {
    runtime_->Stop();
    runtime_.reset();
  }
  void pose(double x, const ros::Time &stamp = ros::Time(12, 3)) {
    geometry_msgs::PoseStamped::Ptr value(new geometry_msgs::PoseStamped);
    value->header.frame_id = "world";
    value->header.stamp = stamp;
    value->pose.position.x = x;
    value->pose.orientation.w = 1;
    runtime_->px4PoseCallback(value);
  }
  void imu() {
    sensor_msgs::Imu::Ptr value(new sensor_msgs::Imu);
    value->header.frame_id = "body";
    runtime_->imuCallback(value);
  }
  void stateOnly() {
    mavros_msgs::State::Ptr value(new mavros_msgs::State);
    value->connected = true;
    value->mode = "OFFBOARD";
    runtime_->mavrosStateCallback(value);
  }
  void state() {
    stateOnly();
    mavros_msgs::ExtendedState::Ptr extended(new mavros_msgs::ExtendedState);
    runtime_->mavrosExtendedStateCallback(extended);
  }
  void mocap(double x, const ros::Time &stamp = ros::Time(12, 3)) {
    mocapPose(x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, stamp);
  }
  void mocapPoseMessage(const geometry_msgs::PoseStamped &msg) {
    geometry_msgs::PoseStamped::Ptr value(new geometry_msgs::PoseStamped(msg));
    runtime_->mocapPoseCallback(value);
  }
  void estimatorStatus(const mavros_msgs::EstimatorStatus &msg) {
    mavros_msgs::EstimatorStatus::Ptr value(
        new mavros_msgs::EstimatorStatus(msg));
    runtime_->mavrosEstimatorStatusCallback(value);
  }
  void stateAt(bool connected, bool armed, SteadyTimePoint now,
               const std::string &mode = "OFFBOARD") {
    mavros_msgs::State::Ptr value(new mavros_msgs::State);
    value->connected = connected;
    value->armed = armed;
    value->mode = mode;
    runtime_->mavrosStateCallbackAt(value, now);
  }
  void mocapPoseAt(double x, double y, double z, double qx, double qy,
                   double qz, double qw, SteadyTimePoint now,
                   double steady_now_s,
                   const ros::Time &stamp = ros::Time(12, 3)) {
    geometry_msgs::PoseStamped::Ptr value(new geometry_msgs::PoseStamped);
    value->header.frame_id = "world";
    value->header.stamp = stamp;
    value->pose.position.x = x;
    value->pose.position.y = y;
    value->pose.position.z = z;
    value->pose.orientation.x = qx;
    value->pose.orientation.y = qy;
    value->pose.orientation.z = qz;
    value->pose.orientation.w = qw;
    runtime_->mocapPoseCallbackAt(value, nullptr, now, steady_now_s);
  }
  xgc::semantic::common::v1::VehicleHealth healthAt(SteadyTimePoint now) const {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    return runtime_->healthLocked(now);
  }
  SteadyTimePoint visionSourceLastSeen() const {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    const auto it = runtime_->sources_.find("state.vision.pose");
    return it == runtime_->sources_.end() ? SteadyTimePoint{}
                                          : it->second.last_seen;
  }
  bool hasVisionPose() const {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    return runtime_->has_vision_pose_;
  }
  double latestVisionPoseX() const {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    return runtime_->latest_vision_pose_.pose.position.x;
  }
  bool hasArmedSince() const {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    return runtime_->has_armed_since_;
  }
  xgc2_ros1_robot_adapter::VisionOutputState visionOutputState() const {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    return runtime_->vision_output_state_;
  }
  std::size_t canonicalSubscriberCount() const {
    return runtime_->canonical_pose_publisher_.getNumSubscribers();
  }
  std::size_t visionSubscriberCount() const {
    return runtime_->vision_pose_publisher_.getNumSubscribers();
  }
  std::size_t airborneRecoveryCount() const {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    return runtime_->airborne_recovery_count_;
  }
  static void setLatchDirectoryForTest(const std::string &directory) {
    RobotRuntime::setAirborneFreezeLatchDirectoryForTest(directory);
  }
  static void clearInMemoryLatchesForTest() {
    RobotRuntime::clearInMemoryAirborneFreezeLatchesForTest();
  }
  static std::string latchFilePathForTest(const std::string &robot_id,
                                          const std::string &robot_namespace) {
    return RobotRuntime::airborneFreezeLatchFilePathForTest(
        robot_id, robot_namespace,
        InstalledContract().primaryProfile().profile_id);
  }
  void mocapPose(double x, double y, double z, double qx, double qy, double qz,
                 double qw, const ros::Time &stamp = ros::Time(12, 3)) {
    geometry_msgs::PoseStamped::Ptr value(new geometry_msgs::PoseStamped);
    value->header.frame_id = "world";
    value->header.stamp = stamp;
    value->pose.position.x = x;
    value->pose.position.y = y;
    value->pose.position.z = z;
    value->pose.orientation.x = qx;
    value->pose.orientation.y = qy;
    value->pose.orientation.z = qz;
    value->pose.orientation.w = qw;
    runtime_->mocapPoseCallback(value);
  }
  void localPose(double x, double y, double z, double qx, double qy, double qz,
                 double qw, const ros::Time &stamp = ros::Time(12, 3)) {
    geometry_msgs::PoseStamped::Ptr value(new geometry_msgs::PoseStamped);
    value->header.frame_id = "world";
    value->header.stamp = stamp;
    value->pose.position.x = x;
    value->pose.position.y = y;
    value->pose.position.z = z;
    value->pose.orientation.x = qx;
    value->pose.orientation.y = qy;
    value->pose.orientation.z = qz;
    value->pose.orientation.w = qw;
    runtime_->px4PoseCallback(value);
  }
  void publishZenohSample(double x, double y, double z, double qx, double qy,
                          double qz, double qw, std::int64_t report_time_nanos,
                          xgc::v1::ClockDomain clock_domain =
                              xgc::v1::CLOCK_DOMAIN_STEADY) {
    xgc2_ros1_robot_adapter::ZenohPoseSample sample;
    sample.position[0] = x;
    sample.position[1] = y;
    sample.position[2] = z;
    sample.orientation[0] = qx;
    sample.orientation[1] = qy;
    sample.orientation[2] = qz;
    sample.orientation[3] = qw;
    sample.report_time_nanos = report_time_nanos;
    sample.clock_domain = static_cast<std::uint8_t>(clock_domain);
    runtime_->zenohPoseCallback(sample);
  }
  void localSetpoint(bool valid) {
    mavros_msgs::PositionTarget::Ptr value(new mavros_msgs::PositionTarget);
    value->coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    value->position.x = valid ? 1 : std::numeric_limits<double>::quiet_NaN();
    runtime_->localSetpointCallback(value);
  }
  void seedAll() {
    pose(11);
    imu();
    state();
    geometry_msgs::PoseStamped::Ptr mocap(new geometry_msgs::PoseStamped);
    mocap->header.frame_id = "world";
    mocap->header.stamp = ros::Time(12, 3);
    mocap->pose.position.x = 8;
    mocap->pose.orientation.w = 1;
    runtime_->mocapPoseCallback(mocap);
    geometry_msgs::TwistStamped::Ptr velocity(new geometry_msgs::TwistStamped);
    velocity->header.frame_id = "world";
    velocity->twist.linear.x = 3;
    runtime_->mocapVelocityCallback(velocity);
    runtime_->px4VelocityCallback(velocity);
    geometry_msgs::AccelStamped::Ptr acceleration(new geometry_msgs::AccelStamped);
    acceleration->header.frame_id = "world";
    acceleration->accel.linear.x = 4;
    runtime_->mocapAccelerationCallback(acceleration);
    sensor_msgs::BatteryState::Ptr power(new sensor_msgs::BatteryState);
    power->percentage = 0.5;
    power->voltage = 24;
    runtime_->batteryCallback(power);
    std_msgs::String::Ptr controller(new std_msgs::String);
    controller->data = "active";
    runtime_->controllerStatusCallback(controller);
    mavros_msgs::PositionTarget::Ptr local(new mavros_msgs::PositionTarget);
    local->header.frame_id = "world";
    local->coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    runtime_->localSetpointCallback(local);
    mavros_msgs::AttitudeTarget::Ptr attitude(new mavros_msgs::AttitudeTarget);
    attitude->header.frame_id = "world";
    attitude->orientation.w = 1;
    runtime_->attitudeSetpointCallback(attitude);
    mavros_msgs::TimesyncStatus::Ptr sync(new mavros_msgs::TimesyncStatus);
    sync->remote_timestamp_ns = 42;
    runtime_->timesyncStatusCallback(sync);
  }
  void zenohPose(double x, std::int64_t report_ns,
                 const std::string &frame = "world") {
    xgc2_ros1_robot_adapter::ZenohPoseSample sample;
    sample.report_time_nanos = report_ns;
    sample.clock_domain = static_cast<std::int32_t>(xgc::v1::CLOCK_DOMAIN_SIMULATION);
    sample.position[0] = x;
    sample.orientation[3] = 1.0;
    runtime_->zenoh_localization_.frame_id = frame;
    runtime_->zenohPoseCallback(sample);
  }
  void zenohVelocity(double linear_x, double rotation_z, double interval,
                     std::int64_t report_ns) {
    xgc2_ros1_robot_adapter::ZenohVelocitySample sample;
    sample.report_time_nanos = report_ns;
    sample.clock_domain = static_cast<std::int32_t>(xgc::v1::CLOCK_DOMAIN_SIMULATION);
    sample.linear[0] = linear_x;
    sample.rotation[2] = rotation_z;
    sample.rotation[3] = 0.7071067811865476;
    sample.interval_seconds = interval;
    runtime_->zenohVelocityCallback(sample);
  }
  void zenohAcceleration(double linear_x, double rotation_z, double interval,
                         std::int64_t report_ns) {
    xgc2_ros1_robot_adapter::ZenohAccelerationSample sample;
    sample.report_time_nanos = report_ns;
    sample.clock_domain = static_cast<std::int32_t>(xgc::v1::CLOCK_DOMAIN_SIMULATION);
    sample.linear[0] = linear_x;
    sample.rotation[2] = rotation_z;
    sample.rotation[3] = 0.7071067811865476;
    sample.interval_seconds = interval;
    runtime_->zenohAccelerationCallback(sample);
  }
  void periodic() { runtime_->emitPeriodic(); }
  // Model a real callback recording its first source after Periodic captured
  // time, but before Periodic acquires the runtime's source lock.
  void periodicAcrossFirstSource() {
    std::promise<SteadyTimePoint> captured;
    auto captured_future = captured.get_future();
    std::unique_lock<std::mutex> lock(runtime_->mutex_);
    auto &source = runtime_->sources_.at("state.imu");
    const auto stale_after = source.stale_after_seconds;
    source = RobotRuntime::SourceTracker{};
    source.stale_after_seconds = stale_after;
    runtime_->last_output_.erase("diagnostic.stream-health");
    std::thread periodic([&] {
      const auto now = std::chrono::steady_clock::now();
      captured.set_value(now);
      runtime_->emitPeriodic();
    });
    const auto before = captured_future.get();
    auto observed = std::chrono::steady_clock::now();
    while (observed <= before) observed = std::chrono::steady_clock::now();
    runtime_->recordSourceLocked("state.imu", observed);
    lock.unlock();
    periodic.join();
  }
  void stop() { runtime_->Stop(); }
  void demand(std::set<std::string> channels) { runtime_->SetStatusDemand(channels); }
  std::pair<bool, std::string> health() { return runtime_->DescribeHealth(); }
  xgc2_ros1_robot_adapter::Px4HealthTruth healthTruth() const {
    return runtime_->HealthTruth();
  }
  void clearMessages() {
    std::lock_guard<std::mutex> lock(mutex_);
    messages_.clear();
  }
  void clearOutputThrottle() {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    runtime_->last_output_.clear();
  }
  SteadyTimePoint expireSource(const std::string &channel) {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    auto &entry = runtime_->sources_.at(channel);
    const auto delta = std::chrono::duration_cast<SteadyTimePoint::duration>(
        std::chrono::duration<double>(entry.stale_after_seconds + 0.1));
    entry.last_seen -= delta;
    if (channel == "state.flight") {
      runtime_->mavros_state_last_seen_ -= delta;
    }
    return entry.last_seen;
  }
  std::uint64_t encoded() {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    std::uint64_t total = 0;
    for (const auto &entry : runtime_->sequences_) total += entry.second;
    return total;
  }
  std::uint64_t rawObserved(const std::string &channel) {
    std::lock_guard<std::mutex> lock(runtime_->mutex_);
    return runtime_->sources_.at(channel).last_observed_wall.toNSec();
  }
  std::vector<xgc::robot::v1::RobotMessage> messages() {
    std::lock_guard<std::mutex> lock(mutex_);
    return messages_;
  }
  void block() { std::lock_guard<std::mutex> lock(mutex_); block_ = true; }
  bool waitEntered() {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, std::chrono::seconds(2), [this] { return entered_; });
  }
  void release() {
    std::lock_guard<std::mutex> lock(mutex_);
    released_ = true;
    changed_.notify_all();
  }
private:
  std::shared_ptr<RobotRuntime> runtime_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::vector<xgc::robot::v1::RobotMessage> messages_;
  bool block_ = false, entered_ = false, released_ = false;
};

template <class Predicate>
bool waitFor(Predicate ready, double seconds = 3.0) {
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < deadline) {
    if (ready()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return ready();
}

TEST(StatusDemand, ZenohOpenReachesPx4CanonicalPoseAndVision) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle node;
  const std::uint16_t port =
      static_cast<std::uint16_t>(20000u + (getpid() % 20000) + 4u);
  const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(port);
  xgc2_ros1_robot_adapter::ZenohLocalizationBinding binding;
  binding.endpoint = endpoint;
  binding.source = "gazebo";
  binding.tracker = "tracked_body";
  binding.sensor = 0;
  ZenohPosePublisher publisher(endpoint,
                               xgc2_ros1_robot_adapter::ZenohLocalizationKey(binding, "pose"));
  ASSERT_TRUE(publisher.ready());
  xgc2_ros1_robot_adapter::LocalizationProjectionConfig localization;
  localization.offset_x = 1.25;
  xgc2_ros1_robot_adapter::ZenohLocalizationConfig zenoh;
  zenoh.enabled = true;
  zenoh.endpoint = endpoint;
  zenoh.source = "gazebo";
  zenoh.tracker = "tracked_body";
  zenoh.sensor = 0;
  zenoh.frame_id = "world";
  StatusDemandHarness source(true, "/slot4/pose", "/slot4/mavros/vision_pose/pose",
                             localization, zenoh);
  std::atomic<unsigned> pose_received{0}, vision_received{0};
  auto pose = node.subscribe<geometry_msgs::PoseStamped>("/slot4/pose", 10,
      [&](const geometry_msgs::PoseStamped::ConstPtr &) { ++pose_received; });
  auto vision = node.subscribe<geometry_msgs::PoseStamped>("/slot4/mavros/vision_pose/pose", 10,
      [&](const geometry_msgs::PoseStamped::ConstPtr &) { ++vision_received; });
  ASSERT_TRUE(waitFor([&] {
    xgc2::vrpn_zenoh::v1::Pose sample;
    sample.mutable_report_time()->set_nanoseconds(123456789012345LL);
    sample.mutable_report_time()->set_clock_domain(xgc::v1::CLOCK_DOMAIN_SIMULATION);
    sample.mutable_position_m()->set_x(2.5);
    sample.mutable_orientation_xyzw()->set_w(1.0);
    publisher.publish(sample);
    return pose_received.load() > 0 && vision_received.load() > 0;
  }));
  EXPECT_GT(pose_received.load(), 0u);
  EXPECT_GT(vision_received.load(), 0u);
  source.demand({"state.mocap.pose"});
  ASSERT_TRUE(waitFor([&] { return !source.messages().empty(); }));
  bool found = false;
  for (const auto &item : source.messages()) {
    if (item.channel_id() != "state.mocap.pose") continue;
    EXPECT_EQ(123456789012345LL, item.message().source_time().nanoseconds());
    found = true;
  }
  EXPECT_TRUE(found);
  source.stop();
  spinner.stop();
}

TEST(StatusDemand,
     ZenohInvalidZeroQuaternionFollowedByValidEmitsVisionNaNThenValidKeepingCanonicalFinite) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle node;
  const std::uint16_t port =
      static_cast<std::uint16_t>(20000u + (getpid() % 20000) + 17u);
  const std::string endpoint = "tcp/127.0.0.1:" + std::to_string(port);
  xgc2_ros1_robot_adapter::ZenohLocalizationBinding binding;
  binding.endpoint = endpoint;
  binding.source = "r1-g4";
  binding.tracker = "d8_origin";
  binding.sensor = 0;
  ZenohPosePublisher publisher(
      endpoint, xgc2_ros1_robot_adapter::ZenohLocalizationKey(binding, "pose"));
  ASSERT_TRUE(publisher.ready());

  xgc2_ros1_robot_adapter::LocalizationProjectionConfig localization;
  localization.offset_x = 1.25;
  xgc2_ros1_robot_adapter::ZenohLocalizationConfig zenoh;
  zenoh.enabled = true;
  zenoh.endpoint = endpoint;
  zenoh.source = "r1-g4";
  zenoh.tracker = "d8_origin";
  zenoh.sensor = 0;
  zenoh.frame_id = "world";
  StatusDemandHarness source(true, "/slot_burst/pose",
                             "/slot_burst/mavros/vision_pose/pose",
                             localization, zenoh);

  std::mutex rx_mutex;
  std::vector<geometry_msgs::PoseStamped> canonical_msgs;
  std::vector<geometry_msgs::PoseStamped> vision_msgs;
  auto pose_sub = node.subscribe<geometry_msgs::PoseStamped>(
      "/slot_burst/pose", 100,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(rx_mutex);
        canonical_msgs.push_back(*msg);
      });
  auto vision_sub = node.subscribe<geometry_msgs::PoseStamped>(
      "/slot_burst/mavros/vision_pose/pose", 100,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(rx_mutex);
        vision_msgs.push_back(*msg);
      });

  auto all_finite = [](const geometry_msgs::PoseStamped &m) {
    return std::isfinite(m.pose.position.x) &&
           std::isfinite(m.pose.position.y) &&
           std::isfinite(m.pose.position.z) &&
           std::isfinite(m.pose.orientation.x) &&
           std::isfinite(m.pose.orientation.y) &&
           std::isfinite(m.pose.orientation.z) &&
           std::isfinite(m.pose.orientation.w);
  };
  auto all_nan = [](const geometry_msgs::PoseStamped &m) {
    return std::isnan(m.pose.position.x) && std::isnan(m.pose.position.y) &&
           std::isnan(m.pose.position.z) &&
           std::isnan(m.pose.orientation.x) &&
           std::isnan(m.pose.orientation.y) &&
           std::isnan(m.pose.orientation.z) &&
           std::isnan(m.pose.orientation.w);
  };
  auto send_pose = [&](double x, double y, double z, double qw,
                       std::int64_t ts_ns) {
    xgc2::vrpn_zenoh::v1::Pose sample;
    sample.mutable_report_time()->set_nanoseconds(ts_ns);
    sample.mutable_report_time()->set_clock_domain(xgc::v1::CLOCK_DOMAIN_STEADY);
    sample.mutable_position_m()->set_x(x);
    sample.mutable_position_m()->set_y(y);
    sample.mutable_position_m()->set_z(z);
    sample.mutable_orientation_xyzw()->set_w(qw);
    publisher.publish(sample);
  };

  ASSERT_TRUE(waitFor([&] {
    return pose_sub.getNumPublishers() > 0 && vision_sub.getNumPublishers() > 0;
  }));
  // Warm up Zenoh pub->sub link and ROS TCPROS links with one valid pose.
  ASSERT_TRUE(waitFor([&] {
    send_pose(1.0, 0.0, 0.0, 1.0, 1000LL);
    std::lock_guard<std::mutex> lock(rx_mutex);
    return !canonical_msgs.empty() && !vision_msgs.empty();
  }));
  std::this_thread::sleep_for(std::chrono::milliseconds(20));

  // Enable demand while unblocked so the initial synchronous snapshot completes,
  // wait past the 10 Hz output interval, then arm block_ for the trigger pose.
  source.demand({"state.mocap.pose"});
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  source.block();
  send_pose(1.5, 0.0, 0.0, 1.0, 2000LL);
  ASSERT_TRUE(source.waitEntered());
  std::size_t vis_base = 0;
  std::size_t can_base = 0;
  {
    std::lock_guard<std::mutex> lock(rx_mutex);
    vis_base = vision_msgs.size();
    can_base = canonical_msgs.size();
  }
  send_pose(1.25, -2.5, 0.75, 0.0, 3000LL);
  send_pose(2.0, -2.5, 0.75, 1.0, 4000LL);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  source.release();
  ASSERT_TRUE(waitFor([&] {
    std::lock_guard<std::mutex> lock(rx_mutex);
    std::size_t nan_idx = vision_msgs.size();
    std::size_t valid_idx = vision_msgs.size();
    for (std::size_t i = vis_base; i < vision_msgs.size(); ++i) {
      if (nan_idx == vision_msgs.size() && all_nan(vision_msgs[i])) {
        nan_idx = i;
      } else if (nan_idx < vision_msgs.size() &&
                 all_finite(vision_msgs[i]) &&
                 std::abs(vision_msgs[i].pose.position.x - 3.25) < 1e-6) {
        valid_idx = i;
        break;
      }
    }
    return nan_idx < valid_idx && valid_idx < vision_msgs.size() &&
           canonical_msgs.size() > can_base;
  }));
  source.demand({});

  // 2. Unstalled live ~75 us and 0 us back-to-back Zenoh [zero_quat, valid] bursts.
  for (int round = 0; round < 5; ++round) {
    {
      std::lock_guard<std::mutex> lock(rx_mutex);
      vis_base = vision_msgs.size();
      can_base = canonical_msgs.size();
    }
    const double target_x = 4.0 + round;
    const std::int64_t ts = 10000LL + round * 100LL;
    send_pose(1.25, -2.5, 0.75, 0.0, ts);
    if (round < 3) {
      std::this_thread::sleep_for(std::chrono::microseconds(75));
    }
    send_pose(target_x, -2.5, 0.75, 1.0, ts + 1);
    ASSERT_TRUE(waitFor([&] {
      std::lock_guard<std::mutex> lock(rx_mutex);
      std::size_t nan_idx = vision_msgs.size();
      std::size_t valid_idx = vision_msgs.size();
      for (std::size_t i = vis_base; i < vision_msgs.size(); ++i) {
        if (nan_idx == vision_msgs.size() && all_nan(vision_msgs[i])) {
          nan_idx = i;
        } else if (nan_idx < vision_msgs.size() &&
                   all_finite(vision_msgs[i]) &&
                   std::abs(vision_msgs[i].pose.position.x - (target_x + 1.25)) <
                       1e-6) {
          valid_idx = i;
          break;
        }
      }
      bool has_can = false;
      for (std::size_t i = can_base; i < canonical_msgs.size(); ++i) {
        if (std::abs(canonical_msgs[i].pose.position.x - (target_x + 1.25)) <
            1e-6) {
          has_can = true;
          break;
        }
      }
      return nan_idx < valid_idx && valid_idx < vision_msgs.size() && has_can;
    })) << "burst round " << round;
  }

  // Canonical pose topic must contain zero NaNs, and stopping transmission
  // must not replay stale samples.
  std::size_t settled_vision = 0;
  std::size_t settled_canonical = 0;
  {
    std::lock_guard<std::mutex> lock(rx_mutex);
    for (const auto &msg : canonical_msgs) {
      EXPECT_TRUE(all_finite(msg));
    }
    settled_vision = vision_msgs.size();
    settled_canonical = canonical_msgs.size();
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  {
    std::lock_guard<std::mutex> lock(rx_mutex);
    EXPECT_EQ(settled_vision, vision_msgs.size());
    EXPECT_EQ(settled_canonical, canonical_msgs.size());
  }

  source.stop();
  spinner.stop();
}

TEST(StatusDemand, ZenohPosePublishesSlotPoseAndVisionWithSourceTime) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle node;
  xgc2_ros1_robot_adapter::LocalizationProjectionConfig localization;
  localization.offset_x = 1.25;
  StatusDemandHarness source(true, "/slot4/pose", "/slot4/mavros/vision_pose/pose",
                             localization);
  std::atomic<unsigned> pose_received{0}, vision_received{0};
  auto pose = node.subscribe<geometry_msgs::PoseStamped>("/slot4/pose", 10,
      [&](const geometry_msgs::PoseStamped::ConstPtr &) { ++pose_received; });
  auto vision = node.subscribe<geometry_msgs::PoseStamped>("/slot4/mavros/vision_pose/pose", 10,
      [&](const geometry_msgs::PoseStamped::ConstPtr &) { ++vision_received; });
  ASSERT_TRUE(waitFor([&] { return pose.getNumPublishers() > 0 && vision.getNumPublishers() > 0; }));
  source.demand({"state.mocap.pose"});
  source.zenohPose(2.5, 123456789012345LL);
  ASSERT_TRUE(waitFor([&] { return pose_received.load() > 0 && vision_received.load() > 0; }));

  source.demand({"state.mocap.pose", "state.vision.pose"});
  ASSERT_TRUE(waitFor([&] { return !source.messages().empty(); }));
  bool found_pose = false, found_vision = false;
  for (const auto &item : source.messages()) {
    if (item.channel_id() == "state.mocap.pose") {
      found_pose = true;
      EXPECT_EQ(123456789012345LL, item.message().source_time().nanoseconds());
      EXPECT_EQ(xgc::v1::CLOCK_DOMAIN_SIMULATION,
                item.message().source_time().clock_domain());
    } else if (item.channel_id() == "state.vision.pose") {
      found_vision = true;
      EXPECT_EQ(123456789012345LL, item.message().source_time().nanoseconds());
    }
  }
  EXPECT_TRUE(found_pose);
  EXPECT_TRUE(found_vision);
  source.stop();
  spinner.stop();
}

TEST(StatusDemand, JitteredUpstreamPoseReachesVisionOnceWithWorldOffset) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle node;
  xgc2_ros1_robot_adapter::LocalizationProjectionConfig localization;
  localization.offset_x = 1.25;
  localization.offset_y = -2.0;
  localization.offset_z = 0.5;
  StatusDemandHarness source(true, "/jitter/pose", "/jitter/vision", localization);
  std::mutex received_mutex;
  std::vector<geometry_msgs::PoseStamped> received;
  auto vision = node.subscribe<geometry_msgs::PoseStamped>("/jitter/vision", 100,
      [&](const geometry_msgs::PoseStamped::ConstPtr &message) {
        std::lock_guard<std::mutex> lock(received_mutex);
        received.push_back(*message);
      });
  ASSERT_TRUE(waitFor([&] { return vision.getNumPublishers() > 0; }));
  const auto start = std::chrono::steady_clock::now();
  // Average 30.3 Hz, alternating 18/48 ms arrivals as seen after transport
  // jitter. A second 30 Hz gate must not discard the shorter intervals.
  for (int sample = 0; sample < 40; ++sample) {
    const auto millis = (sample / 2) * 66 + (sample % 2) * 18;
    std::this_thread::sleep_until(start + std::chrono::milliseconds(millis));
    source.zenohPose(sample, 1000000000LL + millis * 1000000LL);
  }
  ASSERT_TRUE(waitFor([&] {
    std::lock_guard<std::mutex> lock(received_mutex);
    return received.size() >= 40;
  }));
  {
    std::lock_guard<std::mutex> lock(received_mutex);
    ASSERT_EQ(40u, received.size());
    for (std::size_t index = 0; index < received.size(); ++index) {
      EXPECT_DOUBLE_EQ(index + 1.25, received[index].pose.position.x);
      EXPECT_DOUBLE_EQ(-2.0, received[index].pose.position.y);
      EXPECT_DOUBLE_EQ(0.5, received[index].pose.position.z);
      EXPECT_DOUBLE_EQ(1.0, received[index].pose.orientation.w);
    }
  }
  source.stop();
  spinner.stop();
}

TEST(StatusDemand, ZenohVelocityAndAccelerationFeedCanonicalOutputs) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle node;
  StatusDemandHarness source(true);
  std::atomic<unsigned> twist_received{0}, accel_received{0};
  geometry_msgs::TwistStamped twist;
  geometry_msgs::AccelStamped accel;
  auto twist_sub = node.subscribe<geometry_msgs::TwistStamped>("/demand_sources/canonical_velocity", 10,
      [&](const geometry_msgs::TwistStamped::ConstPtr &message) {
        twist = *message; ++twist_received;
      });
  auto accel_sub = node.subscribe<geometry_msgs::AccelStamped>("/demand_sources/canonical_acceleration", 10,
      [&](const geometry_msgs::AccelStamped::ConstPtr &message) {
        accel = *message; ++accel_received;
      });
  ASSERT_TRUE(waitFor([&] { return twist_sub.getNumPublishers() > 0 && accel_sub.getNumPublishers() > 0; }));
  source.demand({"state.mocap.velocity", "state.mocap.acceleration"});
  source.zenohVelocity(3.0, 0.7071067811865476, 1.0, 42);
  source.zenohAcceleration(4.0, 0.7071067811865476, 1.0, 43);
  ASSERT_TRUE(waitFor([&] { return twist_received.load() > 0 && accel_received.load() > 0; }));
  EXPECT_NEAR(3.0, twist.twist.linear.x, 1e-12);
  EXPECT_NEAR(1.5707963267948966, twist.twist.angular.z, 1e-12);
  EXPECT_NEAR(4.0, accel.accel.linear.x, 1e-12);
  EXPECT_NEAR(1.5707963267948966, accel.accel.angular.z, 1e-12);
  source.stop();
  spinner.stop();
}

TEST(StatusDemand, RealRosInputsFollowUnionAndKeepIndependentLocalization) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle node;
  StatusDemandHarness source(true);
  auto imu = node.advertise<sensor_msgs::Imu>("/demand_sources/imu", 10, false);
  auto velocity = node.advertise<geometry_msgs::TwistStamped>("/demand_sources/velocity", 10, false);
  auto local = node.advertise<mavros_msgs::PositionTarget>("/demand_sources/local_setpoint", 10, false);
  auto attitude = node.advertise<mavros_msgs::AttitudeTarget>("/demand_sources/attitude_setpoint", 10, false);
  auto timesync = node.advertise<mavros_msgs::TimesyncStatus>("/demand_sources/timesync", 10, false);
  auto state = node.advertise<mavros_msgs::State>("/demand_sources/state", 10, false);
  auto mocap = node.advertise<geometry_msgs::PoseStamped>("/demand_sources/mocap", 10, false);
  std::atomic<unsigned> forwarded{0};
  auto canonical = node.subscribe<geometry_msgs::PoseStamped>("/demand_sources/canonical_pose", 10,
      [&](const geometry_msgs::PoseStamped::ConstPtr &) { ++forwarded; });

  ASSERT_TRUE(waitFor([&] { return state.getNumSubscribers() && mocap.getNumSubscribers() &&
                                  canonical.getNumPublishers(); }));
  EXPECT_EQ(0u, imu.getNumSubscribers());
  EXPECT_EQ(0u, velocity.getNumSubscribers());
  EXPECT_EQ(0u, local.getNumSubscribers());
  EXPECT_EQ(0u, timesync.getNumSubscribers());
  mavros_msgs::State connected;
  connected.connected = true;
  connected.mode = "OFFBOARD";
  geometry_msgs::PoseStamped pose;
  pose.header.frame_id = "world";
  pose.pose.orientation.w = 1;
  ASSERT_TRUE(waitFor([&] {
    state.publish(connected);
    mocap.publish(pose);
    return source.health().first && forwarded.load() > 0;
  }));
  EXPECT_TRUE(source.messages().empty());

  source.demand({"state.imu"});
  ASSERT_TRUE(waitFor([&] { return imu.getNumSubscribers() == 1; }));
  EXPECT_EQ(0u, velocity.getNumSubscribers());
  sensor_msgs::Imu sample;
  sample.header.frame_id = "old-generation";
  ASSERT_TRUE(waitFor([&] { imu.publish(sample); return !source.messages().empty(); }));
  source.demand({"state.velocity"});
  ASSERT_TRUE(waitFor([&] { return !imu.getNumSubscribers() && velocity.getNumSubscribers() == 1; }));
  const auto before = source.messages().size();
  sample.header.frame_id = "while-unsubscribed";
  imu.publish(sample);
  source.demand({"state.imu"});
  ASSERT_TRUE(waitFor([&] { return imu.getNumSubscribers() == 1 && !velocity.getNumSubscribers(); }));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(before, source.messages().size()); // no retired source replay
  sample.header.frame_id = "new-generation";
  ASSERT_TRUE(waitFor([&] { imu.publish(sample); return source.messages().size() > before; }));
  xgc::semantic::common::v1::ImuEstimate observed;
  ASSERT_TRUE(observed.ParseFromString(source.messages().back().message().payload().value()));
  EXPECT_EQ("new-generation", observed.frame_id());

  // A derived diagnostic owns the two source subscriptions even when their
  // raw channels are not selected. A stream-health consumer needs all three.
  source.demand({"diagnostic.offboard-input"});
  ASSERT_TRUE(waitFor([&] { return !imu.getNumSubscribers() && local.getNumSubscribers() == 1 &&
                                  attitude.getNumSubscribers() == 1; }));
  EXPECT_EQ(0u, timesync.getNumSubscribers());
  source.demand({"diagnostic.stream-health"});
  ASSERT_TRUE(waitFor([&] { return imu.getNumSubscribers() == 1 && velocity.getNumSubscribers() == 1 &&
                                  local.getNumSubscribers() == 1 && attitude.getNumSubscribers() == 1 &&
                                  timesync.getNumSubscribers() == 1; }));
  source.demand({});
  ASSERT_TRUE(waitFor([&] { return !imu.getNumSubscribers() && !velocity.getNumSubscribers() &&
                                  !local.getNumSubscribers() && !attitude.getNumSubscribers() &&
                                  !timesync.getNumSubscribers(); }));
  EXPECT_EQ(1u, state.getNumSubscribers());
  EXPECT_EQ(1u, mocap.getNumSubscribers());
  source.stop();
  spinner.stop();
}

TEST(StatusDemand, RealRosRetirementJoinsAnInFlightProducer) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle node;
  StatusDemandHarness source(true);
  auto imu = node.advertise<sensor_msgs::Imu>("/demand_sources/imu", 10, false);
  source.demand({"state.imu"});
  ASSERT_TRUE(waitFor([&] { return imu.getNumSubscribers() == 1; }));
  source.block();
  sensor_msgs::Imu value;
  value.header.frame_id = "body";
  ASSERT_TRUE(waitFor([&] { imu.publish(value); return source.waitEntered(); }));
  auto retirement = std::async(std::launch::async, [&] { source.demand({}); });
  EXPECT_EQ(std::future_status::timeout, retirement.wait_for(std::chrono::milliseconds(30)));
  source.release();
  ASSERT_EQ(std::future_status::ready, retirement.wait_for(std::chrono::seconds(3)));
  retirement.get();
  EXPECT_TRUE(waitFor([&] { return imu.getNumSubscribers() == 0; }));
  const auto count = source.messages().size();
  imu.publish(value);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(count, source.messages().size());
  source.stop();
  spinner.stop();
}

TEST(StatusDemand, RetiringStatusLeavesAnotherLocalRosConsumerSubscribed) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle node;
  StatusDemandHarness source(true);
  auto imu = node.advertise<sensor_msgs::Imu>("/demand_sources/imu", 10, false);
  std::atomic<unsigned> local_received{0};
  auto local = node.subscribe<sensor_msgs::Imu>("/demand_sources/imu", 10,
      [&](const sensor_msgs::Imu::ConstPtr &) { ++local_received; });
  ASSERT_TRUE(waitFor([&] { return imu.getNumSubscribers() > 0; }));
  sensor_msgs::Imu value;
  value.header.frame_id = "body";
  ASSERT_TRUE(waitFor([&] { imu.publish(value); return local_received.load() > 0; }));
  EXPECT_TRUE(source.messages().empty());
  source.demand({"state.imu"});
  ASSERT_TRUE(waitFor([&] { imu.publish(value); return !source.messages().empty(); }));
  source.demand({});
  const auto before = local_received.load();
  ASSERT_TRUE(waitFor([&] { imu.publish(value); return local_received.load() > before; }));
  EXPECT_TRUE(imu.getNumSubscribers() > 0);
  source.stop();
  spinner.stop();
}

TEST(StatusDemand, StopAndRetirementBothJoinARealRosCallback) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle node;
  StatusDemandHarness source(true);
  auto imu = node.advertise<sensor_msgs::Imu>("/demand_sources/imu", 10, false);
  source.demand({"state.imu"});
  ASSERT_TRUE(waitFor([&] { return imu.getNumSubscribers() == 1; }));
  source.block();
  sensor_msgs::Imu value;
  value.header.frame_id = "body";
  ASSERT_TRUE(waitFor([&] { imu.publish(value); return source.waitEntered(); }));
  auto retirement = std::async(std::launch::async, [&] { source.demand({}); });
  EXPECT_EQ(std::future_status::timeout, retirement.wait_for(std::chrono::milliseconds(30)));
  auto stopping = std::async(std::launch::async, [&] { source.stop(); });
  EXPECT_EQ(std::future_status::timeout, stopping.wait_for(std::chrono::milliseconds(30)));
  source.release();
  ASSERT_EQ(std::future_status::ready, retirement.wait_for(std::chrono::seconds(3)));
  retirement.get();
  ASSERT_EQ(std::future_status::ready, stopping.wait_for(std::chrono::seconds(3)));
  stopping.get();
  EXPECT_TRUE(waitFor([&] { return imu.getNumSubscribers() == 0; }));
  spinner.stop();
}

TEST(StatusDemand, PeriodicHealthSamplesTimeAfterTheSourceLock) {
  StatusDemandHarness source;
  source.demand({"state.imu", "diagnostic.stream-health"});
  source.periodicAcrossFirstSource();
  const auto frames = source.messages();
  bool found = false;
  for (auto it = frames.rbegin(); it != frames.rend(); ++it) {
    if (it->channel_id() != "diagnostic.stream-health") continue;
    xgc::semantic::common::v1::StreamHealthReport report;
    ASSERT_TRUE(report.ParseFromString(it->message().payload().value()));
    for (const auto &channel : report.channels()) {
      if (channel.channel_id() != "state.imu") continue;
      found = true;
      EXPECT_FALSE(channel.stale());
      EXPECT_GT(channel.source_rate_hz(), 0.0);
    }
    break;
  }
  EXPECT_TRUE(found);
}

TEST(StatusDemand, NoViewFreshSelectedSnapshotAndReopen) {
  StatusDemandHarness source;
  source.pose(1);
  source.pose(2);
  source.imu();
  source.state();
  source.periodic();
  ASSERT_TRUE(source.messages().empty());
  EXPECT_EQ(0u, source.encoded());
  const auto observed = source.rawObserved("state.pose");
  const auto health = source.health();
  EXPECT_TRUE(health.first);
  EXPECT_FALSE(health.second.empty());
  EXPECT_TRUE(source.messages().empty());
  source.demand({"state.pose"});
  auto frames = source.messages();
  ASSERT_EQ(1u, frames.size());
  xgc::semantic::common::v1::PoseEstimate pose;
  ASSERT_TRUE(pose.ParseFromString(frames[0].message().payload().value()));
  EXPECT_DOUBLE_EQ(2, pose.position().x());
  EXPECT_EQ(observed, static_cast<std::uint64_t>(frames[0].message().observed_unix_nanos()));
  source.imu();
  source.periodic();
  source.demand({"state.pose"});
  EXPECT_EQ(1u, source.messages().size());
  source.demand({});
  source.pose(3);
  source.imu();
  EXPECT_EQ(1u, source.messages().size());
  const auto latest_observed = source.rawObserved("state.pose");
  source.demand({"state.pose"});
  frames = source.messages();
  ASSERT_EQ(2u, frames.size());
  ASSERT_TRUE(pose.ParseFromString(frames[1].message().payload().value()));
  EXPECT_DOUBLE_EQ(3, pose.position().x());
  EXPECT_EQ(latest_observed, static_cast<std::uint64_t>(frames[1].message().observed_unix_nanos()));
  source.demand({});
}

TEST(StatusDemand, LastReleaseJoinsTheActualEmitter) {
  StatusDemandHarness source;
  source.demand({"state.pose"});
  source.block();
  std::thread producer([&] { source.pose(4); });
  const bool entered = source.waitEntered();
  if (!entered) {
    source.release();
    producer.join();
    FAIL() << "the selected source did not reach its emitter";
  }
  auto retirement = std::async(std::launch::async, [&] { source.demand({}); });
  EXPECT_EQ(std::future_status::timeout, retirement.wait_for(std::chrono::milliseconds(30)));
  source.release();
  producer.join();
  EXPECT_EQ(std::future_status::ready, retirement.wait_for(std::chrono::seconds(2)));
  retirement.get();
  const auto before = source.messages().size();
  source.pose(5);
  EXPECT_EQ(before, source.messages().size());
}

TEST(StatusDemand, EveryEnabledPx4ChannelSnapshotsOnlyItsOwnRawSource) {
  StatusDemandHarness source;
  source.seedAll();
  ASSERT_TRUE(source.messages().empty());
  EXPECT_EQ(0u, source.encoded());
  for (const std::string channel : {"state.pose", "state.mocap.pose", "state.vision.pose", "state.velocity",
                                    "state.mocap.velocity", "state.mocap.acceleration", "state.mocap.speed",
                                    "state.localization.error", "state.imu", "state.power", "state.health",
                                    "state.flight", "state.controller", "setpoint.local", "setpoint.attitude",
                                    "diagnostic.fcu-link", "diagnostic.offboard-input", "diagnostic.stream-health"}) {
    SCOPED_TRACE(channel);
    const auto before = source.messages().size();
    source.demand({channel});
    const auto frames = source.messages();
    ASSERT_EQ(before + 1, frames.size());
    EXPECT_EQ(channel, frames.back().channel_id());
    source.demand({});
  }
}

TEST(StatusDemand, LocalizationErrorLiveAndSnapshotUseTheSameTimedPair) {
  StatusDemandHarness source(false, "/unused_pose", "/unused_vision", {}, {}, 0.05);
  source.pose(0.0, ros::Time(10, 0));
  source.pose(0.1, ros::Time(10, 100000000));
  source.mocap(0.05, ros::Time(10, 100000000));
  ASSERT_TRUE(source.messages().empty());
  source.demand({"state.localization.error"});
  auto frames = source.messages();
  ASSERT_EQ(1u, frames.size());
  xgc::semantic::common::v1::DistanceEstimate error;
  ASSERT_TRUE(error.ParseFromString(frames.back().message().payload().value()));
  EXPECT_NEAR(0.0, error.meters(), 1e-12);
  EXPECT_EQ(10050000000LL, frames.back().message().source_time().nanoseconds());
  source.pose(0.2, ros::Time(10, 200000000));
  EXPECT_EQ(1u, source.messages().size());
  // A later reference callback must not recalculate the old mocap against now.
  source.demand({});
  source.demand({"state.localization.error"});
  frames = source.messages();
  ASSERT_EQ(2u, frames.size());
  ASSERT_TRUE(error.ParseFromString(frames.back().message().payload().value()));
  EXPECT_NEAR(0.0, error.meters(), 1e-12);
  EXPECT_EQ(10050000000LL, frames.back().message().source_time().nanoseconds());
}

TEST(StatusDemand, InvalidLatestMocapDoesNotReplayAnOlderValidSample) {
  StatusDemandHarness source;
  source.mocap(1);
  source.mocap(std::numeric_limits<double>::quiet_NaN());
  source.demand({"state.mocap.pose"});
  EXPECT_TRUE(source.messages().empty());
  source.demand({});
}

TEST(StatusDemand, InvalidLatestPositionDoesNotProduceAnOldLocalizationError) {
  StatusDemandHarness source;
  source.seedAll();
  source.mocap(std::numeric_limits<double>::quiet_NaN());
  source.demand({"state.localization.error"});
  EXPECT_TRUE(source.messages().empty());
  source.pose(11);
  source.mocap(3);
  ASSERT_EQ(1u, source.messages().size());
  source.demand({});
  source.pose(std::numeric_limits<double>::quiet_NaN());
  source.demand({"state.localization.error"});
  EXPECT_EQ(1u, source.messages().size());
  source.demand({});
}

TEST(StatusDemand, OffboardDiagnosticValidatesTheLatestRawSetpointOnDemand) {
  StatusDemandHarness source;
  source.state();
  source.localSetpoint(false);
  EXPECT_EQ(0u, source.encoded());
  source.demand({"diagnostic.offboard-input"});
  auto frames = source.messages();
  ASSERT_EQ(1u, frames.size());
  xgc::semantic::aerial::v1::OffboardInputStatus status;
  ASSERT_TRUE(status.ParseFromString(frames.back().message().payload().value()));
  bool invalid = false;
  for (const auto &blocker : status.blockers())
    invalid = invalid || blocker.code() == "offboard.setpoint.invalid";
  EXPECT_TRUE(invalid);
  source.demand({});
  source.localSetpoint(true);
  source.demand({"diagnostic.offboard-input"});
  frames = source.messages();
  ASSERT_EQ(2u, frames.size());
  ASSERT_TRUE(status.ParseFromString(frames.back().message().payload().value()));
  for (const auto &blocker : status.blockers())
    EXPECT_NE("offboard.setpoint.invalid", blocker.code());
  source.demand({});
}

TEST(StatusDemand, FrozenAdvancingStampAndRecoveryJumpReportHealthWithoutGatingVision) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle node;
  xgc2_ros1_robot_adapter::LocalizationProjectionConfig localization;
  localization.has_extrinsic = true;
  localization.marker_from_body_translation = {{0.05, 0.0, 0.0}};
  localization.marker_from_body_rotation = {{0.0, 0.0, 0.0, 1.0}};
  localization.offset_x = 1.0;
  localization.offset_y = -0.5;
  localization.offset_z = 0.25;
  StatusDemandHarness source(true, "/f10_recovery/pose", "/f10_recovery/vision",
                             localization, {}, 0.05);
  std::mutex received_mutex;
  std::vector<geometry_msgs::PoseStamped> received;
  auto vision = node.subscribe<geometry_msgs::PoseStamped>(
      "/f10_recovery/vision", 32,
      [&](const geometry_msgs::PoseStamped::ConstPtr &message) {
        std::lock_guard<std::mutex> lock(received_mutex);
        received.push_back(*message);
      });
  ASSERT_TRUE(waitFor([&] { return vision.getNumPublishers() > 0; }));

  auto has_fault = [](const xgc::semantic::common::v1::VehicleHealth &health,
                      const std::string &code) {
    for (const auto &fault : health.faults()) {
      if (fault.code() == code)
        return true;
    }
    return false;
  };

  const double expected_x = 3.05;
  const double expected_y = 0.5;
  const double expected_z = 1.75;

  // Replay "advancing stamp with identical pose" (new stamp, frozen P+Q).
  source.localPose(expected_x, expected_y, expected_z, 0.0, 0.0, 0.0, 1.0,
                   ros::Time(20, 0));
  for (int index = 0; index < 6; ++index) {
    const ros::Time mocap_stamp = ros::Time(20.05 + static_cast<double>(index) * 0.033);
    source.mocapPose(2.0, 1.0, 1.5, 0.0, 0.0, 0.0, 1.0, mocap_stamp);
  }
  ASSERT_TRUE(waitFor([&] {
    std::lock_guard<std::mutex> lock(received_mutex);
    return received.size() >= 6u;
  }));
  {
    std::lock_guard<std::mutex> lock(received_mutex);
    ASSERT_EQ(6u, received.size());
    for (const auto &pose : received) {
      EXPECT_DOUBLE_EQ(expected_x, pose.pose.position.x);
      EXPECT_DOUBLE_EQ(expected_y, pose.pose.position.y);
      EXPECT_DOUBLE_EQ(expected_z, pose.pose.position.z);
      EXPECT_DOUBLE_EQ(1.0, pose.pose.orientation.w);
    }
  }

  std::size_t before = source.messages().size();
  source.demand({"state.health"});
  auto frames = source.messages();
  ASSERT_GT(frames.size(), before);
  EXPECT_EQ("state.health", frames.back().channel_id());
  xgc::semantic::common::v1::VehicleHealth health;
  ASSERT_TRUE(health.ParseFromString(frames.back().message().payload().value()));
  using Health = xgc::semantic::common::v1::PositioningHealth;
  EXPECT_EQ(Health::POSITIONING_STATE_FROZEN, health.positioning().state());
  EXPECT_EQ(Health::POSITIONING_REASON_REPEAT_FRAME_WINDOW_FROZEN,
            health.positioning().reason());
  EXPECT_DOUBLE_EQ(0.0, health.positioning().window_spread_m());
  EXPECT_EQ(5u, health.positioning().sample_count());
  EXPECT_TRUE(has_fault(health, "mocap.position.frozen"));

  source.demand({});
  before = source.messages().size();
  source.demand({"state.vision.pose"});
  frames = source.messages();
  ASSERT_GT(frames.size(), before);
  xgc::semantic::common::v1::PoseEstimate vision_pose;
  ASSERT_TRUE(vision_pose.ParseFromString(frames.back().message().payload().value()));
  EXPECT_DOUBLE_EQ(expected_x, vision_pose.position().x());
  EXPECT_DOUBLE_EQ(expected_y, vision_pose.position().y());
  EXPECT_DOUBLE_EQ(expected_z, vision_pose.position().z());

  // Replay onsite 4.443 m recovery jump: injection continues without fallback
  // and health immediately switches to ACTIVE with exact spread and position error.
  source.demand({});
  source.localPose(expected_x, expected_y, expected_z, 0.0, 0.0, 0.0, 1.0,
                   ros::Time(20.35));
  source.mocapPose(2.0 + 4.443, 1.0, 1.5, 0.0, 0.0, 0.0, 1.0, ros::Time(20.40));
  ASSERT_TRUE(waitFor([&] {
    std::lock_guard<std::mutex> lock(received_mutex);
    return received.size() >= 7u;
  }));
  {
    std::lock_guard<std::mutex> lock(received_mutex);
    ASSERT_EQ(7u, received.size());
    EXPECT_NEAR(expected_x + 4.443, received.back().pose.position.x, 1e-12);
    EXPECT_DOUBLE_EQ(expected_y, received.back().pose.position.y);
    EXPECT_DOUBLE_EQ(expected_z, received.back().pose.position.z);
  }

  before = source.messages().size();
  source.demand({"state.health"});
  frames = source.messages();
  ASSERT_GT(frames.size(), before);
  ASSERT_TRUE(health.ParseFromString(frames.back().message().payload().value()));
  EXPECT_EQ(Health::POSITIONING_STATE_ACTIVE, health.positioning().state());
  EXPECT_EQ(Health::POSITIONING_REASON_WINDOW_VARIATION_OBSERVED,
            health.positioning().reason());
  EXPECT_NEAR(std::sqrt(5.0) * 4.443, health.positioning().window_spread_m(),
              1e-12);
  EXPECT_FALSE(has_fault(health, "mocap.position.frozen"));
  EXPECT_FALSE(has_fault(health, "mocap.position.timeout"));

  source.demand({});
  before = source.messages().size();
  source.demand({"state.localization.error"});
  frames = source.messages();
  ASSERT_GT(frames.size(), before);
  xgc::semantic::common::v1::DistanceEstimate error;
  ASSERT_TRUE(error.ParseFromString(frames.back().message().payload().value()));
  EXPECT_NEAR(4.443, error.meters(), 1e-9);

  // At 250 ms (< 1.0 s), state.health MUST remain ACTIVE; exceeding 1.0 s
  // transitions state.health to TIMED_OUT.
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  source.demand({});
  before = source.messages().size();
  source.demand({"state.health"});
  frames = source.messages();
  ASSERT_GT(frames.size(), before);
  ASSERT_TRUE(health.ParseFromString(frames.back().message().payload().value()));
  EXPECT_EQ(Health::POSITIONING_STATE_ACTIVE, health.positioning().state());
  EXPECT_FALSE(has_fault(health, "mocap.position.timeout"));

  std::this_thread::sleep_for(std::chrono::milliseconds(800));
  source.demand({});
  before = source.messages().size();
  source.demand({"state.health"});
  frames = source.messages();
  ASSERT_GT(frames.size(), before);
  ASSERT_TRUE(health.ParseFromString(frames.back().message().payload().value()));
  EXPECT_EQ(Health::POSITIONING_STATE_TIMED_OUT, health.positioning().state());
  EXPECT_EQ(Health::POSITIONING_REASON_VRPN_TIMEOUT, health.positioning().reason());
  EXPECT_TRUE(has_fault(health, "mocap.position.timeout"));
  source.stop();
}

TEST(StatusDemand, AttitudeFlipInMocapKeepsSmallPositionErrorAndForwardsFlippedQuaternion) {
  constexpr double kPi = 3.14159265358979323846;
  StatusDemandHarness source(false, "/unused_pose", "/unused_vision", {}, {}, 0.05);
  source.localPose(1.0, -2.0, 0.5, 0.0, 0.0, 0.0, 1.0, ros::Time(30, 0));
  source.mocapPose(1.0, -2.0, 0.5, 0.0, 0.0, 0.0, 1.0, ros::Time(30.05));

  const double flip_angles[] = {179.0, 172.0, 178.0, 179.0, 172.0, 178.0};
  for (std::size_t index = 0; index < 6; ++index) {
    const double t = 30.1 + static_cast<double>(index) * 0.1;
    const double half = (flip_angles[index] * kPi / 180.0) * 0.5;
    source.localPose(1.0, -2.0, 0.5, 0.0, 0.0, 0.0, 1.0, ros::Time(t - 0.05));
    source.mocapPose(1.0, -2.0, 0.5, 0.0, 0.0, std::sin(half), std::cos(half),
                     ros::Time(t));

    source.demand({});
    std::size_t before = source.messages().size();
    source.demand({"state.localization.error"});
    auto frames = source.messages();
    ASSERT_GT(frames.size(), before);
    xgc::semantic::common::v1::DistanceEstimate error;
    ASSERT_TRUE(error.ParseFromString(frames.back().message().payload().value()));
    EXPECT_DOUBLE_EQ(0.0, error.meters());

    source.demand({});
    before = source.messages().size();
    source.demand({"state.vision.pose"});
    frames = source.messages();
    ASSERT_GT(frames.size(), before);
    xgc::semantic::common::v1::PoseEstimate vision;
    ASSERT_TRUE(vision.ParseFromString(frames.back().message().payload().value()));
    EXPECT_NEAR(std::sin(half), vision.orientation().z(), 1e-12);
    EXPECT_NEAR(std::cos(half), vision.orientation().w(), 1e-12);
  }

  source.demand({});
  const std::size_t before = source.messages().size();
  source.demand({"state.health"});
  const auto frames = source.messages();
  ASSERT_GT(frames.size(), before);
  xgc::semantic::common::v1::VehicleHealth health;
  ASSERT_TRUE(health.ParseFromString(frames.back().message().payload().value()));
  EXPECT_EQ(xgc::semantic::common::v1::PositioningHealth::POSITIONING_STATE_FROZEN,
            health.positioning().state());
  EXPECT_DOUBLE_EQ(0.0, health.positioning().window_spread_m());
}

TEST(StatusDemand,
     InvalidMocapPublishesCanonicalInvalidVisionWithoutPoisoningCanonicalPose) {
  // Zero status_demand_ initially: Same-Wire Invalid on vision_pose/pose must
  // run unconditionally independent of any diagnostics or demand switch.
  StatusDemandHarness source(true, "/invalid_test/canonical",
                             "/invalid_test/vision", {}, {}, 0.05,
                             "invalid_uav", "/invalid_test");

  ros::NodeHandle nh;
  std::mutex ros_mutex;
  std::vector<geometry_msgs::PoseStamped> canonical_poses;
  std::vector<geometry_msgs::PoseStamped> vision_poses;
  ros::Subscriber canonical_sub = nh.subscribe<geometry_msgs::PoseStamped>(
      "/invalid_test/canonical", 64,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        canonical_poses.push_back(*msg);
      });
  ros::Subscriber vision_sub = nh.subscribe<geometry_msgs::PoseStamped>(
      "/invalid_test/vision", 64,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        vision_poses.push_back(*msg);
      });

  const auto connect_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < connect_deadline) {
    ros::spinOnce();
    if (canonical_sub.getNumPublishers() > 0 &&
        vision_sub.getNumPublishers() > 0) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(canonical_sub.getNumPublishers(), 0u);
  ASSERT_GT(vision_sub.getNumPublishers(), 0u);

  auto wait_counts = [&](std::size_t exp_canonical, std::size_t exp_vision) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      ros::spinOnce();
      {
        std::lock_guard<std::mutex> lock(ros_mutex);
        if (canonical_poses.size() >= exp_canonical &&
            vision_poses.size() >= exp_vision) {
          break;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ros::spinOnce();
    std::lock_guard<std::mutex> lock(ros_mutex);
    EXPECT_EQ(exp_canonical, canonical_poses.size());
    EXPECT_EQ(exp_vision, vision_poses.size());
  };

  auto expect_all_nan_pose = [](const geometry_msgs::PoseStamped &msg,
                                 const ros::Time &expected_stamp) {
    EXPECT_EQ(expected_stamp, msg.header.stamp);
    EXPECT_LE(msg.header.frame_id.size(),
              xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes);
    EXPECT_TRUE(std::isnan(msg.pose.position.x));
    EXPECT_TRUE(std::isnan(msg.pose.position.y));
    EXPECT_TRUE(std::isnan(msg.pose.position.z));
    EXPECT_TRUE(std::isnan(msg.pose.orientation.x));
    EXPECT_TRUE(std::isnan(msg.pose.orientation.y));
    EXPECT_TRUE(std::isnan(msg.pose.orientation.z));
    EXPECT_TRUE(std::isnan(msg.pose.orientation.w));
  };

  // Seed one valid pose first so we prove old poses are NEVER repeated on invalid input.
  source.mocapPose(1.5, -0.5, 2.0, 0.0, 0.0, 0.0, 1.0, ros::Time(10, 0));
  wait_counts(1u, 1u);

  struct InvalidCase {
    double x, y, z, qx, qy, qz, qw;
    ros::Time stamp;
    std::string frame_id;
  };
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const std::string oversized_frame(
      xgc2_ros1_robot_adapter::kMaximumTelemetryItemBytes + 128u, 'f');
  const std::vector<InvalidCase> cases{
      {1.5, -0.5, 2.0, 0.0, 0.0, 0.0, 0.0, ros::Time(11, 100), "world"},
      {1.5, -0.5, 2.0, 0.0, 0.0, 0.0, 0.94, ros::Time(11, 200), "world"},
      {1.5, -0.5, 2.0, 0.0, 0.0, 0.0, 1.06, ros::Time(11, 300), "world"},
      {nan, -0.5, 2.0, 0.0, 0.0, 0.0, 1.0, ros::Time(11, 400), "world"},
      {1.5, -0.5, inf, 0.0, 0.0, 0.0, 1.0, ros::Time(11, 500), oversized_frame},
  };

  for (std::size_t i = 0u; i < cases.size(); ++i) {
    geometry_msgs::PoseStamped msg;
    msg.header.stamp = cases[i].stamp;
    msg.header.frame_id = cases[i].frame_id;
    msg.pose.position.x = cases[i].x;
    msg.pose.position.y = cases[i].y;
    msg.pose.position.z = cases[i].z;
    msg.pose.orientation.x = cases[i].qx;
    msg.pose.orientation.y = cases[i].qy;
    msg.pose.orientation.z = cases[i].qz;
    msg.pose.orientation.w = cases[i].qw;
    source.mocapPoseMessage(msg);
    // Canonical pose publisher stays at 1 (NEVER receives NaN or repeats),
    // while vision publisher emits a Canonical Invalid NaN PoseStamped every time.
    wait_counts(1u, 2u + i);
    std::lock_guard<std::mutex> lock(ros_mutex);
    expect_all_nan_pose(vision_poses.back(), cases[i].stamp);
  }

  // Canonical pose remained finite-only throughout.
  {
    std::lock_guard<std::mutex> lock(ros_mutex);
    ASSERT_EQ(1u, canonical_poses.size());
    EXPECT_DOUBLE_EQ(1.5, canonical_poses[0].pose.position.x);
    EXPECT_TRUE(std::isfinite(canonical_poses[0].pose.orientation.w));
  }
  source.stop();
}

TEST(StatusDemand, ValidPosesAfterInvalidOrOutagePublishImmediatelyWithoutHold) {
  StatusDemandHarness source(true, "/recovery_pass/canonical",
                             "/recovery_pass/vision", {}, {}, 0.05,
                             "recovery_uav", "/recovery_pass");

  ros::NodeHandle nh;
  std::mutex ros_mutex;
  std::vector<geometry_msgs::PoseStamped> canonical_poses;
  std::vector<geometry_msgs::PoseStamped> vision_poses;
  ros::Subscriber canonical_sub = nh.subscribe<geometry_msgs::PoseStamped>(
      "/recovery_pass/canonical", 64,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        canonical_poses.push_back(*msg);
      });
  ros::Subscriber vision_sub = nh.subscribe<geometry_msgs::PoseStamped>(
      "/recovery_pass/vision", 64,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        vision_poses.push_back(*msg);
      });

  const auto connect_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < connect_deadline) {
    ros::spinOnce();
    if (canonical_sub.getNumPublishers() > 0 &&
        vision_sub.getNumPublishers() > 0) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(canonical_sub.getNumPublishers(), 0u);
  ASSERT_GT(vision_sub.getNumPublishers(), 0u);

  auto wait_counts = [&](std::size_t exp_canonical, std::size_t exp_vision) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      ros::spinOnce();
      {
        std::lock_guard<std::mutex> lock(ros_mutex);
        if (canonical_poses.size() >= exp_canonical &&
            vision_poses.size() >= exp_vision) {
          break;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    std::lock_guard<std::mutex> lock(ros_mutex);
    EXPECT_EQ(exp_canonical, canonical_poses.size());
    EXPECT_EQ(exp_vision, vision_poses.size());
  };

  source.state();
  source.mocapPose(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(20.0));
  wait_counts(1u, 1u);

  // Invalid burst -> Canonical Invalid emitted on vision, canonical unchanged.
  source.mocapPose(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, ros::Time(20.02));
  source.mocapPose(std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0, 0.0, 0.0,
                   0.0, 1.0, ros::Time(20.04));
  wait_counts(1u, 3u);

  // Outage beyond 1.0 s positioning timeout.
  std::this_thread::sleep_for(std::chrono::milliseconds(1050));

  // Single valid pose with a large 5.0 m jump MUST pass through immediately on
  // frame 1 with zero VisionInjectionGate multi-frame hold.
  source.mocapPose(6.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(20.32));
  wait_counts(2u, 4u);
  {
    std::lock_guard<std::mutex> lock(ros_mutex);
    EXPECT_DOUBLE_EQ(6.0, canonical_poses.back().pose.position.x);
    EXPECT_DOUBLE_EQ(6.0, vision_poses.back().pose.position.x);
    EXPECT_DOUBLE_EQ(1.0, vision_poses.back().pose.orientation.w);
  }
  source.stop();
}

TEST(StatusDemand,
     HealthTimeout250msTransitionEmissionAndFourWayTruthNeverClaimsEvFusing) {
  StatusDemandHarness source(true, "/truth_test/canonical",
                             "/truth_test/vision", {}, {}, 0.05, "truth_uav",
                             "/truth_test");
  source.state();
  source.demand({"state.health"});

  auto has_fault = [](const xgc::semantic::common::v1::VehicleHealth &health,
                      const std::string &code) {
    for (const auto &fault : health.faults()) {
      if (fault.code() == code)
        return true;
    }
    return false;
  };
  auto count_health_messages = [&]() {
    std::size_t count = 0u;
    for (const auto &msg : source.messages()) {
      if (msg.channel_id() == "state.health")
        ++count;
    }
    return count;
  };
  auto latest_health = [&]() {
    const auto frames = source.messages();
    xgc::semantic::common::v1::VehicleHealth out;
    for (std::size_t i = frames.size(); i > 0u; --i) {
      if (frames[i - 1u].channel_id() == "state.health" &&
          out.ParseFromString(frames[i - 1u].message().payload().value())) {
        return out;
      }
    }
    ADD_FAILURE() << "missing state.health message";
    return out;
  };

  // Start with valid moving mocap poses: internal positioning and HealthTruth
  // update immediately on callbacks while state.health stays rate-gated at 2 Hz
  // (0 extra emissions inside the 500 ms window after the initial demand snapshot).
  source.clearMessages();
  double t = 30.0;
  for (int i = 0; i < 6; ++i) {
    t += 0.02;
    source.localPose(0.5 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
                     ros::Time(t - 0.05));
    source.mocapPose(0.5 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t));
  }
  EXPECT_EQ(0u, count_health_messages());
  EXPECT_EQ(xgc2_ros1_robot_adapter::MocapInputState::kActive,
            source.healthTruth().mocap_input.state);

  // Wait 120 ms (< 250 ms timeout): positioning must STILL be ACTIVE (not TIMED_OUT),
  // and periodic() inside 500 ms must NOT bypass the 2 Hz state.health limit.
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  source.clearMessages();
  source.periodic();
  EXPECT_EQ(0u, count_health_messages());
  EXPECT_EQ(xgc2_ros1_robot_adapter::MocapInputState::kActive,
            source.healthTruth().mocap_input.state);

  // Send invalid mocap pose: internal HealthTruth & DescribeHealth transition
  // immediately to INVALID, while state.health stays strictly gated at <= 2 Hz.
  source.clearMessages();
  t += 0.13;
  source.mocapPose(2.5, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, ros::Time(t));
  source.periodic();
  EXPECT_EQ(0u, count_health_messages());
  {
    const auto truth = source.healthTruth();
    EXPECT_EQ(xgc2_ros1_robot_adapter::MocapInputState::kInvalid,
              truth.mocap_input.state);
    EXPECT_EQ(xgc2_ros1_robot_adapter::VisionOutputState::kPublishingInvalid,
              truth.vision_output);
    EXPECT_EQ(1u, truth.mocap_input.invalid_sample_count);
    EXPECT_EQ("UNKNOWN", truth.ev_fusion_state);
    EXPECT_EQ(
        "VRPN mocap input is invalid; publishing Canonical Invalid vision pose",
        source.health().second);
  }

  // Wait past both the 1.0 s positioning timeout and the 500 ms (2 Hz)
  // state.health cadence from the initial snapshot; next scheduled periodic
  // health emits TIMED_OUT AND preserves the prior transient invalid anomaly.
  source.clearMessages();
  std::this_thread::sleep_for(std::chrono::milliseconds(1050));
  source.state();
  source.periodic();
  ASSERT_EQ(1u, count_health_messages());
  {
    const auto h = latest_health();
    EXPECT_EQ(xgc::semantic::common::v1::PositioningHealth::
                  POSITIONING_STATE_TIMED_OUT,
              h.positioning().state());
    EXPECT_TRUE(has_fault(h, "mocap.position.timeout"));
    EXPECT_TRUE(has_fault(h, "mocap.input.invalid_observed"));
    EXPECT_EQ(xgc2_ros1_robot_adapter::MocapInputState::kTimedOut,
              source.healthTruth().mocap_input.state);
  }

  // MAVLink #230 healthy flags + zero position proximity MUST report generic
  // estimator health only, NEVER claim "EV FUSING", and keep ev_fusion_state="UNKNOWN".
  for (int i = 0; i < 6; ++i) {
    t += 0.02;
    source.localPose(3.0 + 0.1 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
                     ros::Time(t - 0.05));
    source.mocapPose(3.0 + 0.1 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t));
  }
  mavros_msgs::EstimatorStatus est_ok;
  est_ok.attitude_status_flag = true;
  est_ok.velocity_horiz_status_flag = true;
  est_ok.velocity_vert_status_flag = true;
  est_ok.pos_horiz_rel_status_flag = true;
  est_ok.pos_horiz_abs_status_flag = true;
  est_ok.pos_vert_abs_status_flag = true;
  est_ok.pred_pos_horiz_rel_status_flag = true;
  est_ok.pred_pos_horiz_abs_status_flag = true;
  source.estimatorStatus(est_ok);
  source.demand({});
  source.demand({"state.health"});
  {
    const auto truth = source.healthTruth();
    EXPECT_EQ(xgc2_ros1_robot_adapter::MocapInputState::kActive,
              truth.mocap_input.state);
    EXPECT_EQ(xgc2_ros1_robot_adapter::VisionOutputState::kPublishingValid,
              truth.vision_output);
    EXPECT_EQ(xgc2_ros1_robot_adapter::EstimatorHealthState::kHealthy,
              truth.estimator_health.state);
    EXPECT_TRUE(truth.estimator_health.active_degraded_flags.empty());
    EXPECT_EQ("UNKNOWN", truth.ev_fusion_state);
    const auto h = latest_health();
    EXPECT_EQ("MAVROS telemetry is healthy", h.summary());
    EXPECT_EQ(std::string::npos, h.summary().find("EV FUSING"));
    for (const auto &fault : h.faults()) {
      EXPECT_EQ(std::string::npos, fault.summary().find("EV FUSING"));
      EXPECT_EQ(std::string::npos, fault.code().find("ev_fusing"));
    }
  }

  // Degraded MAVLink #230 flags expose generic EKF flags while ev_fusion_state stays UNKNOWN.
  mavros_msgs::EstimatorStatus est_bad;
  est_bad.attitude_status_flag = false;
  est_bad.const_pos_mode_status_flag = true;
  est_bad.gps_glitch_status_flag = true;
  source.estimatorStatus(est_bad);
  source.demand({});
  source.demand({"state.health"});
  {
    const auto truth = source.healthTruth();
    EXPECT_EQ(xgc2_ros1_robot_adapter::EstimatorHealthState::kDegraded,
              truth.estimator_health.state);
    EXPECT_EQ("UNKNOWN", truth.ev_fusion_state);
    const auto h = latest_health();
    EXPECT_TRUE(has_fault(h, "estimator.attitude.unhealthy"));
    EXPECT_TRUE(has_fault(h, "estimator.const_pos_mode"));
    EXPECT_TRUE(has_fault(h, "estimator.gps_glitch"));
  }
  source.stop();
}

TEST(StatusDemand,
     RapidGoodBadAlternationNeverExceedsConfiguredHealthTelemetryRate) {
  ros::AsyncSpinner spinner(2);
  spinner.start();
  StatusDemandHarness source(true, "/burst_rate/canonical",
                             "/burst_rate/vision", {}, {}, 0.05, "burst_uav",
                             "/burst_rate");

  ros::NodeHandle nh;
  std::mutex ros_mutex;
  std::vector<geometry_msgs::PoseStamped> canonical_poses;
  std::vector<geometry_msgs::PoseStamped> vision_poses;
  ros::Subscriber canonical_sub = nh.subscribe<geometry_msgs::PoseStamped>(
      "/burst_rate/canonical", 64,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        canonical_poses.push_back(*msg);
      });
  ros::Subscriber vision_sub = nh.subscribe<geometry_msgs::PoseStamped>(
      "/burst_rate/vision", 64,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        vision_poses.push_back(*msg);
      });

  const auto connect_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < connect_deadline) {
    ros::spinOnce();
    if (canonical_sub.getNumPublishers() > 0 &&
        vision_sub.getNumPublishers() > 0) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(canonical_sub.getNumPublishers(), 0u);
  ASSERT_GT(vision_sub.getNumPublishers(), 0u);

  auto count_health_messages = [&]() {
    std::size_t count = 0u;
    for (const auto &msg : source.messages()) {
      if (msg.channel_id() == "state.health")
        ++count;
    }
    return count;
  };
  auto fault_summary = [](const xgc::semantic::common::v1::VehicleHealth &health,
                          const std::string &code, std::string *summary_out) {
    for (const auto &fault : health.faults()) {
      if (fault.code() == code) {
        if (summary_out != nullptr)
          *summary_out = fault.summary();
        return true;
      }
    }
    return false;
  };

  source.state();
  // Initial snapshot sets the 2 Hz baseline timestamp; clear prior messages and
  // burst 20 alternating good/bad mocap samples within < 0.4 s.
  source.demand({"state.health"});
  ASSERT_EQ(1u, count_health_messages());
  source.clearMessages();
  const auto burst_started = std::chrono::steady_clock::now();

  double t = 40.0;
  for (int i = 0; i < 20; ++i) {
    t += 0.015;
    if (i % 2 == 0) {
      // Invalid (zero quaternion) -> Canonical Invalid NaN on vision only.
      source.mocapPose(1.0 + 0.05 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0,
                       ros::Time(t));
    } else {
      // Valid -> finite on both canonical and vision. Ending on i == 19 puts
      // latest state back to good (good -> bad -> good recovery before tick).
      source.mocapPose(1.0 + 0.05 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
                       ros::Time(t));
    }
    source.periodic();
    ros::spinOnce();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  const auto elapsed = std::chrono::steady_clock::now() - burst_started;
  ASSERT_LT(elapsed, std::chrono::milliseconds(400));

  // Vision gets all 20 frames (10 qNaN + 10 finite) immediately; canonical stays
  // strictly finite (10 frames only).
  const auto wait_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < wait_deadline) {
    ros::spinOnce();
    {
      std::lock_guard<std::mutex> lock(ros_mutex);
      if (canonical_poses.size() >= 10u && vision_poses.size() >= 20u)
        break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  {
    std::lock_guard<std::mutex> lock(ros_mutex);
    ASSERT_EQ(10u, canonical_poses.size());
    ASSERT_EQ(20u, vision_poses.size());
    std::size_t nan_vision = 0u, valid_vision = 0u;
    for (const auto &v : vision_poses) {
      if (std::isnan(v.pose.position.x) && std::isnan(v.pose.orientation.w))
        ++nan_vision;
      else if (std::isfinite(v.pose.position.x) &&
               std::isfinite(v.pose.orientation.w))
        ++valid_vision;
    }
    EXPECT_EQ(10u, nan_vision);
    EXPECT_EQ(10u, valid_vision);
    for (const auto &c : canonical_poses) {
      EXPECT_TRUE(std::isfinite(c.pose.position.x));
      EXPECT_TRUE(std::isfinite(c.pose.orientation.w));
    }
  }

  // Strictly <= 2 Hz: 0 state.health messages emitted during the < 0.4 s burst.
  EXPECT_EQ(0u, count_health_messages());
  EXPECT_EQ(10u, source.healthTruth().mocap_input.invalid_sample_count);

  // Wait until >= 520 ms has elapsed since the initial snapshot, send valid
  // moving poses, and let periodic() emit the next scheduled 2 Hz state.health.
  const auto since_start = std::chrono::steady_clock::now() - burst_started;
  if (since_start < std::chrono::milliseconds(520)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(520) - since_start);
  }
  source.state();
  t += 0.25;
  source.mocapPose(2.5, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t));
  source.periodic();
  ASSERT_EQ(1u, count_health_messages());
  {
    xgc::semantic::common::v1::VehicleHealth h;
    for (const auto &msg : source.messages()) {
      if (msg.channel_id() == "state.health") {
        ASSERT_TRUE(h.ParseFromString(msg.message().payload().value()));
      }
    }
    std::string summary;
    EXPECT_TRUE(fault_summary(h, "mocap.input.invalid_observed", &summary));
    EXPECT_NE(std::string::npos, summary.find("window_invalid=10"));
    EXPECT_NE(std::string::npos, summary.find("total_invalid=10"));
    EXPECT_EQ("UNKNOWN", source.healthTruth().ev_fusion_state);
  }

  // Next scheduled 2 Hz tick with only clean poses clears the one-window fault.
  source.clearMessages();
  std::this_thread::sleep_for(std::chrono::milliseconds(520));
  source.state();
  t += 0.1;
  source.mocapPose(2.6, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t));
  source.periodic();
  ASSERT_EQ(1u, count_health_messages());
  {
    xgc::semantic::common::v1::VehicleHealth h;
    for (const auto &msg : source.messages()) {
      if (msg.channel_id() == "state.health") {
        ASSERT_TRUE(h.ParseFromString(msg.message().payload().value()));
      }
    }
    EXPECT_FALSE(fault_summary(h, "mocap.input.invalid_observed", nullptr));
  }
  source.stop();
  spinner.stop();
}

TEST(StatusDemand, EventDrivenPassThroughPublishesVisionWhileEmittingHonestDiagnostics) {
  constexpr double kPi = 3.14159265358979323846;
  auto build_vrpn = [](const std::string &profile_id) {
    xgc2_ros1_robot_adapter::RobotConfig cfg;
    cfg.robot_id = "prod_safe";
    cfg.profile_id = profile_id;
    cfg.parameters["namespace"] = "/prod_safe";
    cfg.parameters["mocap_rigid_body"] = "uav1";
    cfg.parameters["mocap_source_root"] = "/vrpn_client_node";
    cfg.parameters["localization_offset_x"] = "0.0";
    cfg.parameters["localization_offset_y"] = "0.0";
    cfg.parameters["localization_offset_z"] = "0.0";
    cfg.parameters["positioning_frame_number"] = "5";
    cfg.parameters["positioning_comparison_threshold_m"] = "0.05";
    NativeProfileConfig native;
    std::string error;
    EXPECT_TRUE(BuildNativeProfileConfig(cfg, &native, &error)) << error;
    return native;
  };
  const auto physical_native = build_vrpn("px4-multirotor.physical.vrpn");
  const auto gazebo_native = build_vrpn("px4-multirotor.gazebo.vrpn");
  EXPECT_TRUE(physical_native.publish_vision);
  EXPECT_TRUE(gazebo_native.publish_vision);
  EXPECT_FALSE(physical_native.estimator_status_endpoint.empty());

  StatusDemandHarness source(true, "/default_off/canonical",
                             "/default_off/vision", {}, {}, 0.05,
                             "prod_safe", "/default_off");
  ros::NodeHandle nh;
  std::mutex ros_mutex;
  std::vector<geometry_msgs::PoseStamped> vision_poses;
  ros::Subscriber vision_sub = nh.subscribe<geometry_msgs::PoseStamped>(
      "/default_off/vision", 50,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        vision_poses.push_back(*msg);
      });
  const auto connect_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < connect_deadline) {
    ros::spinOnce();
    if (vision_sub.getNumPublishers() > 0)
      break;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(vision_sub.getNumPublishers(), 0u);

  auto wait_vision = [&](std::size_t expected) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      ros::spinOnce();
      {
        std::lock_guard<std::mutex> lock(ros_mutex);
        if (vision_poses.size() >= expected)
          break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    std::lock_guard<std::mutex> lock(ros_mutex);
    EXPECT_EQ(expected, vision_poses.size());
  };
  auto has_fault = [](const xgc::semantic::common::v1::VehicleHealth &health,
                      const std::string &code) {
    for (const auto &fault : health.faults()) {
      if (fault.code() == code)
        return true;
    }
    return false;
  };
  auto fetch_health = [&]() {
    source.demand({});
    const std::size_t before = source.messages().size();
    source.demand({"state.health"});
    const auto frames = source.messages();
    xgc::semantic::common::v1::VehicleHealth health;
    for (std::size_t i = frames.size(); i > before; --i) {
      if (frames[i - 1].channel_id() == "state.health" &&
          health.ParseFromString(frames[i - 1].message().payload().value())) {
        return health;
      }
    }
    ADD_FAILURE() << "missing state.health";
    return health;
  };
  auto fetch_error = [&]() {
    source.demand({});
    const std::size_t before = source.messages().size();
    source.demand({"state.localization.error"});
    const auto frames = source.messages();
    for (std::size_t i = frames.size(); i > before; --i) {
      if (frames[i - 1].channel_id() == "state.localization.error") {
        xgc::semantic::common::v1::DistanceEstimate dist;
        if (dist.ParseFromString(frames[i - 1].message().payload().value()))
          return dist.meters();
      }
    }
    ADD_FAILURE() << "missing state.localization.error";
    return -1.0;
  };

  source.state();
  double t = 20.0;
  for (int i = 0; i < 6; ++i) {
    t += 0.02;
    source.localPose(0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t - 0.05));
    source.mocapPose(0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t));
  }
  wait_vision(6);

  // Default-off gate NEVER holds 4.443 m jump, still reports truthful error.
  t += 0.02;
  source.localPose(0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t - 0.05));
  source.mocapPose(4.443, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t));
  wait_vision(7);
  EXPECT_NEAR(4.443, fetch_error(), 1e-6);

  // 179 deg flip passes through without hold, emits non-intrusive
  // mocap.attitude.divergence and keeps online == true.
  t += 0.02;
  const double half = (179.0 * kPi / 180.0) * 0.5;
  source.localPose(4.443, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t - 0.05));
  source.mocapPose(4.443, 0.0, 1.0, 0.0, 0.0, std::sin(half), std::cos(half),
                   ros::Time(t));
  wait_vision(8);
  {
    const auto health = fetch_health();
    EXPECT_TRUE(health.online());
    EXPECT_TRUE(has_fault(health, "mocap.attitude.divergence"));
    EXPECT_EQ("Mocap attitude diverges from flight controller", health.summary());
  }
  source.stop();
}

TEST(StatusDemand, LiveRosMocapSubscriberQueueOneDropsIntermediateBursts) {
  StatusDemandHarness source(true, "/queue1/canonical", "/queue1/vision", {}, {},
                             0.05, "queue1", "/queue1");

  ros::NodeHandle nh;
  ros::Publisher mocap_pub =
      nh.advertise<geometry_msgs::PoseStamped>("/queue1/mocap", 50);
  std::mutex ros_mutex;
  std::vector<geometry_msgs::PoseStamped> vision_poses;
  ros::Subscriber vision_sub = nh.subscribe<geometry_msgs::PoseStamped>(
      "/queue1/vision", 50,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        vision_poses.push_back(*msg);
      });

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < deadline) {
    ros::spinOnce();
    if (mocap_pub.getNumSubscribers() > 0 && vision_sub.getNumPublishers() > 0)
      break;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(mocap_pub.getNumSubscribers(), 0u);
  ASSERT_GT(vision_sub.getNumPublishers(), 0u);

  // Publish 20 frames rapidly without spinning callbacks so roscpp's
  // queue_size=1 subscription drops stale backlog and delivers the newest pose.
  for (int i = 1; i <= 20; ++i) {
    geometry_msgs::PoseStamped msg;
    msg.header.frame_id = "world";
    msg.header.stamp = ros::Time(30.0 + 0.02 * i);
    msg.pose.position.x = static_cast<double>(i);
    msg.pose.position.z = 1.0;
    msg.pose.orientation.w = 1.0;
    mocap_pub.publish(msg);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(60));

  const auto pump_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < pump_deadline) {
    ros::spinOnce();
    {
      std::lock_guard<std::mutex> lock(ros_mutex);
      if (!vision_poses.empty() && vision_poses.back().pose.position.x >= 20.0)
        break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  ros::spinOnce();
  {
    std::lock_guard<std::mutex> lock(ros_mutex);
    ASSERT_FALSE(vision_poses.empty());
    EXPECT_LT(vision_poses.size(), 5u);
    EXPECT_NEAR(20.0, vision_poses.back().pose.position.x, 1e-9);
  }
  source.stop();
}

TEST(StatusDemand, MultiUavSingleProcessIsolatesVisionPassThroughAndHealth) {
  StatusDemandHarness uav1(true, "/uav1_src/canonical", "/uav1_src/vision", {},
                           {}, 0.05, "uav1", "/uav1_src");
  StatusDemandHarness uav2(true, "/uav2_src/canonical", "/uav2_src/vision", {},
                           {}, 0.05, "uav2", "/uav2_src");
  StatusDemandHarness uav3(true, "/uav3_src/canonical", "/uav3_src/vision", {},
                           {}, 0.05, "uav3", "/uav3_src");

  ros::NodeHandle nh;
  std::mutex ros_mutex;
  std::vector<geometry_msgs::PoseStamped> v1, v2, v3;
  ros::Subscriber s1 = nh.subscribe<geometry_msgs::PoseStamped>(
      "/uav1_src/vision", 50,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        v1.push_back(*msg);
      });
  ros::Subscriber s2 = nh.subscribe<geometry_msgs::PoseStamped>(
      "/uav2_src/vision", 50,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        v2.push_back(*msg);
      });
  ros::Subscriber s3 = nh.subscribe<geometry_msgs::PoseStamped>(
      "/uav3_src/vision", 50,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(ros_mutex);
        v3.push_back(*msg);
      });

  const auto connect_deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < connect_deadline) {
    ros::spinOnce();
    if (s1.getNumPublishers() > 0 && s2.getNumPublishers() > 0 &&
        s3.getNumPublishers() > 0)
      break;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(s1.getNumPublishers(), 0u);
  ASSERT_GT(s2.getNumPublishers(), 0u);
  ASSERT_GT(s3.getNumPublishers(), 0u);

  auto wait_counts = [&](std::size_t e1, std::size_t e2, std::size_t e3) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      ros::spinOnce();
      {
        std::lock_guard<std::mutex> lock(ros_mutex);
        if (v1.size() >= e1 && v2.size() >= e2 && v3.size() >= e3)
          break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    ros::spinOnce();
    std::lock_guard<std::mutex> lock(ros_mutex);
    EXPECT_EQ(e1, v1.size());
    EXPECT_EQ(e2, v2.size());
    EXPECT_EQ(e3, v3.size());
  };
  auto fetch_health = [](StatusDemandHarness &h) {
    h.demand({});
    const std::size_t before = h.messages().size();
    h.demand({"state.health"});
    const auto frames = h.messages();
    xgc::semantic::common::v1::VehicleHealth out;
    for (std::size_t i = frames.size(); i > before; --i) {
      if (frames[i - 1].channel_id() == "state.health" &&
          out.ParseFromString(frames[i - 1].message().payload().value()))
        return out;
    }
    ADD_FAILURE() << "missing state.health";
    return out;
  };
  auto has_fault = [](const xgc::semantic::common::v1::VehicleHealth &health,
                      const std::string &code) {
    for (const auto &fault : health.faults()) {
      if (fault.code() == code)
        return true;
    }
    return false;
  };

  uav1.state();
  uav2.state();
  uav3.state();
  double t1 = 40.0, t2 = 40.0, t3 = 40.0;
  for (int i = 0; i < 6; ++i) {
    t1 += 0.02; t2 += 0.02; t3 += 0.02;
    uav1.mocapPose(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t1));
    uav2.mocapPose(2.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t2));
    uav3.mocapPose(3.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t3));
  }
  std::size_t e1 = 6, e2 = 6, e3 = 6;
  wait_counts(e1, e2, e3);

  // Silence uav1 for 1080 ms (> 1.0 s) while keeping uav2 and uav3 alive every 90 ms.
  for (int k = 0; k < 12; ++k) {
    std::this_thread::sleep_for(std::chrono::milliseconds(90));
    t2 += 0.090; t3 += 0.090;
    uav2.mocapPose(2.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t2));
    uav3.mocapPose(3.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t3));
    ++e2; ++e3;
  }
  wait_counts(e1, e2, e3);

  // Verify uav1 timed out while uav2/uav3 remained healthy and pass through valid
  // jump/invalid cases independently.
  {
    const auto h1 = fetch_health(uav1);
    EXPECT_TRUE(h1.online());
    EXPECT_EQ(
        xgc::semantic::common::v1::PositioningHealth::POSITIONING_STATE_TIMED_OUT,
        h1.positioning().state());
    EXPECT_TRUE(has_fault(h1, "mocap.position.timeout"));
  }
  t1 += 0.30;
  uav1.mocapPose(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t1));
  ++e1; // Immediate pass-through resume on uav1.

  t2 += 0.02;
  uav2.mocapPose(2.0 + 4.443, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t2));
  ++e2; // Immediate event-driven pass-through on uav2 without hold.
  t3 += 0.02;
  uav3.mocapPose(3.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, ros::Time(t3));
  ++e3;
  wait_counts(e1, e2, e3);

  const auto h1_resumed = fetch_health(uav1);
  const auto h2_ok = fetch_health(uav2);
  const auto h3_ok = fetch_health(uav3);
  EXPECT_TRUE(h1_resumed.online());
  EXPECT_TRUE(h2_ok.online());
  EXPECT_TRUE(h3_ok.online());
  EXPECT_FALSE(has_fault(h1_resumed, "mocap.position.timeout"));
  EXPECT_FALSE(has_fault(h2_ok, "mocap.position.timeout"));
  EXPECT_FALSE(has_fault(h3_ok, "mocap.position.timeout"));

  uav1.stop();
  uav2.stop();
  uav3.stop();
}

TEST(StatusDemand, StopJoinsAnOpeningSnapshotEmitter) {
  StatusDemandHarness source;
  source.pose(7);
  source.block();
  auto opening = std::async(std::launch::async, [&] { source.demand({"state.pose"}); });
  const bool entered = source.waitEntered();
  if (!entered) {
    source.release();
    opening.wait();
    FAIL() << "the opening snapshot did not reach its emitter";
  }
  auto stopping = std::async(std::launch::async, [&] { source.stop(); });
  EXPECT_EQ(std::future_status::timeout, stopping.wait_for(std::chrono::milliseconds(30)));
  source.release();
  opening.get();
  EXPECT_EQ(std::future_status::ready, stopping.wait_for(std::chrono::seconds(2)));
  stopping.get();
  const auto before = source.messages().size();
  source.pose(8);
  EXPECT_EQ(before, source.messages().size());
}

namespace {
class RostestRosBinding final : public xgc2_ros1_robot_adapter::RosBinding {
public:
  void Init(const xgc2_ros1_robot_adapter::ServerOptions &, const std::string &) override {
    running_.store(true);
  }
  void Connect() override {
    node_.reset(new ros::NodeHandle());
    node_->setCallbackQueue(&queues_[0]);
  }
  bool Running() const override { return running_.load() && ros::ok(); }
  bool ProbeMaster(xgc2_ros1_robot_adapter::MasterIdentity *identity) override {
    identity->uri = ros::master::getURI();
    identity->pid = 1;
    identity->run_id.clear();
    return true;
  }
  std::string MasterRunId() const override { return ""; }
  void Shutdown() override {
    running_.store(false);
    node_.reset();
  }
  std::size_t Lanes() const override { return queues_.size(); }
  void PumpLane(std::size_t lane, std::chrono::milliseconds wait) override {
    queues_.at(lane).callOne(ros::WallDuration(wait.count() / 1000.0));
  }
  void DisableLanes() override {
    for (auto &q : queues_) q.disable();
  }
  std::unique_ptr<xgc2_ros1_robot_adapter::RosNode> CreateNode(std::size_t lane) override {
    ros::NodeHandle handle(*node_);
    handle.setCallbackQueue(&queues_.at(lane));
    return std::unique_ptr<xgc2_ros1_robot_adapter::RosNode>(
        new xgc2_ros1_robot_adapter::Ros1Node(std::move(handle)));
  }
  std::unique_ptr<xgc2_ros1_robot_adapter::CommandIo> CreateCommandIo() override {
    return std::unique_ptr<xgc2_ros1_robot_adapter::CommandIo>(
        new xgc2_ros1_robot_adapter::AsyncRosServices());
  }
  std::unique_ptr<xgc2_ros1_robot_adapter::MasterBudget>
  BoundMasterCalls(std::optional<std::chrono::milliseconds> budget) override {
    return std::unique_ptr<xgc2_ros1_robot_adapter::MasterBudget>(
        new xgc2_ros1_robot_adapter::RosMasterDeadline(budget));
  }
  bool FlushPublications(std::chrono::milliseconds) override {
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    return true;
  }

private:
  std::array<ros::CallbackQueue, 2> queues_;
  std::unique_ptr<ros::NodeHandle> node_;
  std::atomic<bool> running_{true};
};

void setOwnerInputPipe() {
  int fds[2];
  ASSERT_EQ(0, ::pipe(fds));
  const std::string token(32, 'p');
  ASSERT_EQ(static_cast<ssize_t>(token.size()), ::write(fds[1], token.data(), token.size()));
  ::close(fds[1]);
  ASSERT_EQ(0, ::setenv("XGC_PROCESS_OWNER_FD", std::to_string(fds[0]).c_str(), 1));
}

xgc::robot::v1::MemberIdentity makeMemberId(const std::string &robot_id, std::uint64_t epoch) {
  xgc::robot::v1::MemberIdentity id;
  id.set_target_id("local");
  id.set_run_id("run-mocap-reapply");
  id.set_robot_id(robot_id);
  id.set_connection_epoch(epoch);
  return id;
}

xgc::robot::v1::MemberRegistration makePhysicalRegistration(const std::string &robot_id,
                                                            std::uint64_t epoch,
                                                            const nlohmann::json &extrinsic) {
  xgc::robot::v1::MemberRegistration reg;
  *reg.mutable_identity() = makeMemberId(robot_id, epoch);
  auto *cfg = reg.mutable_configuration();
  cfg->set_robot_id(robot_id);
  cfg->set_profile_id("px4-multirotor.physical.vrpn");
  const char *digest = InstalledContract().profileDigest("px4-multirotor.physical.vrpn");
  if (digest != nullptr) cfg->set_profile_digest(digest);
  auto &params = *cfg->mutable_parameters();
  params["namespace"] = "/uav_reapply";
  params["mocap_rigid_body"] = "cf_reapply";
  params["mocap_source_root"] = "/vrpn_reapply";
  params["localization_offset_x"] = "0";
  params["localization_offset_y"] = "0";
  params["localization_offset_z"] = "0";
  params["positioning_frame_number"] = "5";
  params["positioning_comparison_threshold_m"] = "0.5";
  params["mocap_marker_from_body"] = extrinsic.dump();
  std::size_t channel_count = 0;
  const auto *channels = InstalledContract().profileChannels("px4-multirotor.physical.vrpn", &channel_count);
  for (std::size_t i = 0; i < channel_count; ++i) {
    auto *ch = cfg->add_channels();
    ch->set_channel_id(channels[i].channel_id);
    ch->set_enabled(true);
  }
  return reg;
}
} // namespace

TEST(StatusDemand, RemoveAndReapplyActivatesUpdatedMocapExtrinsicSynchronouslyPreservingStampAndRejectingStaleEpoch) {
  char dir_template[] = "/tmp/xgc-px4-reapply-XXXXXX";
  char *temp_dir = ::mkdtemp(dir_template);
  ASSERT_NE(nullptr, temp_dir);
  ASSERT_EQ(0, ::chmod(temp_dir, 0700));
  const std::string sock_path = std::string(temp_dir) + "/server.sock";
  struct DirCleanup {
    std::string dir, sock;
    ~DirCleanup() {
      ::unlink(sock.c_str());
      ::rmdir(dir.c_str());
    }
  } dir_cleanup{temp_dir, sock_path};

  setOwnerInputPipe();
  RostestRosBinding binding;
  xgc2_ros1_robot_adapter::ServerOptions options;
  options.socket_path = sock_path;
  options.run_id = "run-mocap-reapply";
  options.node_name = "xgc_px4_reapply_test";
  options.provider = "xgc2-px4-multirotor-ros1-adapter";
  options.target_id = "local";
  options.ros_master_uri = ros::master::getURI();
  options.ros_ip = "127.0.0.1";

  xgc2_ros1_robot_adapter::RobotServer server(
      std::move(options), binding, CreatePx4NativeRobot);
  std::atomic<bool> server_finished{false};
  int exit_code = -1;
  std::thread server_thread([&] {
    exit_code = server.Run();
    server_finished.store(true);
  });

  ASSERT_TRUE(waitFor([&] {
    return server_finished.load() || ::access(sock_path.c_str(), F_OK) == 0;
  }));
  ASSERT_FALSE(server_finished.load());

  auto channel = xgc2::xrpc::make_grpc_unix_channel(sock_path);
  auto stub = xgc::robot::v1::RobotAdapterServerService::NewStub(channel);

  std::string instance_id;
  {
    grpc::ClientContext ctx;
    xgc2::xrpc::GrpcClientCall call(
        ctx, "", xgc2::xrpc::GrpcClock::now() + std::chrono::seconds(10), {}, "", true);
    xgc::robot::v1::DescribeRequest req;
    req.set_wait_ready_ms(5000);
    xgc::robot::v1::DescribeResponse resp;
    const auto status = call.invoke([&] { return stub->Describe(&ctx, req, &resp); });
    ASSERT_TRUE(status.ok()) << status.error_message();
    ASSERT_TRUE(resp.ready());
    instance_id = call.response_instance_id();
    ASSERT_FALSE(instance_id.empty());
  }

  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::NodeHandle nh;
  auto raw_pub = nh.advertise<geometry_msgs::PoseStamped>("/vrpn_reapply/cf_reapply/pose", 10, false);
  std::mutex vision_mutex;
  std::vector<geometry_msgs::PoseStamped> vision_msgs;
  auto vision_sub = nh.subscribe<geometry_msgs::PoseStamped>(
      "/uav_reapply/mavros/vision_pose/pose", 10,
      [&](const geometry_msgs::PoseStamped::ConstPtr &msg) {
        std::lock_guard<std::mutex> lock(vision_mutex);
        vision_msgs.push_back(*msg);
      });

  const auto callApply = [&](const xgc::robot::v1::ApplyMembersRequest &req) {
    grpc::ClientContext ctx;
    xgc2::xrpc::GrpcClientCall call(
        ctx, instance_id, xgc2::xrpc::GrpcClock::now() + std::chrono::seconds(10));
    xgc::robot::v1::ApplyMembersResponse resp;
    const auto status = call.invoke([&] { return stub->ApplyMembers(&ctx, req, &resp); });
    EXPECT_TRUE(status.ok()) << status.error_message();
    return resp;
  };
  const auto callRemove = [&](const xgc::robot::v1::RemoveMembersRequest &req) {
    grpc::ClientContext ctx;
    xgc2::xrpc::GrpcClientCall call(
        ctx, instance_id, xgc2::xrpc::GrpcClock::now() + std::chrono::seconds(10));
    xgc::robot::v1::RemoveMembersResponse resp;
    const auto status = call.invoke([&] { return stub->RemoveMembers(&ctx, req, &resp); });
    EXPECT_TRUE(status.ok()) << status.error_message();
    return resp;
  };

  const nlohmann::json t_kb1 = {
      {"translation", {0.10, -0.20, 0.30}},
      {"rotation", {0.0, 0.0, 0.0, 1.0}},
  };
  const nlohmann::json t_kb2 = {
      {"translation", {-0.25, 0.15, -0.05}},
      {"rotation", {0.0, 0.0, 0.7071067811865476, 0.7071067811865476}},
  };

  // Epoch 1 activation completes synchronously before ApplyMembers ACK.
  {
    xgc::robot::v1::ApplyMembersRequest req;
    *req.add_members() = makePhysicalRegistration("uav_reapply", 1, t_kb1);
    const auto resp = callApply(req);
    ASSERT_EQ(1, resp.members_size());
    EXPECT_TRUE(resp.members(0).error().code().empty()) << resp.members(0).error().message();
  }
  ASSERT_TRUE(waitFor([&] {
    return raw_pub.getNumSubscribers() > 0 && vision_sub.getNumPublishers() > 0;
  }));

  auto publishAndExpectStamp = [&](const ros::Time &stamp, double expected_x, double expected_y,
                                   double expected_z, double expected_qz, double expected_qw) {
    std::size_t baseline = 0;
    {
      std::lock_guard<std::mutex> lock(vision_mutex);
      baseline = vision_msgs.size();
    }
    geometry_msgs::PoseStamped raw;
    raw.header.frame_id = "world";
    raw.pose.position.x = 1.0;
    raw.pose.position.y = 2.0;
    raw.pose.position.z = 3.0;
    raw.pose.orientation.w = 1.0;

    // Wait for TCPROS publisher->subscriber transport link if needed using warmups, then assert exact stamp.
    ros::Time warmup_stamp = stamp - ros::Duration(1, 0);
    ASSERT_TRUE(waitFor([&] {
      warmup_stamp += ros::Duration(0, 20000000);
      raw.header.stamp = warmup_stamp;
      raw_pub.publish(raw);
      std::lock_guard<std::mutex> lock(vision_mutex);
      return vision_msgs.size() > baseline;
    }));
    {
      std::lock_guard<std::mutex> lock(vision_mutex);
      baseline = vision_msgs.size();
    }
    raw.header.stamp = stamp;
    raw_pub.publish(raw);
    ASSERT_TRUE(waitFor([&] {
      std::lock_guard<std::mutex> lock(vision_mutex);
      return vision_msgs.size() > baseline;
    }));
    std::lock_guard<std::mutex> lock(vision_mutex);
    const auto &got = vision_msgs.back();
    EXPECT_EQ(stamp, got.header.stamp);
    EXPECT_NEAR(expected_x, got.pose.position.x, 1e-6);
    EXPECT_NEAR(expected_y, got.pose.position.y, 1e-6);
    EXPECT_NEAR(expected_z, got.pose.position.z, 1e-6);
    EXPECT_NEAR(0.0, got.pose.orientation.x, 1e-6);
    EXPECT_NEAR(0.0, got.pose.orientation.y, 1e-6);
    EXPECT_NEAR(expected_qz, got.pose.orientation.z, 1e-6);
    EXPECT_NEAR(expected_qw, got.pose.orientation.w, 1e-6);
  };

  publishAndExpectStamp(ros::Time(1700000100, 123456789), 1.10, 1.80, 3.30, 0.0, 1.0);

  // Reject duplicate epoch with different config, stale/higher epoch while active, and wrong remove epoch.
  {
    xgc::robot::v1::ApplyMembersRequest same_epoch_diff_cfg;
    *same_epoch_diff_cfg.add_members() = makePhysicalRegistration("uav_reapply", 1, t_kb2);
    const auto resp = callApply(same_epoch_diff_cfg);
    ASSERT_EQ(1, resp.members_size());
    EXPECT_EQ("member-configuration-conflict", resp.members(0).error().code());
  }
  {
    xgc::robot::v1::ApplyMembersRequest wrong_epoch;
    *wrong_epoch.add_members() = makePhysicalRegistration("uav_reapply", 2, t_kb2);
    const auto resp = callApply(wrong_epoch);
    ASSERT_EQ(1, resp.members_size());
    EXPECT_EQ("member-epoch-conflict", resp.members(0).error().code());
  }
  {
    xgc::robot::v1::RemoveMembersRequest wrong_remove;
    *wrong_remove.add_members() = makeMemberId("uav_reapply", 9);
    const auto resp = callRemove(wrong_remove);
    ASSERT_EQ(1, resp.members_size());
    EXPECT_EQ("member-epoch-conflict", resp.members(0).error().code());
  }

  // RemoveMembers(1) -> ApplyMembers(2, T_KB2) activates T_KB2 synchronously before ACK.
  {
    xgc::robot::v1::RemoveMembersRequest removal;
    *removal.add_members() = makeMemberId("uav_reapply", 1);
    const auto resp = callRemove(removal);
    ASSERT_EQ(1, resp.members_size());
    EXPECT_TRUE(resp.members(0).error().code().empty()) << resp.members(0).error().message();
  }
  {
    xgc::robot::v1::ApplyMembersRequest reapply;
    *reapply.add_members() = makePhysicalRegistration("uav_reapply", 2, t_kb2);
    const auto resp = callApply(reapply);
    ASSERT_EQ(1, resp.members_size());
    EXPECT_TRUE(resp.members(0).error().code().empty()) << resp.members(0).error().message();
  }
  ASSERT_TRUE(waitFor([&] {
    return raw_pub.getNumSubscribers() > 0 && vision_sub.getNumPublishers() > 0;
  }));

  publishAndExpectStamp(ros::Time(1700000200, 987654321),
                        0.75, 2.15, 2.95, 0.7071067811865476, 0.7071067811865476);

  {
    grpc::ClientContext ctx;
    xgc2::xrpc::GrpcClientCall call(
        ctx, instance_id, xgc2::xrpc::GrpcClock::now() + std::chrono::seconds(10));
    xgc::robot::v1::ShutdownResponse resp;
    const auto status = call.invoke([&] {
      return stub->Shutdown(&ctx, xgc::robot::v1::ShutdownRequest(), &resp);
    });
    EXPECT_TRUE(status.ok()) << status.error_message();
  }
  server_thread.join();
  EXPECT_EQ(xgc2_ros1_robot_adapter::kExitOk, exit_code);
  spinner.stop();
}
TEST(StatusDemand, StateHealthStaysFreshWithoutExtendedState) {
  StatusDemandHarness source;
  source.demand({"state.health", "state.flight", "diagnostic.stream-health"});
  source.stateOnly();
  source.clearMessages();
  source.clearOutputThrottle();
  source.periodic();
  const auto frames = source.messages();
  bool saw_health = false;
  bool saw_flight = false;
  bool saw_missing_fault = false;
  for (const auto &frame : frames) {
    if (frame.channel_id() == "diagnostic.stream-health") {
      xgc::semantic::common::v1::StreamHealthReport report;
      ASSERT_TRUE(report.ParseFromString(frame.message().payload().value()));
      for (const auto &channel : report.channels()) {
        if (channel.channel_id() == "state.health") {
          saw_health = true;
          EXPECT_FALSE(channel.stale());
        } else if (channel.channel_id() == "state.flight") {
          saw_flight = true;
          EXPECT_FALSE(channel.stale());
        }
      }
    } else if (frame.channel_id() == "state.health") {
      xgc::semantic::common::v1::VehicleHealth health;
      ASSERT_TRUE(health.ParseFromString(frame.message().payload().value()));
      EXPECT_TRUE(health.online());
      for (const auto &fault : health.faults()) {
        if (fault.code() == "mavros.extended-state.missing")
          saw_missing_fault = true;
      }
    }
  }
  EXPECT_TRUE(saw_health);
  EXPECT_TRUE(saw_flight);
  EXPECT_TRUE(saw_missing_fault);
}
TEST(StatusDemand, StaleCachedSnapshotsAreNotEmittedOnNewDemand) {
  StatusDemandHarness source;
  source.seedAll();
  source.pose(2);
  source.demand({"state.pose"});
  ASSERT_EQ(1u, source.messages().size());
  source.demand({});
  source.clearMessages();
  source.clearOutputThrottle();

  const std::vector<std::string> cached_channels = {
      "state.pose", "state.mocap.pose", "state.vision.pose", "state.velocity",
      "state.mocap.velocity", "state.mocap.acceleration", "state.mocap.speed",
      "state.localization.error", "state.imu", "state.power", "state.flight",
      "state.controller", "setpoint.local", "setpoint.attitude",
      "diagnostic.fcu-link"};
  for (const auto &channel : cached_channels) {
    SCOPED_TRACE(channel);
    ASSERT_NE(SteadyTimePoint{}, source.expireSource(channel));
    source.demand({channel});
    EXPECT_TRUE(source.messages().empty());
    source.demand({});
  }

  for (const std::string diagnostic : {"state.health", "diagnostic.offboard-input",
                                       "diagnostic.stream-health"}) {
    SCOPED_TRACE(diagnostic);
    source.clearMessages();
    source.demand({diagnostic});
    ASSERT_EQ(1u, source.messages().size());
    EXPECT_EQ(diagnostic, source.messages().front().channel_id());
    source.demand({});
  }

  source.clearMessages();
  source.demand({"state.pose"});
  EXPECT_TRUE(source.messages().empty());
  source.pose(9);
  ASSERT_EQ(1u, source.messages().size());
  xgc::semantic::common::v1::PoseEstimate live_pose;
  ASSERT_TRUE(live_pose.ParseFromString(
      source.messages().front().message().payload().value()));
  EXPECT_DOUBLE_EQ(9.0, live_pose.position().x());

  source.demand({});
  source.clearMessages();
  source.demand({"state.pose"});
  ASSERT_EQ(1u, source.messages().size());
  xgc::semantic::common::v1::PoseEstimate fresh_snapshot;
  ASSERT_TRUE(fresh_snapshot.ParseFromString(
      source.messages().front().message().payload().value()));
  EXPECT_DOUBLE_EQ(9.0, fresh_snapshot.position().x());
  source.demand({});
}

namespace {

SteadyTimePoint steadyMs(std::int64_t ms) {
  return SteadyTimePoint(std::chrono::milliseconds(ms));
}

bool findHealthFault(const xgc::semantic::common::v1::VehicleHealth &health,
                     const std::string &code, std::uint32_t *severity,
                     std::string *summary) {
  for (const auto &fault : health.faults()) {
    if (fault.code() == code) {
      if (severity != nullptr) *severity = fault.severity();
      if (summary != nullptr) *summary = fault.summary();
      return true;
    }
  }
  return false;
}

struct PoseTopicCapture {
  std::mutex mu;
  std::vector<geometry_msgs::PoseStamped> canonical;
  std::vector<geometry_msgs::PoseStamped> vision;
  ros::Subscriber canonical_sub;
  ros::Subscriber vision_sub;

  PoseTopicCapture(ros::NodeHandle &nh, const std::string &canonical_topic,
                   const std::string &vision_topic,
                   const StatusDemandHarness &harness) {
    canonical_sub = nh.subscribe<geometry_msgs::PoseStamped>(
        canonical_topic, 128,
        [this](const geometry_msgs::PoseStamped::ConstPtr &msg) {
          std::lock_guard<std::mutex> lock(mu);
          canonical.push_back(*msg);
        });
    vision_sub = nh.subscribe<geometry_msgs::PoseStamped>(
        vision_topic, 128,
        [this](const geometry_msgs::PoseStamped::ConstPtr &msg) {
          std::lock_guard<std::mutex> lock(mu);
          vision.push_back(*msg);
        });
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline &&
           (harness.canonicalSubscriberCount() < 1u ||
            harness.visionSubscriberCount() < 1u)) {
      ros::spinOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  bool waitForAtLeast(std::size_t canonical_count, std::size_t vision_count,
                      int timeout_ms = 1000) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
      ros::spinOnce();
      {
        std::lock_guard<std::mutex> lock(mu);
        if (canonical.size() >= canonical_count &&
            vision.size() >= vision_count) {
          return true;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ros::spinOnce();
    std::lock_guard<std::mutex> lock(mu);
    return canonical.size() >= canonical_count && vision.size() >= vision_count;
  }

  void settle(int duration_ms = 40) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(duration_ms);
    while (std::chrono::steady_clock::now() < deadline) {
      ros::spinOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  std::pair<std::size_t, std::size_t> counts() {
    std::lock_guard<std::mutex> lock(mu);
    return {canonical.size(), vision.size()};
  }

  void clear() {
    std::lock_guard<std::mutex> lock(mu);
    canonical.clear();
    vision.clear();
  }
};

geometry_msgs::Quaternion yawQuaternionDeg(double deg) {
  constexpr double kPi = 3.14159265358979323846;
  const double half = (deg * kPi / 180.0) * 0.5;
  geometry_msgs::Quaternion q;
  q.z = std::sin(half);
  q.w = std::cos(half);
  return q;
}

} // namespace

TEST(AirborneFreezeSuppression, DisarmedPhysicalPassesRepeatedFrames) {
  const std::string prefix = "/airborne_freeze_disarmed";
  StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                              {}, {}, 0.0, "af_disarmed", prefix, true);
  ros::NodeHandle nh;
  PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                           harness);
  ASSERT_GE(harness.canonicalSubscriberCount(), 1u);
  ASSERT_GE(harness.visionSubscriberCount(), 1u);

  harness.stateAt(true, false, steadyMs(1000));
  for (int i = 0; i < 20; ++i) {
    const std::int64_t t_ms = 1000 + i * 40;
    harness.mocapPoseAt(1.0, 2.0, 0.2, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                        t_ms / 1000.0);
  }
  EXPECT_TRUE(capture.waitForAtLeast(20u, 20u));
  EXPECT_FALSE(findHealthFault(harness.healthAt(steadyMs(1760)),
                               "mocap.vision.injection_suppressed", nullptr,
                               nullptr));
}

TEST(AirborneFreezeSuppression, PreArmAndArmGraceDoNotTripPrematurely) {
  const std::string prefix = "/airborne_freeze_grace";
  StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                              {}, {}, 0.0, "af_grace", prefix, true);
  ros::NodeHandle nh;
  PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                           harness);
  ASSERT_GE(harness.canonicalSubscriberCount(), 1u);

  // Pre-arm identical frames must not accumulate toward airborne freeze.
  harness.stateAt(true, false, steadyMs(0));
  for (int i = 0; i < 15; ++i) {
    const std::int64_t t_ms = i * 40;
    harness.mocapPoseAt(1.0, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                        t_ms / 1000.0);
  }
  // Arm at t = 1.000 s; repeats inside the 1.0 s grace window must pass.
  harness.stateAt(true, true, steadyMs(1000));
  for (int i = 0; i < 15; ++i) {
    const std::int64_t t_ms = 1040 + i * 60; // up to 1.880 s (< 2.000 s)
    harness.mocapPoseAt(1.0, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                        t_ms / 1000.0);
  }
  // Immediately at t = 2.000 s (elapsed == 1.0 s): 9 frames spanning 0.32 s
  // (< 10 frames) must still pass.
  for (int i = 0; i < 9; ++i) {
    const std::int64_t t_ms = 2000 + i * 40; // 2.000 s .. 2.320 s
    harness.mocapPoseAt(1.0, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                        t_ms / 1000.0);
  }
  // Distinct pose resets accumulator; 10 frames spanning 0.27 s (< 0.30 s) must pass.
  for (int i = 0; i < 10; ++i) {
    const std::int64_t t_ms = 2400 + i * 30; // 2.400 s .. 2.670 s
    harness.mocapPoseAt(1.2, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                        t_ms / 1000.0);
  }
  // Invalid frame while in kPassThrough resets the accumulator so the next
  // single repeated frame at +0.40 s does not trip.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  harness.mocapPoseAt(nan, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0, steadyMs(2700), 2.70);
  harness.mocapPoseAt(1.2, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0, steadyMs(2800), 2.80);

  // 15 + 15 + 9 + 10 + 1 = 50 canonical poses (+ 1 invalid NaN on vision_pose).
  EXPECT_TRUE(capture.waitForAtLeast(50u, 51u));
  EXPECT_FALSE(findHealthFault(harness.healthAt(steadyMs(2800)),
                               "mocap.vision.injection_suppressed", nullptr,
                               nullptr));
}

TEST(AirborneFreezeSuppression, SuppressesAirborneFreezeAndPreservesRawTelemetry) {
  const std::string prefix = "/airborne_freeze_active";
  StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                              {}, {}, 0.0, "af_active", prefix, true);
  harness.demand({"state.mocap.pose", "state.vision.pose"});
  ros::NodeHandle nh;
  PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                           harness);
  ASSERT_GE(harness.canonicalSubscriberCount(), 1u);

  const auto base_tp =
      std::chrono::steady_clock::now() - std::chrono::milliseconds(2640);
  const double base_s =
      xgc2_ros1_robot_adapter::monotonicPositioningNowSeconds() - 2.64;
  auto at_tp = [&](std::int64_t ms) {
    return base_tp + std::chrono::milliseconds(ms);
  };
  auto at_s = [&](std::int64_t ms) { return base_s + ms / 1000.0; };

  const auto q = yawQuaternionDeg(15.0);
  harness.stateAt(true, true, at_tp(1000));
  // 9 frames post-grace spanning 0.32 s pass through (frame 9 at t = 2.32 s).
  for (int i = 0; i < 9; ++i) {
    const std::int64_t t_ms = 2000 + i * 40;
    const double sign = (i % 2 == 0) ? 1.0 : -1.0; // -q equals same orientation
    harness.mocapPoseAt(1.5, -0.5, 1.2, 0.0, 0.0, sign * q.z, sign * q.w,
                        at_tp(t_ms), at_s(t_ms));
  }
  ASSERT_TRUE(capture.waitForAtLeast(9u, 9u));
  const SteadyTimePoint last_vision_seen = harness.visionSourceLastSeen();
  ASSERT_EQ(at_tp(2320), last_vision_seen);
  ASSERT_TRUE(harness.hasVisionPose());
  ASSERT_DOUBLE_EQ(1.5, harness.latestVisionPoseX());

  capture.clear();
  harness.clearMessages();
  // Frame 10 at t = 2.36 s (count == 10, duration == 0.36 s >= 0.30 s) trips suppression.
  for (int i = 9; i < 15; ++i) {
    const std::int64_t t_ms = 2000 + i * 40; // 2.36 s .. 2.56 s
    const double sign = (i % 2 == 0) ? 1.0 : -1.0;
    harness.mocapPoseAt(1.5, -0.5, 1.2, 0.0, 0.0, sign * q.z, sign * q.w,
                        at_tp(t_ms), at_s(t_ms));
  }
  // Invalid frame while suppressed keeps silent blackout (no NaN published)
  // and does not report publishing Canonical Invalid vision pose in summary.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  harness.mocapPoseAt(nan, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, at_tp(2600), at_s(2600));
  harness.stateAt(true, true, at_tp(2600));
  EXPECT_EQ(std::string::npos,
            harness.healthAt(at_tp(2600)).summary().find("Canonical Invalid"));
  EXPECT_NE(std::string::npos,
            harness.healthAt(at_tp(2600)).summary().find("suppressing"));
  // Restore identical finite frame at 2.64 s so positioning reports FROZEN.
  harness.mocapPoseAt(1.5, -0.5, 1.2, 0.0, 0.0, q.z, q.w, at_tp(2640), at_s(2640));
  capture.settle();
  EXPECT_EQ(std::make_pair(std::size_t{0u}, std::size_t{0u}), capture.counts());
  EXPECT_EQ(last_vision_seen, harness.visionSourceLastSeen());
  EXPECT_TRUE(harness.hasVisionPose());
  EXPECT_DOUBLE_EQ(1.5, harness.latestVisionPoseX());
  EXPECT_EQ(xgc2_ros1_robot_adapter::VisionOutputState::kUnobserved,
            harness.visionOutputState());

  // Raw state.mocap.pose telemetry continued emitting while state.vision.pose did not.
  std::size_t mocap_emits = 0u;
  std::size_t vision_emits = 0u;
  for (const auto &msg : harness.messages()) {
    if (msg.channel_id() == "state.mocap.pose") ++mocap_emits;
    if (msg.channel_id() == "state.vision.pose") ++vision_emits;
  }
  EXPECT_GT(mocap_emits, 0u);
  EXPECT_EQ(0u, vision_emits);

  // Fresh demand for state.vision.pose while suppressed must not replay snapshot.
  harness.demand({"state.mocap.pose"});
  harness.clearMessages();
  harness.demand({"state.mocap.pose", "state.vision.pose"});
  for (const auto &msg : harness.messages()) {
    EXPECT_NE("state.vision.pose", msg.channel_id());
  }

  harness.stateAt(true, true, at_tp(2640));
  const auto health = harness.healthAt(at_tp(2640));
  EXPECT_EQ(xgc::semantic::common::v1::PositioningHealth::POSITIONING_STATE_FROZEN,
            health.positioning().state());
  std::uint32_t severity = 0u;
  std::string summary;
  ASSERT_TRUE(findHealthFault(health, "mocap.vision.injection_suppressed",
                              &severity, &summary));
  EXPECT_EQ(2u, severity);
  EXPECT_NE(std::string::npos, summary.find("freeze"));
  EXPECT_EQ(std::string::npos, summary.find("latched"));
}

TEST(AirborneFreezeSuppression, SmoothRecoveryWithinBoundsResumesAndClearsFault) {
  const std::string prefix = "/airborne_freeze_recover";
  StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                              {}, {}, 0.0, "af_recover", prefix, true);
  ros::NodeHandle nh;
  PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                           harness);
  ASSERT_GE(harness.canonicalSubscriberCount(), 1u);

  harness.stateAt(true, true, steadyMs(1000));
  for (int i = 0; i < 10; ++i) {
    const std::int64_t t_ms = 2000 + i * 40;
    harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                        t_ms / 1000.0);
  }
  ASSERT_TRUE(capture.waitForAtLeast(9u, 9u));
  capture.settle();
  ASSERT_EQ(std::make_pair(std::size_t{9u}, std::size_t{9u}), capture.counts());
  ASSERT_TRUE(findHealthFault(harness.healthAt(steadyMs(2360)),
                              "mocap.vision.injection_suppressed", nullptr,
                              nullptr));

  capture.clear();
  // First 4 consecutive advancing bounded frames must stay suppressed.
  for (std::size_t k = 1u; k < kAirborneFreezeRecoveryFrames; ++k) {
    const std::int64_t t_ms = 2360 + static_cast<std::int64_t>(k) * 40;
    const auto q_ok = yawQuaternionDeg(4.0 * static_cast<double>(k));
    harness.mocapPoseAt(1.0 + 0.08 * static_cast<double>(k), 0.0, 1.0, 0.0, 0.0,
                        q_ok.z, q_ok.w, steadyMs(t_ms), t_ms / 1000.0);
    EXPECT_EQ(k, harness.airborneRecoveryCount());
  }
  capture.settle();
  EXPECT_EQ(std::make_pair(std::size_t{0u}, std::size_t{0u}), capture.counts());
  EXPECT_EQ(xgc2_ros1_robot_adapter::VisionOutputState::kUnobserved,
            harness.visionOutputState());
  EXPECT_TRUE(findHealthFault(harness.healthAt(steadyMs(2520)),
                              "mocap.vision.injection_suppressed", nullptr,
                              nullptr));

  // 5th consecutive bounded advancing frame (1.40 m <= 0.50 m, 20 deg <= 30 deg)
  // resumes publishing cleanly and clears the fault.
  const auto q_final = yawQuaternionDeg(20.0);
  harness.mocapPoseAt(1.40, 0.0, 1.0, 0.0, 0.0, q_final.z, q_final.w,
                      steadyMs(2560), 2.56);
  EXPECT_TRUE(capture.waitForAtLeast(1u, 1u));
  EXPECT_EQ(xgc2_ros1_robot_adapter::VisionOutputState::kPublishingValid,
            harness.visionOutputState());
  EXPECT_FALSE(findHealthFault(harness.healthAt(steadyMs(2560)),
                               "mocap.vision.injection_suppressed", nullptr,
                               nullptr));
}

TEST(AirborneFreezeSuppression, NudgeFollowedByJumpStaysSuppressedAndLatches) {
  struct Case {
    const char *name;
    double first_x;
    double first_yaw_deg;
    double second_x;
    double second_yaw_deg;
    bool second_nan;
  };
  const Case cases[] = {
      // 1 mm nudge (passes anchor bound) then 1.4 m jump.
      {"nudge_then_jump", 1.001, 0.0, 2.401, 0.0, false},
      // Both within 0.50 m of anchor (1.0), but inter-frame step 0.35 m > 0.25 m.
      {"step_pos_jump", 1.40, 0.0, 1.05, 0.0, false},
      // Both within 30 deg of anchor (0 deg), but inter-frame step 18 deg > 15 deg.
      {"step_att_jump", 1.05, 20.0, 1.08, 2.0, false},
      // Valid first recovery frame followed by non-finite sample.
      {"mid_recovery_nan", 1.05, 0.0, 0.0, 0.0, true},
  };
  for (const auto &tc : cases) {
    SCOPED_TRACE(tc.name);
    const std::string id = std::string("af_p03_") + tc.name;
    const std::string prefix = "/" + id;
    StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                                {}, {}, 0.0, id, prefix, true);
    ros::NodeHandle nh;
    PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                             harness);
    ASSERT_GE(harness.canonicalSubscriberCount(), 1u);

    harness.stateAt(true, true, steadyMs(1000));
    for (int i = 0; i < 10; ++i) {
      const std::int64_t t_ms = 2000 + i * 40;
      harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                          t_ms / 1000.0);
    }
    ASSERT_TRUE(capture.waitForAtLeast(9u, 9u));
    capture.settle();
    capture.clear();

    const auto q1 = yawQuaternionDeg(tc.first_yaw_deg);
    harness.mocapPoseAt(tc.first_x, 0.0, 1.0, 0.0, 0.0, q1.z, q1.w,
                        steadyMs(2400), 2.40);
    EXPECT_EQ(1u, harness.airborneRecoveryCount());

    if (tc.second_nan) {
      const double nan = std::numeric_limits<double>::quiet_NaN();
      harness.mocapPoseAt(nan, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(2440),
                          2.44);
    } else {
      const auto q2 = yawQuaternionDeg(tc.second_yaw_deg);
      harness.mocapPoseAt(tc.second_x, 0.0, 1.0, 0.0, 0.0, q2.z, q2.w,
                          steadyMs(2440), 2.44);
    }
    // Subsequent 6 clean advancing frames near anchor must stay latched off.
    for (int i = 1; i <= 6; ++i) {
      const std::int64_t t_ms = 2440 + i * 40;
      harness.mocapPoseAt(1.0 + 0.02 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
                          steadyMs(t_ms), t_ms / 1000.0);
    }
    capture.settle();
    EXPECT_EQ(std::make_pair(std::size_t{0u}, std::size_t{0u}), capture.counts());
    std::uint32_t severity = 0u;
    std::string summary;
    ASSERT_TRUE(findHealthFault(harness.healthAt(steadyMs(2680)),
                                "mocap.vision.injection_suppressed", &severity,
                                &summary));
    EXPECT_EQ(2u, severity);
    EXPECT_NE(std::string::npos, summary.find("latched"));

    harness.stateAt(true, false, steadyMs(2720));
  }
}

TEST(AirborneFreezeSuppression, MidRecoveryRepeatResetsStreakAndRequiresFiveCleanFrames) {
  const std::string prefix = "/airborne_freeze_mid_repeat";
  StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                              {}, {}, 0.0, "af_mid_repeat", prefix, true);
  ros::NodeHandle nh;
  PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                           harness);
  ASSERT_GE(harness.canonicalSubscriberCount(), 1u);

  harness.stateAt(true, true, steadyMs(1000));
  for (int i = 0; i < 10; ++i) {
    const std::int64_t t_ms = 2000 + i * 40;
    harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                        t_ms / 1000.0);
  }
  ASSERT_TRUE(capture.waitForAtLeast(9u, 9u));
  capture.settle();
  capture.clear();

  // 3 advancing frames advance streak to 3.
  for (int i = 1; i <= 3; ++i) {
    const std::int64_t t_ms = 2360 + i * 40;
    harness.mocapPoseAt(1.0 + 0.05 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
                        steadyMs(t_ms), t_ms / 1000.0);
  }
  EXPECT_EQ(3u, harness.airborneRecoveryCount());

  // Repeated frame (including quaternion sign flip) resets streak to 0 and
  // keeps it pinned at 0 across back-to-back repeats.
  harness.mocapPoseAt(1.15, 0.0, 1.0, 0.0, 0.0, 0.0, -1.0, steadyMs(2520), 2.52);
  EXPECT_EQ(0u, harness.airborneRecoveryCount());
  harness.mocapPoseAt(1.15, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(2560), 2.56);
  EXPECT_EQ(0u, harness.airborneRecoveryCount());

  // Next 4 clean advancing frames stay suppressed; original anchor (1.0) retained.
  for (int i = 1; i <= 4; ++i) {
    const std::int64_t t_ms = 2560 + i * 40;
    harness.mocapPoseAt(1.15 + 0.03 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
                        steadyMs(t_ms), t_ms / 1000.0);
    EXPECT_EQ(static_cast<std::size_t>(i), harness.airborneRecoveryCount());
  }
  capture.settle();
  EXPECT_EQ(std::make_pair(std::size_t{0u}, std::size_t{0u}), capture.counts());

  // 5th consecutive clean advancing frame resumes publishing.
  harness.mocapPoseAt(1.30, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(2760), 2.76);
  EXPECT_TRUE(capture.waitForAtLeast(1u, 1u));
  EXPECT_FALSE(findHealthFault(harness.healthAt(steadyMs(2760)),
                               "mocap.vision.injection_suppressed", nullptr,
                               nullptr));
}

TEST(AirborneFreezeSuppression, LatchPersistsAcrossRecreationAndRestartWhileArmed) {
  const std::string id = "af_persist_armed";
  const std::string prefix = "/" + id;
  const std::string latch_file =
      StatusDemandHarness::latchFilePathForTest(id, prefix);
  struct stat st {};

  // Instance 1: trip freeze and trigger recovery jump latch without disarming.
  {
    StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                                {}, {}, 0.0, id, prefix, true);
    ros::NodeHandle nh;
    PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                             harness);
    ASSERT_GE(harness.canonicalSubscriberCount(), 1u);
    harness.stateAt(true, true, steadyMs(1000));
    for (int i = 0; i < 10; ++i) {
      const std::int64_t t_ms = 2000 + i * 40;
      harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                          t_ms / 1000.0);
    }
    ASSERT_TRUE(capture.waitForAtLeast(9u, 9u));
    harness.mocapPoseAt(2.5, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(2400), 2.40);
    ASSERT_TRUE(findHealthFault(harness.healthAt(steadyMs(2400)),
                                "mocap.vision.injection_suppressed", nullptr,
                                nullptr));
  }
  ASSERT_EQ(0, ::stat(latch_file.c_str(), &st));

  // Instance 2 (in-memory latch): stays latched before and while connected && armed.
  {
    StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                                {}, {}, 0.0, id, prefix, true);
    ros::NodeHandle nh;
    PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                             harness);
    ASSERT_GE(harness.canonicalSubscriberCount(), 1u);
    harness.mocapPoseAt(2.55, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(3000), 3.00);
    harness.stateAt(true, true, steadyMs(3040));
    for (int i = 1; i <= 8; ++i) {
      const std::int64_t t_ms = 3040 + i * 40;
      harness.mocapPoseAt(2.55 + 0.03 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
                          steadyMs(t_ms), t_ms / 1000.0);
    }
    capture.settle();
    EXPECT_EQ(std::make_pair(std::size_t{0u}, std::size_t{0u}), capture.counts());
    std::string summary;
    ASSERT_TRUE(findHealthFault(harness.healthAt(steadyMs(3360)),
                                "mocap.vision.injection_suppressed", nullptr,
                                &summary));
    EXPECT_NE(std::string::npos, summary.find("latched"));
  }

  // Disabled instance must neither read nor erase the existing latch file.
  {
    StatusDemandHarness disabled(true, prefix + "/canonical", prefix + "/vision",
                                 {}, {}, 0.0, id, prefix, false);
    ros::NodeHandle nh;
    PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                             disabled);
    ASSERT_GE(disabled.canonicalSubscriberCount(), 1u);
    disabled.stateAt(true, false, steadyMs(3400));
    disabled.mocapPoseAt(2.8, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(3440), 3.44);
    EXPECT_TRUE(capture.waitForAtLeast(1u, 1u));
  }
  ASSERT_EQ(0, ::stat(latch_file.c_str(), &st));

  // Instance 3 (simulated process restart: clear in-memory registry so only
  // the per-boot tmpfs latch file remains).
  StatusDemandHarness::clearInMemoryLatchesForTest();
  {
    StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                                {}, {}, 0.0, id, prefix, true);
    ros::NodeHandle nh;
    PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                             harness);
    ASSERT_GE(harness.canonicalSubscriberCount(), 1u);
    harness.mocapPoseAt(2.9, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(4000), 4.00);
    harness.stateAt(false, false, steadyMs(4040));
    harness.stateAt(true, true, steadyMs(4080));
    for (int i = 1; i <= 6; ++i) {
      const std::int64_t t_ms = 4080 + i * 40;
      harness.mocapPoseAt(2.9 + 0.02 * i, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
                          steadyMs(t_ms), t_ms / 1000.0);
    }
    capture.settle();
    EXPECT_EQ(std::make_pair(std::size_t{0u}, std::size_t{0u}), capture.counts());

    // Only confirmed connected && !armed clears latch in memory and on disk.
    harness.stateAt(true, false, steadyMs(4400));
    EXPECT_NE(0, ::stat(latch_file.c_str(), &st));
    EXPECT_FALSE(findHealthFault(harness.healthAt(steadyMs(4400)),
                                 "mocap.vision.injection_suppressed", nullptr,
                                 nullptr));
    harness.mocapPoseAt(3.1, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(4440), 4.44);
    EXPECT_TRUE(capture.waitForAtLeast(1u, 1u));
  }
}

TEST(AirborneFreezeSuppression, RecreationClearsLatchOnConnectedDisarmed) {
  const std::string id = "af_persist_disarm";
  const std::string prefix = "/" + id;
  const std::string latch_file =
      StatusDemandHarness::latchFilePathForTest(id, prefix);
  struct stat st {};
  {
    StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                                {}, {}, 0.0, id, prefix, true);
    ros::NodeHandle nh;
    PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                             harness);
    ASSERT_GE(harness.canonicalSubscriberCount(), 1u);
    harness.stateAt(true, true, steadyMs(1000));
    for (int i = 0; i < 10; ++i) {
      const std::int64_t t_ms = 2000 + i * 40;
      harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                          t_ms / 1000.0);
    }
    ASSERT_TRUE(capture.waitForAtLeast(9u, 9u));
    harness.mocapPoseAt(2.2, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(2400), 2.40);
  }
  ASSERT_EQ(0, ::stat(latch_file.c_str(), &st));

  StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                              {}, {}, 0.0, id, prefix, true);
  ros::NodeHandle nh;
  PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                           harness);
  ASSERT_GE(harness.canonicalSubscriberCount(), 1u);
  harness.stateAt(true, false, steadyMs(3000));
  EXPECT_NE(0, ::stat(latch_file.c_str(), &st));
  EXPECT_FALSE(findHealthFault(harness.healthAt(steadyMs(3000)),
                               "mocap.vision.injection_suppressed", nullptr,
                               nullptr));
  harness.mocapPoseAt(2.2, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(3040), 3.04);
  EXPECT_TRUE(capture.waitForAtLeast(1u, 1u));
}

TEST(AirborneFreezeSuppression, LargePositionOrAttitudeJumpLatchesUntilDisarm) {
  struct Case {
    const char *name;
    double jump_x;
    double jump_yaw_deg;
  };
  const Case cases[] = {
      {"pos", 1.55, 0.0},  // 0.55 m > 0.50 m, 0 deg
      {"att", 1.00, 35.0}, // 0.00 m, 35 deg > 30 deg
  };
  for (const auto &tc : cases) {
    SCOPED_TRACE(tc.name);
    const std::string prefix = std::string("/airborne_freeze_latch_") + tc.name;
    StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                                {}, {}, 0.0, std::string("af_latch_") + tc.name,
                                prefix, true);
    ros::NodeHandle nh;
    PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                             harness);
    ASSERT_GE(harness.canonicalSubscriberCount(), 1u);

    harness.stateAt(true, true, steadyMs(1000));
    for (int i = 0; i < 10; ++i) {
      const std::int64_t t_ms = 2000 + i * 40;
      harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                          t_ms / 1000.0);
    }
    ASSERT_TRUE(capture.waitForAtLeast(9u, 9u));
    capture.settle();
    capture.clear();

    const auto q_jump = yawQuaternionDeg(tc.jump_yaw_deg);
    harness.mocapPoseAt(tc.jump_x, 0.0, 1.0, 0.0, 0.0, q_jump.z, q_jump.w,
                        steadyMs(2400), 2.40);
    // Returning strictly to the anchor pose must NOT clear the latch.
    harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(2440), 2.44);
    // Invalid frame must NOT clear the latch or publish NaN.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    harness.mocapPoseAt(nan, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(2480), 2.48);
    // Disconnected MAVROS state must preserve armed_since_ and the latch.
    harness.stateAt(false, false, steadyMs(2520));
    EXPECT_TRUE(harness.hasArmedSince());
    harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(2560), 2.56);
    capture.settle();
    EXPECT_EQ(std::make_pair(std::size_t{0u}, std::size_t{0u}), capture.counts());

    std::uint32_t severity = 0u;
    std::string summary;
    ASSERT_TRUE(findHealthFault(harness.healthAt(steadyMs(2560)),
                                "mocap.vision.injection_suppressed", &severity,
                                &summary));
    EXPECT_EQ(2u, severity);
    EXPECT_NE(std::string::npos, summary.find("latched"));
    EXPECT_NE(std::string::npos, summary.find("pos_jump_m="));
    EXPECT_NE(std::string::npos, summary.find("att_jump_rad="));

    // Confirmed connected && !armed clears armed_since_ and latch.
    harness.stateAt(true, false, steadyMs(2600));
    EXPECT_FALSE(harness.hasArmedSince());
    EXPECT_FALSE(findHealthFault(harness.healthAt(steadyMs(2600)),
                                 "mocap.vision.injection_suppressed", nullptr,
                                 nullptr));
    harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(2640), 2.64);
    EXPECT_TRUE(capture.waitForAtLeast(1u, 1u));
  }
}

TEST(AirborneFreezeSuppression, DisconnectedNeverEntersNewSuppression) {
  const std::string prefix = "/airborne_freeze_disc";
  StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                              {}, {}, 0.0, "af_disc", prefix, true);
  ros::NodeHandle nh;
  PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                           harness);
  ASSERT_GE(harness.canonicalSubscriberCount(), 1u);

  harness.stateAt(true, true, steadyMs(1000));
  harness.stateAt(false, true, steadyMs(1500));
  for (int i = 0; i < 15; ++i) {
    const std::int64_t t_ms = 2100 + i * 40;
    harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                        t_ms / 1000.0);
  }
  EXPECT_TRUE(capture.waitForAtLeast(15u, 15u));
  EXPECT_FALSE(findHealthFault(harness.healthAt(steadyMs(2660)),
                               "mocap.vision.injection_suppressed", nullptr,
                               nullptr));
}

TEST(AirborneFreezeSuppression, DisabledFlagNeverSuppressesWhenArmed) {
  const std::string prefix = "/airborne_freeze_disabled";
  StatusDemandHarness harness(true, prefix + "/canonical", prefix + "/vision",
                              {}, {}, 0.0, "af_disabled", prefix, false);
  ros::NodeHandle nh;
  PoseTopicCapture capture(nh, prefix + "/canonical", prefix + "/vision",
                           harness);
  ASSERT_GE(harness.canonicalSubscriberCount(), 1u);

  harness.stateAt(true, true, steadyMs(1000));
  for (int i = 0; i < 20; ++i) {
    const std::int64_t t_ms = 2100 + i * 40;
    harness.mocapPoseAt(1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, steadyMs(t_ms),
                        t_ms / 1000.0);
  }
  EXPECT_TRUE(capture.waitForAtLeast(20u, 20u));
  EXPECT_FALSE(findHealthFault(harness.healthAt(steadyMs(2860)),
                               "mocap.vision.injection_suppressed", nullptr,
                               nullptr));
}
} // namespace xgc_px4_multirotor_ros1_adapter

namespace {
class AirborneFreezeLatchTestEnv : public ::testing::Environment {
public:
  void SetUp() override {
    char tmpl[] = "/tmp/xgc2-px4-latch-test.XXXXXX";
    char *created = ::mkdtemp(tmpl);
    if (created != nullptr) {
      dir_ = created;
      xgc_px4_multirotor_ros1_adapter::StatusDemandHarness::
          setLatchDirectoryForTest(dir_);
    }
  }
  void TearDown() override {
    xgc_px4_multirotor_ros1_adapter::StatusDemandHarness::
        clearInMemoryLatchesForTest();
    xgc_px4_multirotor_ros1_adapter::StatusDemandHarness::
        setLatchDirectoryForTest("");
    if (dir_.empty()) return;
    if (DIR *dir = ::opendir(dir_.c_str())) {
      while (const struct dirent *entry = ::readdir(dir)) {
        const std::string name(entry->d_name);
        if (name == "." || name == "..") continue;
        ::unlink((dir_ + "/" + name).c_str());
      }
      ::closedir(dir);
    }
    ::rmdir(dir_.c_str());
  }
private:
  std::string dir_;
};
} // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  testing::AddGlobalTestEnvironment(new AirborneFreezeLatchTestEnv());
  ros::init(argc, argv, "px4_status_demand_test", ros::init_options::AnonymousName);
  const int result = RUN_ALL_TESTS();
  ros::shutdown();
  return result;
}
