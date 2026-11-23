#include <mavros_msgs/PositionTarget.h>
#include <ros/ros.h>
#include <ros/names.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include <rosgraph_msgs/Clock.h>
#include <json/json.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <set>
#include <stdexcept>
#include <vector>

namespace {
using Target = mavros_msgs::PositionTarget;

Json::Value stamp(ros::Time t) {
  Json::Value value(Json::objectValue);
  value["sec"] = t.sec;
  value["nsec"] = t.nsec;
  return value;
}

bool supported(const Target& m) {
  const auto finite_xyz = [](const auto& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); };
  return m.header.frame_id == "world" && !m.header.stamp.isZero() &&
         m.coordinate_frame == Target::FRAME_LOCAL_NED &&
         (m.type_mask & ~(Target::IGNORE_YAW | Target::IGNORE_YAW_RATE)) == 0 &&
         finite_xyz(m.position) && finite_xyz(m.velocity) && finite_xyz(m.acceleration_or_force) &&
         std::isfinite(m.yaw) && std::isfinite(m.yaw_rate);
}

struct Slot {
  std::string ns, input, output;
  ros::Publisher pub;
  ros::Subscriber sub, monitor;
  Target::ConstPtr reference;
  ros::Time receipt, hold_start;
};

class Bridge {
 public:
  Bridge() {
    stale_ = duration("stale_hold_s", .2, false);
    max_lead_ = duration("max_lead_s", 0., true);
    const double hz = private_.param("hold_rate_hz", 20.);
    if (!std::isfinite(hz) || hz <= 0 || ros::Duration(1. / hz).isZero())
      throw std::invalid_argument("hold_rate_hz must be positive and resolvable in ROS time");
    std::set<std::string> ports{nh_.resolveName("/clock")};
    auto topic = [&](const std::string& path) {
      std::string why;
      if (path.size() < 2 || path.front() != '/' || !ros::names::validate(path, why))
        throw std::invalid_argument("expected absolute ROS topic: " + path);
      const auto name = nh_.resolveName(path);
      if (!ports.insert(name).second) throw std::invalid_argument("overlapping bridge ports: " + name);
      return name;
    };
    const auto setting = [&](const char* key) {
      std::string value;
      if (!private_.getParam(key, value)) throw std::invalid_argument(std::string("missing ~") + key);
      return topic(value);
    };
    const auto move = setting("move_topic"), command = setting("command_topic");
    const auto events = setting("event_topic"), audit = setting("dispatch_topic");
    XmlRpc::XmlRpcValue definitions;
    if (!private_.getParam("routes", definitions) || definitions.getType() != XmlRpc::XmlRpcValue::TypeArray || definitions.size() == 0)
      throw std::invalid_argument("~routes requires at least one explicit namespace, input and output");
    std::set<std::string> namespaces;
    for (int i = 0; i < definitions.size(); ++i) {
      auto& d = definitions[i];
      if (d.getType() != XmlRpc::XmlRpcValue::TypeStruct || d.size() != 3 ||
          !d.hasMember("namespace") || !d.hasMember("input") || !d.hasMember("output"))
        throw std::invalid_argument("each route requires namespace, input and output");
      Slot s;
      s.ns = static_cast<std::string>(d["namespace"]);
      std::string why;
      if (s.ns.size()<2 || s.ns.front()!='/' || ros::names::clean(s.ns) != s.ns ||
          !ros::names::validate(s.ns, why) || !namespaces.insert(s.ns).second)
        throw std::invalid_argument("invalid or duplicated route namespace: " + s.ns);
      s.input = topic(static_cast<std::string>(d["input"]));
      s.output = topic(static_cast<std::string>(d["output"]));
      slots_.push_back(std::move(s));
    }
    events_ = nh_.advertise<std_msgs::String>(events, 100);
    audit_ = nh_.advertise<std_msgs::String>(audit, 100);
    // One callback queue serializes Move, close, reference, clock and timer events.
    for (auto& s : slots_) {
      Slot* slot = &s;
      s.pub = nh_.advertise<Target>(s.output, 2);
      using TargetEvent = const ros::MessageEvent<const Target>&;
      s.monitor = nh_.subscribe<Target, TargetEvent>(s.output, 1, [this, slot](TargetEvent e) {
        if (e.getPublisherName() != ros::this_node::getName()) conflict(*slot, e.getPublisherName());
      });
      s.sub = nh_.subscribe<Target>(s.input, 10, [this, slot](const Target::ConstPtr& m) { receive(*slot, m); });
    }
    using MoveEvent = const ros::MessageEvent<const std_msgs::Empty>&;
    move_ = nh_.subscribe<std_msgs::Empty, MoveEvent>(move, 10, [this](MoveEvent e) {
      auto h = e.getConnectionHeaderPtr();
      if (h && h->count("latching") && h->at("latching") == "1") return;
      const auto now = observeTime();
      if (failed_ || !epoch_.isZero() || now.isZero()) return;
      epoch_ = now;
    });
    command_ = nh_.subscribe<std_msgs::String>(command, 20, [this](const std_msgs::String::ConstPtr& m) {
      auto c = m->data;
      std::transform(c.begin(), c.end(), c.begin(), [](unsigned char ch){return static_cast<char>(std::tolower(ch));});
      if (c == "takeoff" || c == "land" || c == "stop") close();
    });
    if (ros::Time::isSimTime()) {
      clock_ = nh_.subscribe<rosgraph_msgs::Clock>("/clock", 100, [this](const rosgraph_msgs::Clock::ConstPtr& c) {
        if (c->clock < previous_clock_) close();
        previous_clock_ = c->clock;
      });
    }
    timer_ = nh_.createTimer(ros::Duration(1. / hz), &Bridge::tick, this, false, false);
  }

 private:
  ros::Duration duration(const char* key, double initial, bool allow_zero) {
    const double seconds = private_.param(key, initial);
    if (!std::isfinite(seconds) || seconds < 0 || seconds >= INT32_MAX ||
        (!allow_zero && ros::Duration(seconds).isZero()))
      throw std::invalid_argument(std::string("invalid ~") + key);
    return ros::Duration(seconds);
  }
  ros::Time observeTime() {
    const auto now = ros::Time::now();
    if (now < previous_now_) close();
    previous_now_ = now;
    return now;
  }
  void close() {
    epoch_ = {};
    for (auto& s : slots_) { s.reference.reset(); s.hold_start = {}; }
    timer_.stop();
  }
  void conflict(Slot& s, const std::string& peer) {
    if (failed_) return;
    failed_ = true;
    emit(events_, "writer_conflict", s, ros::Time::now(), {});
    close();
    ROS_ERROR_STREAM("setpoint bridge " << ros::this_node::getName() << " disabled: additional publisher " << peer << " on " << s.output);
  }
  bool exclusive(Slot& s) {
    if (s.monitor.getNumPublishers() > 1) conflict(s, "(discovered)");
    return !failed_;
  }
  void emit(const ros::Publisher& out, const char* kind, const Slot& s, ros::Time now, ros::Time effective) {
    if (!out.getNumSubscribers()) return;
    Json::Value e(Json::objectValue);
    e["schema"] = "xgc2.setpoint-bridge.v1";
    e["kind"] = kind;
    e["namespace"] = s.ns;
    e["input"] = s.input;
    e["output"] = s.output;
    e["moveStamp"] = stamp(epoch_);
    e["sourceStamp"] = stamp(s.reference ? s.reference->header.stamp : ros::Time{});
    if (s.reference) e["sourceSeq"] = s.reference->header.seq;
    if (!s.hold_start.isZero()) e["holdStartStamp"] = stamp(s.hold_start);
    e["receiptStamp"] = stamp(s.reference ? s.receipt : ros::Time{});
    e["bridgeStamp"] = stamp(now);
    e["effectiveStamp"] = stamp(effective);
    std_msgs::String msg;
    Json::StreamWriterBuilder writer;
    writer["indentation"] = "";
    msg.data = Json::writeString(writer, e);
    out.publish(msg);
  }
  void receive(Slot& s, const Target::ConstPtr& m) {
    const auto now = observeTime();
    if (epoch_.isZero() || !exclusive(s) || !supported(*m)) return;
    const auto source = m->header.stamp;
    const auto current_ns = now.toNSec(), source_ns = source.toNSec();
    const bool expired = current_ns >= source_ns && current_ns - source_ns > static_cast<uint64_t>(stale_.toNSec());
    const bool too_early = source_ns > current_ns && source_ns - current_ns > static_cast<uint64_t>(max_lead_.toNSec());
    if (source < epoch_ || expired || too_early ||
        (s.reference && source <= s.reference->header.stamp) ||
        (!s.hold_start.isZero() && source < s.hold_start)) return;
    const bool resume = !s.hold_start.isZero();
    s.reference = m;
    s.receipt = now;
    if (s.pub.getNumSubscribers() > 1 || audit_.getNumSubscribers()) s.pub.publish(m);
    if (resume) emit(events_, "resume", s, now, source);
    s.hold_start = {};
    emit(audit_, "forward", s, now, source);
    timer_.start();
  }
  void tick(const ros::TimerEvent&) {
    const auto now = observeTime();
    if (epoch_.isZero()) return;
    for (auto& s : slots_) {
      if (!exclusive(s)) return;
      if (!s.reference || now <= s.reference->header.stamp ||
          now.toNSec() - s.reference->header.stamp.toNSec() <= static_cast<uint64_t>(stale_.toNSec())) continue;
      const bool entering = s.hold_start.isZero();
      if (entering) s.hold_start = now;
      // The monitor is an intra-process subscriber. Only real consumers or
      // evidence subscribers require another stationary command.
      if (s.pub.getNumSubscribers() > 1 || audit_.getNumSubscribers() || (entering && events_.getNumSubscribers())) {
        Target held = *s.reference;
        held.header.stamp = now;
        held.velocity = {};
        held.acceleration_or_force = {};
        held.yaw_rate = 0.f;
        s.pub.publish(held);
        emit(audit_, "hold", s, now, now);
      }
      if (entering) emit(events_, "stale_hold", s, now, now);
    }
  }
  ros::NodeHandle nh_, private_{"~"};
  std::vector<Slot> slots_;
  ros::Publisher events_, audit_;
  ros::Subscriber move_, command_, clock_;
  ros::Timer timer_;
  ros::Duration stale_, max_lead_;
  ros::Time epoch_, previous_now_, previous_clock_;
  bool failed_ = false;
};
}
int main(int argc, char** argv) {
  ros::init(argc, argv, "setpoint_bridge");
  try { Bridge bridge; ros::spin(); }
  catch (const std::exception& e) { ROS_FATAL_STREAM(e.what()); return 1; }
  return 0;
}
