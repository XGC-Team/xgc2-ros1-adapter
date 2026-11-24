#include "xgc_scene/lidar/engine.hpp"
#include <atomic>
#include <cassert>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

using namespace xgc_scene::lidar;
using namespace xgc2_math::scene;

namespace {
constexpr std::int64_t kBaseStamp = 1000000000LL;
constexpr std::int64_t kStepStamp = 200000000LL;

struct Probe : Sink {
  bool through = false;
  std::atomic<std::size_t> deliveries{0};
  std::vector<std::vector<std::vector<std::uint8_t>>> clouds;
  std::vector<std::vector<std::int64_t>> stamps;
  explicit Probe(std::size_t robots) : clouds(robots), stamps(robots) {}
  void onPoints(std::size_t i, CloudView c) override {
    assert(c.count > 0 && c.point_step == 12);
    std::size_t behind = 0;
    for (std::size_t n = 0; n < c.count; ++n) {
      float x;
      std::memcpy(&x, c.data + n * 12, 4);
      if (x > 7) ++behind;
    }
    assert((behind > 0) == through);
    clouds[i].emplace_back(c.data, c.data + c.byteSize());
    stamps[i].push_back(c.stamp_ns);
    ++deliveries;
  }
  void onBeams(std::size_t, CloudView) override { assert(false); }
  void onReference(CloudView, ReferenceAction) override {}
};

struct Run {
  std::unique_ptr<Probe> probe;
  std::string error;
  bool completed = false;
};

Run run(const std::string &backend, bool through, int robots, int rounds,
        const std::vector<Obstacle> &scene, bool fixed) {
  Run result;
  result.probe = std::make_unique<Probe>(robots);
  Probe &sink = *result.probe;
  sink.through = through;
  try {
    FleetManifest fleet;
    for (int n = 0; n < robots; ++n) {
      SensorSpec sensor;
      sensor.name_space = "/uav" + std::to_string(n + 1);
      sensor.backend = backend;
      sensor.config.mode = through ? SensorConfig::kPenetrating : SensorConfig::kRaycast;
      sensor.config.range = 20;
      sensor.config.min_range = .2;
      sensor.config.h_fov_deg = sensor.config.v_fov_deg = 60;
      sensor.config.h_res = sensor.config.v_res = 120;
      sensor.config.surface_spacing = n == robots - 1 ? .2 : .1;
      fleet.robots.push_back(sensor);
    }
    Engine engine(std::move(fleet), sink);
    if (fixed) {
      LidarScene sampled(scene, .1, true);
      std::vector<std::uint8_t> bytes(sampled.sampleCount() * 12);
      for (std::size_t i = 0; i < sampled.sampleCount(); ++i) {
        float xyz[3];
        for (int a = 0; a < 3; ++a) xyz[a] = sampled.samples()[i][a];
        std::memcpy(bytes.data() + i * 12, xyz, 12);
      }
      engine.setPointCloud(bytes, 1);
    } else {
      engine.setScene(scene, 1);
    }
    for (int round = 0; round < rounds; ++round) {
      const std::int64_t stamp = kBaseStamp + round * kStepStamp;
      for (int n = 0; n < robots; ++n) {
        xgc2_math::Pose3 pose;
        pose.position.x() = round >= 2 ? .01 * round : 0;
        engine.setPose(n, pose, stamp);
        engine.setDemand(n, true);
      }
      assert(engine.tick(stamp) == static_cast<std::size_t>(robots));
    }
    result.completed = true;
  } catch (const std::exception &error) {
    result.error = error.what();
  }
  return result;
}

bool same_output(const Probe &a, const Probe &b) {
  if (a.deliveries.load() != b.deliveries.load() || a.clouds.size() != b.clouds.size()) return false;
  for (std::size_t i = 0; i < a.clouds.size(); ++i)
    if (a.clouds[i] != b.clouds[i] || a.stamps[i] != b.stamps[i]) return false;
  return true;
}

void verify_stamps(const Probe &probe, int robots, int rounds) {
  for (int n = 0; n < robots; ++n) {
    assert(probe.stamps[n].size() == static_cast<std::size_t>(rounds));
    for (int round = 0; round < rounds; ++round)
      assert(probe.stamps[n][round] == kBaseStamp + round * kStepStamp);
  }
}
// Run against the same saved XYZ asset as both a raster and a penetrating
// map. A fresh sensor for each attitude prevents a cache hit masking the test.
void savedFrameMatrix() {
  const float xyz[] = {2,0,0, 4,0,0, 0,3,0};
  std::vector<uint8_t> input(sizeof xyz);
  std::memcpy(input.data(), xyz, sizeof xyz);
  const auto tilted = Eigen::AngleAxisd(1.5,Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(-.2,Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(.3,Eigen::Vector3d::UnitX());
  struct Output : Sink {
    std::vector<uint8_t> points, beams;
    void onPoints(std::size_t, CloudView c) override { points.assign(c.data,c.data+c.byteSize()); }
    void onBeams(std::size_t, CloudView c) override { beams.assign(c.data,c.data+c.byteSize()); }
    void onReference(CloudView, ReferenceAction) override {}
  };
  for (const auto mode : {SensorConfig::kRaycast, SensorConfig::kPenetrating}) {
    for (const auto frame : {ScanFrame::WorldAligned, ScanFrame::BodyAttached}) {
      Output first;
      for (int variant = 0; variant < 2; ++variant) {
        FleetManifest fleet;
        SensorSpec sensor;
        sensor.backend = "gpu";
        sensor.config.mode = mode;
        sensor.config.scan_frame = frame;
        sensor.config.h_fov_deg = 90;
        sensor.config.v_fov_deg = 60;
        sensor.config.min_range = .2;
        sensor.publish_beams = mode == SensorConfig::kPenetrating;
        fleet.robots.push_back(sensor);
        Output output;
        Engine engine(fleet, output);
        engine.setPointCloud(input, 1);
        xgc2_math::Pose3 p;
        if (variant) p.orientation = tilted;
        engine.setDemand(0,true);
        engine.setPose(0,p,kBaseStamp);
        assert(engine.tick(kBaseStamp) == 1 && !output.points.empty());
        if (!variant) { first = output; continue; }
        const bool aligned = frame == ScanFrame::WorldAligned;
        assert((first.points == output.points) == aligned);
        if (sensor.publish_beams) {
          assert((first.beams == output.beams) == aligned);
          assert(output.points.size() == (aligned ? 24u : 12u));
          BeamScan expected;
          for (size_t i=0; i<output.points.size(); i+=12) {
            float point[3]; std::memcpy(point, output.points.data()+i, 12);
            expected.push({point[0],point[1],point[2]}, -1);
            if (aligned) assert(point[0] == (i==0 ? 2.f : 4.f));
            else assert(point[1] == 3.f);
          }
          std::vector<uint8_t> bytes;
          expected.packInto(bytes);
          assert(bytes == output.beams);
        } else {
          assert(output.beams.empty());
          for (size_t i=0; i<output.points.size(); i+=12) {
            float point[3]; std::memcpy(point, output.points.data()+i, 12);
            const double range = Eigen::Vector3f(point[0],point[1],point[2]).norm();
            assert(std::abs(range - (aligned ? 2. : 3.)) < .002);
          }
        }
      }
    }
  }
  std::cout << "PASS saved XYZ hardware frame matrix" << std::endl;
}
}  // namespace

int main(int argc, char **argv) {
  if (argc == 2 && std::string(argv[1]) == "frames") { savedFrameMatrix(); return 0; }
  const int robots = argc > 2 ? std::stoi(argv[2]) : 20;
  const int rounds = argc > 2 ? 12 : 3;
  const bool fixed = argc > 3 && std::string(argv[3]) == "fixed";
  std::vector<Obstacle> scene = {Obstacle::box({5, 0, 0}, {1, 8, 8}),
                                 Obstacle::box({9, 0, 0}, {1, 2, 2})};
  if (argc > 2)
    for (int i = 0; i < 100; ++i)
      scene.push_back(Obstacle::box({15. + (i / 10) * 3., (i % 10 - 5) * 3., 0}, {1, 2, 3}));

  for (const std::string backend : {"cpu", "gpu", "auto"})
    for (bool through : {false, true}) {
      if (argc >= 2 && backend != argv[1]) continue;
      if (backend == "gpu") {
        const Run gpu = run(backend, through, robots, rounds, scene, fixed);
        if (gpu.completed) {
          assert(gpu.probe->deliveries.load() == static_cast<std::size_t>(robots * rounds));
          verify_stamps(*gpu.probe, robots, rounds);
          std::cout << "PASS scene adapter gpu real GPU through=" << through
                    << " native_outputs=" << gpu.probe->deliveries.load() << "\n";
        } else {
          // Explicit GPU must fail closed and must not deliver a partial cloud.
          assert(gpu.probe->deliveries.load() == 0);
          std::cout << "PASS scene adapter gpu FAIL CLOSED through=" << through
                    << " error=" << gpu.error << "\n";
        }
        continue;
      }
      const Run result = run(backend, through, robots, rounds, scene, fixed);
      assert(result.completed);
      assert(result.probe->deliveries.load() == static_cast<std::size_t>(robots * rounds));
      verify_stamps(*result.probe, robots, rounds);
      if (backend == "auto") {
        const Run cpu = run("cpu", through, robots, rounds, scene, fixed);
        assert(cpu.completed);
        assert(same_output(*result.probe, *cpu.probe));
        std::cout << "PASS scene adapter auto->cpu through=" << through
                  << " native_outputs=" << result.probe->deliveries.load()
                  << " pose_identity=stamp+world_bytes\n";
      } else {
        std::cout << "PASS scene adapter " << backend << " through=" << through
                  << " native_outputs=" << result.probe->deliveries.load()
                  << " pose_identity=stamp+world_bytes\n";
      }
    }
}
