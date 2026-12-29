// Verifies that ROS telemetry work follows the due groups and that the local
// twist does not depend on localization publication. The benchmark mode is a
// development measurement, not a runtime gate.
#include "core/world.hpp"
#include "io/ros/entity.hpp"
#include <cassert>
#include <chrono>
#include <cstring>
#include <iostream>

using namespace xsim;

namespace {
constexpr int64_t epoch = 1700000000000000000LL;
constexpr int64_t frame_ns = 8000000;

struct Fixture {
  ros::CallbackQueue input, services;
  World world{epoch};
  std::shared_ptr<Entity> entity;
  std::shared_ptr<RosEntity> ros;

  Fixture(Kind kind, const char *name, const Json &settings = Json::object()) {
    Config config;
    config.name = name;
    config.kind = kind;
    config.initial = {1.0, 2.0, 3.0};
    entity = std::make_shared<Entity>(config);
    entity->id = 1;
    entity->generation = 1;
    entity->generation_stamp = epoch;
    entity->alive.store(true);
    entity->enabled.store(true);
    ros = std::make_shared<RosEntity>(entity, world, input, services,
                                      settings);
    // No ROS master or publication is needed: publish() still constructs the
    // reusable messages, while an unbound BufferedPublisher stays inert.
    ros->bound.store(true, std::memory_order_release);
  }
};

State state_at(const std::shared_ptr<Entity> &entity, int64_t stamp) {
  State s;
  s.entity = entity;
  s.key = {entity->id, entity->generation.load()};
  s.stamp = stamp;
  s.enabled = true;
  s.armed = true;
  s.landed = false;
  s.position = {1.0, 2.0, 3.0};
  s.velocity = {4.0, 5.0, 6.0};
  s.omega = {0.10, 0.20, 0.30};
  s.orientation =
      Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ());
  s.specific_force = {0.0, 0.0, 9.8};
  std::strncpy(s.mode.data(), "OFFBOARD", s.mode.size() - 1);
  return s;
}

void disabled_localization_does_not_fill_messages() {
  Fixture fixture(Kind::Scout, "disabled_localization");
  TelemetryRates rates;
  rates.periods[size_t(TelemetryGroup::Localization)] = 0;
  rates.periods[size_t(TelemetryGroup::Local)] = 0;
  auto s = state_at(fixture.entity, epoch);
  for (int n = 0; n < 10; ++n) {
    s.stamp = epoch + int64_t(n) * frame_ns;
    fixture.ros->publish(s, rates);
  }
  assert(fixture.ros->localization_pose_message.pose.position.x == 0.0);
  assert(fixture.ros->localization_pose_message.pose.position.y == 0.0);
  assert(fixture.ros->localization_twist_message.twist.linear.x == 0.0);
  assert(fixture.ros->localization_twist_message.twist.linear.y == 0.0);
}

void local_twist_survives_disabled_localization() {
  Fixture fixture(Kind::FS150, "local_without_localization");
  TelemetryRates rates;
  rates.periods[size_t(TelemetryGroup::Localization)] = 0;
  rates.periods[size_t(TelemetryGroup::Local)] = 33333333;
  auto s = state_at(fixture.entity, epoch);
  fixture.ros->publish(s, rates);
  assert(fixture.ros->localization_pose_message.pose.position.x == 0.0);
  assert(fixture.ros->local_twist_message.twist.linear.x == 4.0);
  assert(fixture.ros->local_twist_message.twist.linear.y == 5.0);
  assert(fixture.ros->local_twist_message.twist.linear.z == 6.0);
  const Eigen::Vector3d angular = s.orientation * s.omega;
  assert(std::abs(fixture.ros->local_twist_message.twist.angular.x - angular.x()) < 1e-12);
  assert(std::abs(fixture.ros->local_twist_message.twist.angular.y - angular.y()) < 1e-12);
  assert(std::abs(fixture.ros->local_twist_message.twist.angular.z - angular.z()) < 1e-12);
  // The local pose and odometry path must still receive the same state.
  assert(std::abs(fixture.ros->local_pose_message.pose.position.x - 1.0) < 1e-12);
  assert(std::abs(fixture.ros->odometry_message.pose.pose.position.x - 1.0) < 1e-12);
}

void enabled_localization_still_fills_and_publishes() {
  Fixture fixture(Kind::FS150, "enabled_localization");
  TelemetryRates rates;
  rates.periods[size_t(TelemetryGroup::Localization)] = frame_ns;
  rates.periods[size_t(TelemetryGroup::Local)] = 0;
  auto s = state_at(fixture.entity, epoch);
  fixture.ros->publish(s, rates);
  assert(fixture.ros->localization_pose_message.pose.position.x == 1.0);
  assert(fixture.ros->localization_pose_message.pose.position.y == 2.0);
  assert(fixture.ros->localization_pose_message.pose.position.z == 3.0);
  assert(fixture.ros->localization_twist_message.twist.linear.x == 4.0);
  assert(fixture.ros->localization_twist_message.twist.linear.y == 5.0);
  assert(fixture.ros->localization_twist_message.twist.linear.z == 6.0);
}

void delayed_mocap_is_independent_of_current_local_feedback() {
  Json model = {{"mocapDelayMs", 15}, {"mocapRotationStd", {0.01, 0.02, 0.03}},
                {"mavrosVelocityChildFrame", true}, {"seed", 42}};
  Fixture fixture(Kind::FS150, "delayed", {{"sensor_model", model}});
  auto &out = *fixture.ros;
  auto rates = TelemetryRates{}.patched({{"localization", 100}, {"local", 200}});
  auto s = state_at(fixture.entity, epoch);
  auto tick = [&](int ms) {
    s.stamp = epoch + int64_t(ms) * 1000000;
    s.velocity.x() = ms + 1;
    s.position.x() = ms + 2;
    out.publish(s, rates);
  };
  tick(0);
  tick(10);
  assert(out.localization_pose_message.header.stamp.isZero());
  tick(15);  // Deliver between measurement deadlines, preserving the sample time.
  const auto &p = out.localization_pose_message;
  const auto &v = out.localization_twist_message;
  assert(p.header.stamp.toNSec() == epoch && v.header.stamp == p.header.stamp);
  assert(p.pose.position.x == 2 && v.twist.linear.x == 1);
  const auto &q = p.pose.orientation;
  Eigen::Quaterniond measured(q.w, q.x, q.y, q.z);
  assert(std::abs(measured.norm() - 1.) < 1e-12 && measured.angularDistance(s.orientation) > 1e-6);
  assert(out.local_pose_message.header.frame_id == "map");
  assert(out.local_twist_message.header.frame_id == "base_link");
  assert(out.local_twist_message.header.stamp == out.local_pose_message.header.stamp);
  assert(out.local_twist_message.header.stamp.toNSec() == uint64_t(s.stamp));
  assert(out.local_twist_message.twist.linear.x == 16 && out.local_twist_message.twist.linear.y == 5);
  assert(out.local_pose_message.pose.orientation.w == s.orientation.w());
  ++s.key.generation;
  fixture.entity->generation = s.key.generation;
  tick(25);
  assert(p.header.stamp.toNSec() == epoch);  // No pending 10 ms sample from the old generation.
  tick(40);
  assert(p.header.stamp.toNSec() == epoch + 25000000 && v.twist.linear.x == 26);
  assert(q.w == measured.w() && q.x == measured.x());
  tick(5); // Clock rewind flushes the queue as well.
  tick(20);
  assert(p.header.stamp.toNSec() == epoch + 5000000 && v.twist.linear.x == 6);
  tick(25);
  rates = rates.patched({{"localization", 0}});
  tick(30);
  rates = rates.patched({{"localization", 100}});
  tick(45);
  assert(v.twist.linear.x == 6);
  model["mocapDropProbability"] = 1;
  Fixture lost(Kind::FS150, "lost", {{"sensor_model", model}});
  for (int n = 0; n < 20; ++n)
    lost.ros->publish(state_at(lost.entity, epoch + int64_t(n) * frame_ns), rates);
  assert(lost.ros->localization_pose_message.header.stamp.isZero());
  assert(lost.ros->localization_twist_message.header.stamp.isZero());
  assert(!lost.ros->local_twist_message.header.stamp.isZero());
}

void imu_noise_is_seeded_and_default_feedback_is_unchanged() {
  Json model = {{"accelBias", {0.1, -0.2, 0.3}}, {"gyroBias", {0, 0.04, 0}},
                {"accelStd", {0.02, 0, 0}}, {"gyroStd", {0, 0, 0.01}}, {"seed", 73}};
  Json settings = {{"sensor_model", model}, {"mocap_seed", 77}};
  Fixture first(Kind::FS150, "first", settings);
  Fixture replay(Kind::FS150, "replay", settings);
  settings["mocap_seed"] = 78;
  Fixture other(Kind::FS150, "other", settings);
  Fixture legacy(Kind::FS150, "legacy");
  auto rates = TelemetryRates{}.patched({{"imu_raw", 200}, {"imu", 0}});
  int count = 0;
  double sum = 0, square = 0;
  for (int n = 0; n < 5000; ++n) {
    auto stamp = epoch + int64_t(n) * 1000000;
    for (Fixture *f : {&first, &replay, &other, &legacy})
      f->ros->publish(state_at(f->entity, stamp), rates);
    const auto &m = first.ros->imu_message;
    if (m.header.stamp.toNSec() != uint64_t(stamp)) continue;
    ++count;
    assert(m.orientation_covariance[0] == -1.0 && m.orientation.w == 0.0);
    assert(m.linear_acceleration_covariance[0] == 0.02 * 0.02);
    assert(m.angular_velocity_covariance[8] == 0.01 * 0.01);
    assert(m.linear_acceleration.y == -0.2 && m.linear_acceleration.z == 9.8 + 0.3);
    assert(m.angular_velocity.y == 0.2 + 0.04);
    assert(m.linear_acceleration.x == replay.ros->imu_message.linear_acceleration.x);
    assert(m.angular_velocity.z == replay.ros->imu_message.angular_velocity.z);
    assert(m.linear_acceleration.x != other.ros->imu_message.linear_acceleration.x);
    const auto &base = legacy.ros->imu_message;
    assert(base.linear_acceleration.z == 9.8 && base.angular_velocity.z == 0.3);
    assert(base.linear_acceleration.x == 0 && base.angular_velocity_covariance[8] == 0);
    assert(legacy.ros->local_twist_message.header.frame_id == "map");
    const double residual = m.linear_acceleration.x - 0.1;
    sum += residual;
    square += residual * residual;
  }
  assert(count == 1000);
  assert(std::abs(sum / count) < 0.003);
  assert(std::abs(std::sqrt(square / count) - 0.02) < 0.003);
  for (Kind kind : {Kind::Mecanum, Kind::Scout}) {
    Fixture fixture(kind, "ground", settings);
    fixture.ros->publish(state_at(fixture.entity, epoch), TelemetryRates{});
    assert(fixture.ros->imu_message.linear_acceleration.y == -0.2);
    assert(fixture.ros->imu_message.orientation_covariance[0] ==
           (kind == Kind::Scout ? -1.0 : 0.0));
  }
}

double benchmark(int iterations, int64_t localization_period) {
  Fixture fixture(Kind::FS150, "benchmark");
  TelemetryRates rates;
  rates.periods[size_t(TelemetryGroup::Localization)] = localization_period;
  rates.periods[size_t(TelemetryGroup::Local)] = 33333333;
  auto s = state_at(fixture.entity, epoch);
  const auto started = Clock::now();
  for (int n = 0; n < iterations; ++n) {
    s.stamp = epoch + int64_t(n) * frame_ns;
    fixture.ros->publish(s, rates);
  }
  const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
      Clock::now() - started).count();
  return double(elapsed) / double(iterations);
}
} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "xsim_telemetry_publication_fixture");
  if (argc > 1 && std::string(argv[1]) == "--benchmark") {
    const int iterations = argc > 2 ? std::stoi(argv[2]) : 2000000;
    const int64_t localization_period =
        argc > 3 ? std::stoll(argv[3]) : 0;
    const double ns = benchmark(iterations, localization_period);
    std::cout << Json({{"result", "BENCHMARK"},
                       {"iterations", iterations},
                       {"localization_period_ns", localization_period},
                       {"ns_per_publish", ns}})
                     .dump()
              << '\n';
    return 0;
  }
  disabled_localization_does_not_fill_messages();
  local_twist_survives_disabled_localization();
  enabled_localization_still_fills_and_publishes();
  delayed_mocap_is_independent_of_current_local_feedback();
  imu_noise_is_seeded_and_default_feedback_is_unchanged();
  std::cout << Json({{"result", "PASS"},
                     {"checks", "localization, ENU pairing, delayed mocap, IMU errors and rates"}})
                   .dump()
            << '\n';
}
