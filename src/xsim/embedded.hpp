// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
#pragma once

#include "core/world.hpp"
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace xsim {

// Single owner. Only step() advances model time. No scheduler or transport.
class EmbeddedWorld {
public:
  explicit EmbeddedWorld(int64_t epoch_ns, int64_t step_ns = 1000000,
                         int64_t output_ns = 5000000)
      : world_(epoch_ns, step_ns, output_ns, 8, step_ns) {}

  // Add an enabled plant. Keys are local to this instance.
  Key add(Config config) {
    if (config.name.empty() || !config.initial.allFinite() ||
        !config.local_origin.allFinite() || !std::isfinite(config.yaw) ||
        !std::isfinite(config.ground_z) || !std::isfinite(config.body_radius) ||
        config.body_radius <= 0 || config.body_radius > 10)
      throw std::invalid_argument("invalid plant name, pose or body radius");
    if (config.kind != Kind::Scout && config.kind != Kind::Mecanum &&
        config.kind != Kind::FS150)
      throw std::invalid_argument("unknown plant kind");
    auto entity = std::make_shared<Entity>(std::move(config));
    auto create = std::make_shared<Command>();
    create->op = Op::Add;
    create->prepared = std::make_unique<Prepared>(
        Prepared{entity, prepare_model(entity->config)});
    auto enable = std::make_shared<Command>();
    enable->op = Op::SetEnabled;
    enable->enabled = true;
    enable->key = apply(create, "add");
    return apply(enable, "enable");
  }

  // Body forward and left in m/s, yaw rate in rad/s. Scout ignores left.
  void set_velocity(Key key, double forward, double left, double yaw_rate) {
    auto command = std::make_shared<Command>();
    command->op = Op::Velocity;
    command->key = key;
    command->velocity = {forward, left, yaw_rate};
    command->received_ns = world_.hold().now();
    apply(command, "chassis velocity");
  }

  // Null between outputs or when every pooled frame is still in use.
  std::shared_ptr<const Frame> step() {
    if (world_.metrics.sim_ns.load() > INT64_MAX - world_.dt)
      throw std::overflow_error("simulation time exhausted");
    world_.boundary();
    world_.advance();
    std::shared_ptr<const Frame> output;
    world_.take_frame(output);
    return output;
  }

  Frame capture() const { return world_.capture(); }
  const Metrics &metrics() const { return world_.metrics; }

private:
  World world_;

  Key apply(const Ticket &command, const char *operation) {
    // The calling thread consumes this command synchronously. A stopped
    // debugger or a busy host must not expire it on a wall-clock deadline.
    command->deadline = Clock::time_point::max();
    world_.submit(command);
    world_.boundary();
    if (command->phase != 2 || !command->result.success)
      throw std::runtime_error(std::string(operation) + " rejected (reason " +
                               std::to_string(command->result.reason) + ")");
    return command->result.key;
  }
};

} // namespace xsim
