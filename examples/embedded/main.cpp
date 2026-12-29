// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
#include <embedded.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

int main() try {
  constexpr int64_t epoch = 1000000000, dt = 1000000, output = 5000000;
  xsim::EmbeddedWorld sim(epoch, dt, output);
  xsim::Config robot;
  robot.name = "cart";
  robot.kind = xsim::Kind::Mecanum;
  const auto cart = sim.add(robot);
  sim.set_velocity(cart, 0.5, 0, 0);

  int frames = 0;
  const auto start = std::chrono::steady_clock::now();
  for (int tick = 1; tick <= 1000; ++tick) {
    if (auto frame = sim.step()) {
      ++frames;
      if (frame->stamp != epoch + tick * dt || frame->stamp != epoch + frames * output ||
          frame->states.size() != 1 || frame->states.front().key.id != cart.id)
        throw std::runtime_error("unexpected output frame");
    }
  }
  const auto elapsed = std::chrono::steady_clock::now() - start;
  const auto final = sim.capture();
  const auto x = final.states.at(0).position.x();
  if (final.steps != 1000 || frames != 200 || sim.metrics().output_misses != 0 ||
      !std::isfinite(x) || std::abs(x - 0.5) > 1e-9)
    throw std::runtime_error("unexpected step count, frame count or position");

  std::cout << "steps=" << final.steps << " frames=" << frames
            << " sim_ns=" << final.stamp - epoch << " x_m=" << x
            << " wall_ns=" << std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count()
            << '\n';
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
