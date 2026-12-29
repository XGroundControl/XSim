// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
#pragma once
#include "systems/sensors.hpp"
#include <xsim/lidar/compute.hpp>
#include <cstring>

namespace xsim {
// Created on a single best-effort observation thread. Neither the graphics
// context nor any raw device handle enters the world or the transport path.
class ComputeLane {
  lidar::Device mode_;
  std::unique_ptr<lidar::Compute> device_;
  std::vector<lidar::Capture> input_;
  std::vector<lidar::Observation> output_;
public:
  explicit ComputeLane(bool software)
      : mode_(software ? lidar::Device::SoftwareTest : lidar::Device::Hardware) {}
  void select(const xgc_math::scene::SensorConfig& c,
              const std::shared_ptr<const xgc_math::scene::LidarScene>& map) {
    if (!device_) {
      device_ = std::make_unique<lidar::Compute>(c, map, mode_);
      input_.resize(1);
    } else {
      device_->configure(c);
      device_->set_scene(map);
    }
  }

  std::pair<std::string, std::string> identity() const {
    return {device_->renderer(), device_->vendor()};
  }

  void observe(Sensor& s, const Sample& sample,
               const std::shared_ptr<const xgc_math::scene::LidarScene>& map,
               std::vector<std::uint8_t>& points) {
    select(s.body_config, map);
    auto& request = input_.front();
    request.stamp_ns = static_cast<uint64_t>(sample.stamp);
    request.sequence = s.capture_sequence++;
    request.position = sample.position;
    request.attitude = sample.orientation;
    request.peers.swap(s.others);
    try { device_->scan(input_, output_); }
    catch (...) { request.peers.swap(s.others); throw; }
    request.peers.swap(s.others);
    auto &observation = output_.at(0);
    if (observation.stamp_ns != request.stamp_ns || observation.sequence != request.sequence)
      throw std::logic_error("out-of-order LiDAR response");
    const auto& rays = observation.beams;
    const size_t stride = s.with_bodies ? 16 : 12;
    points.resize(rays.size() * stride);
    size_t offset = 0;
    for (size_t i = 0; i < rays.size(); ++i) {
      if (!rays.hit[i]) continue;
      const auto p = rays.point(i);
      const float xyz[] = {float(p.x()), float(p.y()), float(p.z())};
      std::memcpy(points.data() + offset, xyz, sizeof(xyz));
      if (s.with_bodies) {
        const int32_t id = rays.vehicle_id[i];
        std::memcpy(points.data() + offset + sizeof(xyz), &id, sizeof(id));
      }
      offset += stride;
    }
    points.resize(offset);
    if (s.publish_beams) std::swap(s.beams, observation.beams);
  }
};
} // namespace xsim
