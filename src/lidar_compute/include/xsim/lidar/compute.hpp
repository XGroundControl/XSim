// SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
#pragma once

#include <xgc_math/scene/world_lidar.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace xsim::lidar {
namespace scene = xgc_math::scene;

// A scan has no implicit wall clock. Its pose, peer snapshot, noise sequence
// and simulation stamp reach the compute owner in a single immutable batch.
struct Capture {
    std::uint64_t stamp_ns = 0;
    std::uint64_t sequence = 0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();
    std::vector<scene::VehicleBody> peers;
};

struct Observation {
    std::uint64_t stamp_ns = 0;
    std::uint64_t sequence = 0;
    scene::BeamScan beams;
};

enum class Device { Hardware, SoftwareTest };

// Own one instance per sensor worker thread. No ROS, window, network, or
// global singleton. All sensors in a batch share a scene and beam pattern.
class Compute final {
  public:
    Compute(scene::SensorConfig config, std::shared_ptr<const scene::LidarScene> map,
            Device device = Device::Hardware);
    ~Compute();
    Compute(const Compute&) = delete;
    Compute& operator=(const Compute&) = delete;
    // Changing noise, clipping or the seed does not upload a new pattern.
    void configure(scene::SensorConfig config);
    void set_scene(std::shared_ptr<const scene::LidarScene> map);
    void scan(const std::vector<Capture>& requests, std::vector<Observation>& output);
    std::size_t rays() const noexcept;
    const std::string& renderer() const noexcept;
    const std::string& vendor() const noexcept;
  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace xsim::lidar
