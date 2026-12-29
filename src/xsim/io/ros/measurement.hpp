#pragma once
#include "io/sensor_model.hpp"
#include <Eigen/Geometry>
#include <deque>
#include <optional>
#include <random>

namespace xsim {
struct Localization {
  int64_t stamp;
  Eigen::Vector3d position;
  Eigen::Quaterniond orientation;
  Eigen::Vector3d linear, angular;
};

// Owned by one telemetry worker per entity. Keep the legacy position-noise
// generator separate so enabling IMU errors never advances the mocap stream.
class Measurements {
  std::mt19937 imu_, rotation_, drops_;
  std::normal_distribution<double> imu_white_, angle_white_;
  std::deque<Localization> queue_;

public:
  const SensorModel model;
  const uint32_t seed;

  Measurements(const nlohmann::json &values, uint32_t body_seed)
      : model(values), seed(model.seed ^ body_seed) {
    reset();
  }
  void reset() {
    imu_.seed(seed ^ 0x494d5501u);
    rotation_.seed(seed ^ 0x52505901u);
    drops_.seed(seed ^ 0x44525001u);
    imu_white_.reset();
    angle_white_.reset();
    queue_.clear();
  }

  void imu(Eigen::Vector3d &accel, Eigen::Vector3d &gyro) {
    accel += model.accel_bias;
    gyro += model.gyro_bias;
    for (int i = 0; i < 3; ++i) {
      if (model.accel_std[i] > 0) accel[i] += model.accel_std[i] * imu_white_(imu_);
      if (model.gyro_std[i] > 0) gyro[i] += model.gyro_std[i] * imu_white_(imu_);
    }
  }

  void capture(Localization sample) {
    if (model.drop_probability > 0 &&
        std::generate_canonical<double, 53>(drops_) < model.drop_probability) return;
    if ((model.rotation_std.array() > 0).any()) {
      // Same local RPY convention as Gazebo VRPN. Noise acts on the output
      // attitude only; the velocity components remain in the world frame.
      Eigen::Vector3d rpy;
      for (int i = 0; i < 3; ++i) rpy[i] = model.rotation_std[i] * angle_white_(rotation_);
      using Axis = Eigen::AngleAxisd;
      using Vec = Eigen::Vector3d;
      sample.orientation = (sample.orientation *
          Axis(rpy.z(), Vec::UnitZ()) * Axis(rpy.y(), Vec::UnitY()) *
          Axis(rpy.x(), Vec::UnitX())).normalized();
    }
    queue_.push_back(std::move(sample));
  }

  // Called on every fresh snapshot, even between localization deadlines.
  // At <= 1 kHz and <= 1 s delay, storage is bounded by the delay window.
  // Coalesced snapshots release only the newest eligible pair; no bursts.
  std::optional<Localization> ready(int64_t now) {
    std::optional<Localization> latest;
    while (!queue_.empty() && now - queue_.front().stamp >= model.delay_ns) {
      latest = queue_.front();
      queue_.pop_front();
    }
    return latest;
  }
  void clear() { queue_.clear(); }
};
} // namespace xsim
