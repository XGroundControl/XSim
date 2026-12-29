#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <cmath>
#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace xsim {
// Measurement errors at the ROS boundary. Standard deviations are per sample,
// not spectral densities. Neither plant dynamics nor SHM ground truth use these.
struct SensorModel {
  using Vec = Eigen::Vector3d;
  Vec accel_bias = Vec::Zero(), gyro_bias = Vec::Zero();
  Vec accel_std = Vec::Zero(), gyro_std = Vec::Zero();
  Vec position_std = Vec::Zero(), rotation_std = Vec::Zero();
  bool override_position = false, child_velocity_frame = false;
  double drop_probability = 0;
  int64_t delay_ns = 0;
  uint32_t seed = 0;

  explicit SensorModel(const nlohmann::json &values) {
    if (!values.is_object()) throw std::invalid_argument("sensorModel must be an object");
    for (auto it = values.begin(); it != values.end(); ++it) {
      const auto &v = it.value();
      const auto &key = it.key();
      auto require = [&](bool valid) {
        if (!valid) throw std::invalid_argument("invalid sensorModel." + key);
      };
      auto vector = [&](Vec &out, bool sigma) {
        require(v.is_array() && v.size() == 3);
        for (int n = 0; n < 3; ++n) {
          require(v[n].is_number());
          const double x = v[n].get<double>();
          require(std::isfinite(x) && (!sigma || (x >= 0 && std::isfinite(x * x))));
          out[n] = x;
        }
      };
      if (key == "accelBias") vector(accel_bias, false);
      else if (key == "gyroBias") vector(gyro_bias, false);
      else if (key == "accelStd") vector(accel_std, true);
      else if (key == "gyroStd") vector(gyro_std, true);
      else if (key == "mocapPositionStd") {
        vector(position_std, true);
        override_position = true;
      } else if (key == "mocapRotationStd") vector(rotation_std, true);
      else if (key == "mocapDelayMs") {
        require(v.is_number() && v >= 0 && v <= 1000);
        delay_ns = std::llround(v.get<double>() * 1e6);
      } else if (key == "mocapDropProbability") {
        require(v.is_number() && v >= 0 && v <= 1);
        drop_probability = v.get<double>();
      } else if (key == "seed") {
        require(v.is_number_integer() && v.get<double>() >= 0 && v.get<double>() <= std::numeric_limits<uint32_t>::max());
        seed = v.get<uint32_t>();
      } else if (key == "mavrosVelocityChildFrame") {
        require(v.is_boolean());
        child_velocity_frame = v.get<bool>();
      } else throw std::invalid_argument("unknown sensorModel field: " + key);
    }
  }
};
} // namespace xsim
