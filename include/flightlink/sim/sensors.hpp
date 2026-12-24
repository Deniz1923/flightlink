#pragma once

#include <cstdint>
#include <random>

#include "flightlink/core/types.hpp"
#include "flightlink/sim/uav_model.hpp"

namespace flightlink::sim {

struct SensorNoiseConfig {
    std::uint64_t seed = 42;
    double gps_pos_stddev_m = 1.5;
    double baro_alt_stddev_m = 0.4;
    double accel_stddev_mps2 = 0.15;
    Vec3 accel_bias_mps2{0.05, -0.03, 0.02};
    double gyro_stddev_rps = 0.005;
    Vec3 gyro_bias_rps{0.0, 0.0, 0.002};
};

/// Generates noisy IMU/GPS/barometer measurements with injectable GPS dropouts.
class SensorSuite {
public:
    explicit SensorSuite(SensorNoiseConfig config = {});

    void reset();
    void set_gps_denied(bool denied) noexcept { gps_denied_ = denied; }
    [[nodiscard]] bool gps_denied() const noexcept { return gps_denied_; }
    [[nodiscard]] const SensorNoiseConfig& config() const noexcept { return config_; }

    [[nodiscard]] SensorSample sample(TimestampNs now_ns, const UavState& truth);

private:
    SensorNoiseConfig config_;
    std::mt19937_64 rng_;
    bool gps_denied_ = false;
};

}  // namespace flightlink::sim
