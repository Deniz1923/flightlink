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
    double accel_bias_mps2 = 0.05;
};

/// Generates noisy IMU/GPS/barometer measurements with injectable GPS dropouts (Phase 2).
class SensorSuite {
public:
    explicit SensorSuite(SensorNoiseConfig config = {});
    void set_gps_denied(bool denied) noexcept { gps_denied_ = denied; }
    [[nodiscard]] SensorSample sample(TimestampNs now_ns, const UavState& truth);

private:
    SensorNoiseConfig config_;
    std::mt19937_64 rng_;
    bool gps_denied_ = false;
};

}  // namespace flightlink::sim
