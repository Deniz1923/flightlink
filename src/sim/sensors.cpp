#include "flightlink/sim/sensors.hpp"

namespace flightlink::sim {

SensorSuite::SensorSuite(SensorNoiseConfig config)
    : config_(config), rng_(config.seed) {}

SensorSample SensorSuite::sample(TimestampNs now_ns, const UavState& truth) {
    std::normal_distribution<double> gps_noise(0.0, config_.gps_pos_stddev_m);
    std::normal_distribution<double> baro_noise(0.0, config_.baro_alt_stddev_m);
    std::normal_distribution<double> accel_noise(config_.accel_bias_mps2, config_.accel_stddev_mps2);

    SensorSample out{};
    out.timestamp_ns = now_ns;
    out.accel_mps2 = {accel_noise(rng_), accel_noise(rng_), accel_noise(rng_)};
    out.baro_alt_m = truth.position_m.z + baro_noise(rng_);
    out.has_gps_fix = !gps_denied_;
    if (out.has_gps_fix) {
        out.gps_pos_m = {
            truth.position_m.x + gps_noise(rng_),
            truth.position_m.y + gps_noise(rng_),
            truth.position_m.z + gps_noise(rng_),
        };
    }
    return out;
}

}  // namespace flightlink::sim
