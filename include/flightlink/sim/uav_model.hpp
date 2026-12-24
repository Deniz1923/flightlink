#pragma once

#include "flightlink/core/types.hpp"

namespace flightlink::sim {

struct UavState {
    Vec3 position_m{};
    Vec3 velocity_mps{};
    Vec3 accel_mps2{};
    double yaw_rad = 0.0;
    double yaw_rate_rps = 0.0;
};

struct UavModelConfig {
    double velocity_response_inv_s = 2.0;
    double max_accel_mps2 = 8.0;
    double wind_accel_gain_per_s = 0.5;
    double yaw_response_inv_s = 4.0;
};

/// 3D kinematic UAV model with first-order velocity tracking, acceleration
/// limits, wind disturbance and yaw tracking.
class UavModel {
public:
    explicit UavModel(UavModelConfig config = {});
    void reset(const UavState& initial = {});
    void set_wind(const Vec3& wind_mps);
    void step(double dt_s, const Vec3& target_velocity_mps);

    [[nodiscard]] const UavState& state() const noexcept { return state_; }
    [[nodiscard]] const Vec3& wind_mps() const noexcept { return wind_mps_; }
    [[nodiscard]] const UavModelConfig& config() const noexcept { return config_; }

private:
    UavModelConfig config_;
    UavState state_{};
    Vec3 wind_mps_{};
};

}  // namespace flightlink::sim
