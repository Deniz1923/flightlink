#pragma once

#include "flightlink/core/types.hpp"

namespace flightlink::sim {

struct UavState {
    Vec3 position_m{};
    Vec3 velocity_mps{};
    double yaw_rad = 0.0;
};

/// 3D kinematic UAV simulator with wind disturbance (Phase 2).
class UavModel {
public:
    void reset(const UavState& initial = {});
    void set_wind(const Vec3& wind_mps);
    void step(double dt_s, const Vec3& target_velocity_mps);
    [[nodiscard]] const UavState& state() const noexcept { return state_; }

private:
    UavState state_{};
    Vec3 wind_mps_{};
};

}  // namespace flightlink::sim
