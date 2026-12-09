#include "flightlink/sim/uav_model.hpp"

#include <cmath>

namespace flightlink::sim {

void UavModel::reset(const UavState& initial) {
    state_ = initial;
}

void UavModel::set_wind(const Vec3& wind_mps) {
    wind_mps_ = wind_mps;
}

void UavModel::step(double dt_s, const Vec3& target_velocity_mps) {
    // Phase 2 TODO: Replace simple first-order lag with full waypoint follower + wind gusts.
    constexpr double kAlpha = 0.2;
    state_.velocity_mps.x += kAlpha * (target_velocity_mps.x + wind_mps_.x - state_.velocity_mps.x);
    state_.velocity_mps.y += kAlpha * (target_velocity_mps.y + wind_mps_.y - state_.velocity_mps.y);
    state_.velocity_mps.z += kAlpha * (target_velocity_mps.z + wind_mps_.z - state_.velocity_mps.z);

    state_.position_m.x += state_.velocity_mps.x * dt_s;
    state_.position_m.y += state_.velocity_mps.y * dt_s;
    state_.position_m.z += state_.velocity_mps.z * dt_s;

    if (std::hypot(state_.velocity_mps.x, state_.velocity_mps.y) > 0.1) {
        state_.yaw_rad = std::atan2(state_.velocity_mps.y, state_.velocity_mps.x);
    }
}

}  // namespace flightlink::sim
